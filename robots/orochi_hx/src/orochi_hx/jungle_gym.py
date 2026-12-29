# -*- coding: utf-8 -*-
# geometry of the jungle gym, and the whole-body motion planning to pass through it
# this module is independent of ROS

import itertools
import math
import numpy as np


# jungle gym made of round bars. the cell (i, j, k) is the space surrounded by the bars.
# there is no horizontal bar on the ground
class JungleGym():
    def __init__(self, pitch = 1.0, diameter = 0.1, cells = (3, 3, 4), origin = (2.0, -1.5)):
        self.pitch = pitch # distance between the center axes of the neighboring bars [m]
        self.radius = diameter / 2 # [m]
        self.cells = tuple(cells) # number of cells in x, y, z
        self.origin = np.array([origin[0], origin[1], 0.0]) # the corner of the cell (0, 0, 0) [m], world frame

    # the both ends of the center axis of all bars: (N, 3), (N, 3)
    def bars(self):
        nx, ny, nz = self.cells
        p = []
        for i in range(nx + 1):
            for j in range(ny + 1):
                p.append([(i, j, 0), (i, j, nz)])
        for k in range(1, nz + 1):
            for j in range(ny + 1):
                p.append([(0, j, k), (nx, j, k)])
            for i in range(nx + 1):
                p.append([(i, 0, k), (i, ny, k)])
        p = self.origin + self.pitch * np.array(p, dtype = float)
        return p[:, 0], p[:, 1]

    def center(self, cell):
        return self.origin + self.pitch * (np.array(cell) + 0.5)


# the center line through the given cells: quarter circles between the centers of the faces.
# the circle is centered on the bar at the corner, thus the clearance from the bars is the largest.
# the cells outside of the jungle gym are also available.
class CellPath():
    # signs: direction of the rotation axis of joint_yaw (1 or -1) for each vertical turn, 1 if omitted
    def __init__(self, gym, cells, signs = (), ds = 0.005):
        centers = np.array([gym.center(c) for c in cells])
        steps = np.diff(np.array(cells), axis = 0)
        if not np.all(np.abs(steps).sum(axis = 1) == 1):
            raise ValueError('the neighboring cells in the route should share a face')

        points, normals, lengths = [], [], [0.0]
        normal = np.array([0, 0, 1.0])
        signs = list(signs)
        self.vertical_turns = 0
        for i in range(1, len(cells) - 1):
            d0, d1 = steps[i - 1].astype(float), steps[i].astype(float)
            h = gym.pitch / 2
            if np.all(d0 == d1):
                length = 2 * h
                n = max(int(round(length / ds)), 1)
                u = np.arange(n) / n
                points.append(centers[i] + np.outer(2 * u - 1, h * d0))
            else:
                if d0.dot(d1) != 0:
                    raise ValueError('the route cannot turn back')
                length = h * math.pi / 2
                n = max(int(round(length / ds)), 1)
                th = np.arange(n) / n * math.pi / 2
                points.append(centers[i] + h * (np.outer(np.sin(th) - 1, d0) + np.outer(1 - np.cos(th), d1)))
                # rotation axis of joint_yaw: upward for the horizontal turn
                if d0[2] == 0 and d1[2] == 0:
                    normal = np.array([0, 0, 1.0])
                else:
                    normal = np.cross(d0, d1) * (signs.pop(0) if signs else 1)
                    self.vertical_turns += 1
            normals.append(np.tile(normal, (n, 1)))
            lengths += (lengths[-1] + length * np.arange(1, n + 1) / n).tolist()
        points.append([centers[-2] + gym.pitch / 2 * steps[-1]])
        normals.append([normal])

        self.s = np.array(lengths)
        self.points = np.vstack(points)
        # smooth the change of the normal
        normals = np.vstack(normals)
        w = np.hanning(int(0.5 * gym.pitch / ds) // 2 * 2 + 3)
        half = len(w) // 2
        padded = np.vstack([np.tile(normals[0], (half, 1)), normals, np.tile(normals[-1], (half, 1))])
        self.normals = np.stack([np.convolve(padded[:, k], w / w.sum(), mode = 'valid') for k in range(3)], axis = 1)
        self.length = self.s[-1]

    def pos(self, s):
        return np.stack([np.interp(s, self.s, self.points[:, k]) for k in range(3)], axis = -1)

    def normal(self, s):
        return np.stack([np.interp(s, self.s, self.normals[:, k]) for k in range(3)], axis = -1)


def rotX(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([o, z, z, z, c, -s, z, s, c], axis = -1).reshape(np.shape(a) + (3, 3))

def rotY(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([c, z, s, z, o, z, -s, z, c], axis = -1).reshape(np.shape(a) + (3, 3))

def rotZ(a):
    c, s, o, z = np.cos(a), np.sin(a), np.ones_like(a), np.zeros_like(a)
    return np.stack([c, -s, z, s, c, z, z, z, o], axis = -1).reshape(np.shape(a) + (3, 3))

def normalize(v):
    return v / np.linalg.norm(v, axis = -1, keepdims = True)


# whole-body motion which follows the path from head to tail
# the configuration is q = [baselink position (3), baselink roll, pitch, yaw, joint_yaw1..3, joint_roll2..4],
# where the baselink is female2
# NOTE: the relative rotation between female{i} and female{i+1} is Rz(joint_yaw{i}) * Rx(joint_roll{i+1}),
#       and each link extends along -x axis of female{i} (the origin of female{i} is the tail side of the link).
class WholeBodyPlanner():
    LINK_NUM = 4
    BASELINK = 1
    DOF = 12

    def __init__(self, gym, link_length = 0.53053, body_radius = 0.165, margin = 0.12, max_slope = 0.95, \
                 max_joint_yaw = 1.45, min_spread = 0.14, self_margin = 0.08, step = 0.05):
        self.gym = gym
        self.link_length = link_length # [m]
        self.body_radius = body_radius # radius of the cylinder which contains the link in any gimbal angle [m]
        self.margin = margin # desired clearance between the body and the bars [m]
        self.max_slope = max_slope # max slope of the links [rad]. the gimbal roll is singular for the vertical link
        self.max_joint_yaw = max_joint_yaw # [rad]
        self.min_spread = min_spread # min RMS distance of the rotors from their fitting line [m]. uncontrollable if straight
        self.self_margin = self_margin # desired clearance between the links [m]
        self.step = step # interval of the knots along the path [m]
        self.bar_from, self.bar_to = gym.bars()

    # q: (..., 12) -> joint positions (..., 5, 3) and the rotation of female{i} (..., 4, 3, 3)
    def forward(self, q):
        b = self.BASELINK
        rots = [None] * self.LINK_NUM
        rots[b] = rotZ(q[..., 5]) @ rotY(q[..., 4]) @ rotX(q[..., 3])
        for i in range(b, self.LINK_NUM - 1):
            rots[i + 1] = rots[i] @ rotZ(q[..., 6 + i]) @ rotX(q[..., 9 + i])
        for i in range(b, 0, -1):
            rots[i - 1] = rots[i] @ np.swapaxes(rotZ(q[..., 5 + i]) @ rotX(q[..., 8 + i]), -1, -2)

        points = [None] * (self.LINK_NUM + 1)
        points[b + 1] = q[..., :3]
        for i in range(b, -1, -1):
            points[i] = points[i + 1] + self.link_length * rots[i][..., 0]
        for i in range(b + 1, self.LINK_NUM):
            points[i + 1] = points[i] - self.link_length * rots[i][..., 0]
        return np.stack(points, axis = -2), np.stack(rots, axis = -3)

    # distance between the points (..., 3) and the center axis of each bar: (..., N)
    def barDistance(self, p):
        d = self.bar_to - self.bar_from
        v = p[..., None, :] - self.bar_from
        t = np.clip((v * d).sum(-1) / (d * d).sum(-1), 0, 1)
        return np.linalg.norm(v - t[..., None] * d, axis = -1)

    def linkSamples(self, points, num = 5):
        u = (np.arange(num) / num)[:, None]
        p = points[..., :-1, None, :] * (1 - u) + points[..., 1:, None, :] * u
        p = p.reshape(p.shape[:-3] + (-1, 3))
        return np.concatenate([p, points[..., -1:, :]], axis = -2)

    # clearance between the body (approximated by cylinders) and the bars
    def clearance(self, q):
        d = self.barDistance(self.linkSamples(self.forward(q)[0], 10))
        return d.min(axis = (-1, -2)) - self.gym.radius - self.body_radius

    # distance between the center lines of the non-neighboring links: (..., pairs)
    def selfDistance(self, points, num = 5):
        u = np.linspace(0, 1, num)[:, None]
        p = points[..., :-1, None, :] * (1 - u) + points[..., 1:, None, :] * u
        dist = []
        for i in range(self.LINK_NUM):
            for j in range(i + 2, self.LINK_NUM):
                d = p[..., i, :, None, :] - p[..., j, None, :, :]
                dist.append(np.sqrt((d * d).sum(-1)).min(axis = (-1, -2)))
        return np.stack(dist, axis = -1)

    # RMS distance of the rotors from their fitting line
    def spread(self, points):
        rotors = (points[..., :-1, :] + points[..., 1:, :]) / 2
        r = rotors - rotors.mean(axis = -2, keepdims = True)
        w = np.linalg.eigvalsh(np.swapaxes(r, -1, -2) @ r / self.LINK_NUM)
        return np.sqrt(np.maximum(w[..., 0] + w[..., 1], 1e-9))

    # initial solution: put all joints on the path
    def follow(self, path, head_s):
        n = self.LINK_NUM
        s = [np.array(head_s)]
        points = [path.pos(s[0])]
        for i in range(n):
            lo, hi = s[-1] - 1.6 * self.link_length, s[-1] - 0.5 * self.link_length
            for _ in range(40): # bisection
                mid = (lo + hi) / 2
                far = np.linalg.norm(path.pos(mid) - points[-1], axis = -1) > self.link_length
                lo, hi = np.where(far, mid, lo), np.where(far, hi, mid)
            s.append(lo)
            points.append(path.pos(lo))

        x = [normalize(points[i] - points[i + 1]) for i in range(n)]
        z = []
        for i in range(n):
            normal = path.normal(s[i + 1])
            z.append(normalize(normal - (normal * x[i]).sum(-1, keepdims = True) * x[i]))

        rots = [np.stack([x[i], np.cross(z[i], x[i]), z[i]], axis = -1) for i in range(n)]
        q = np.zeros((len(head_s), self.DOF))
        q[:, :3] = points[self.BASELINK + 1]
        r = rots[self.BASELINK]
        q[:, 3] = np.arctan2(r[:, 2, 1], r[:, 2, 2])
        q[:, 4] = -np.arcsin(np.clip(r[:, 2, 0], -1, 1))
        q[:, 5] = np.arctan2(r[:, 1, 0], r[:, 0, 0])
        for i in range(n - 1):
            rel = np.swapaxes(rots[i], -1, -2) @ rots[i + 1] # Rz(yaw) * Rx(roll)
            q[:, 6 + i] = np.arctan2(rel[:, 1, 0], rel[:, 0, 0])
            q[:, 9 + i] = np.arctan2(rel[:, 2, 1], rel[:, 2, 2])
        q[:, 3:] = np.unwrap(q[:, 3:], axis = 0)
        return q, np.stack(points, axis = 1)

    # choose the rotation axis of joint_yaw for the vertical turns to minimize the twist of the body
    def choosePath(self, cells, step = 0.1):
        best = None
        for signs in itertools.product([1, -1], repeat = CellPath(self.gym, cells).vertical_turns):
            path = CellPath(self.gym, cells, signs)
            start = self.startLength()
            q, _ = self.follow(path, np.linspace(start, path.length, int((path.length - start) / step) + 1))
            rots = self.forward(q)[1]
            cost = (np.diff(rots, axis = 0) ** 2).sum() + (np.diff(q[:, 6:], axis = 0) ** 2).sum() + \
                   10 * (np.maximum(0.1 - rots[..., 2, 2], 0) ** 2).sum()
            if best is None or cost < best[0]:
                best = (cost, path)
        return best[1]

    # position of the head on the path at the start, where the whole body is on the path
    def startLength(self):
        return 1.1 * self.link_length * self.LINK_NUM

    # cost of each knot, q: (..., T, 12)
    def residual(self, q, ref_points):
        hinge = lambda x: np.maximum(x, 0)
        points, rots = self.forward(q)
        dist = self.barDistance(self.linkSamples(points))
        dist = np.sort(dist, axis = -1)[..., :4] # only the neighboring bars
        shape = q.shape[:-1] + (-1,)
        return np.concatenate([
            1.0 * (points - ref_points).reshape(shape),
            20.0 * hinge(self.gym.radius + self.body_radius + self.margin - dist).reshape(shape),
            20.0 * hinge(self.body_radius + self.margin - points[..., 2]),
            20.0 * hinge(2 * self.body_radius + self.self_margin - self.selfDistance(points)),
            40.0 * hinge(np.abs(rots[..., 2, 0]) - math.sin(self.max_slope)),
            20.0 * hinge(0.25 - rots[..., 2, 2]), # keep the gimbal roll small
            0.3 * rots[..., -1, 2, 1:2], # joint_roll4 does not affect the shape: keep the tail link level
            10.0 * hinge(np.abs(q[..., 6:9]) - self.max_joint_yaw),
            30.0 * hinge(self.min_spread - self.spread(points))[..., None]], axis = -1)

    # update the configuration, the rotation of the baselink is updated by the rotation vector in the body frame
    # to avoid the singularity of the euler angles
    def update(self, q, dq):
        w = dq[..., 3:6]
        angle = np.linalg.norm(w, axis = -1)[..., None, None]
        zero = np.zeros_like(w[..., 0])
        k = np.stack([zero, -w[..., 2], w[..., 1], w[..., 2], zero, -w[..., 0], -w[..., 1], w[..., 0], zero], axis = -1)
        k = k.reshape(w.shape[:-1] + (3, 3))
        rot = rotZ(q[..., 5]) @ rotY(q[..., 4]) @ rotX(q[..., 3])
        rot = rot @ (np.eye(3) + np.sinc(angle / np.pi) * k + 0.5 * np.sinc(angle / (2 * np.pi)) ** 2 * (k @ k))
        new = q + dq
        new[..., 3] = np.arctan2(rot[..., 2, 1], rot[..., 2, 2])
        new[..., 4] = -np.arcsin(np.clip(rot[..., 2, 0], -1, 1))
        new[..., 5] = np.arctan2(rot[..., 1, 0], rot[..., 0, 0])
        return new

    # values to be smooth: position and rotation matrix of the baselink, joint angles
    def feature(self, q):
        rot = rotZ(q[..., 5]) @ rotY(q[..., 4]) @ rotX(q[..., 3])
        return np.concatenate([q[..., :3], rot.reshape(rot.shape[:-2] + (9,)), q[..., 6:]], axis = -1)

    # return the configurations at the regular interval of the head position on the path
    def plan(self, path, iteration = 100):
        start = self.startLength()
        num = int((path.length - start) / self.step) + 1
        q, ref = self.follow(path, np.linspace(start, path.length, num))

        # smoothness: 1st and 2nd order difference of the features
        d1 = np.diff(np.eye(num), axis = 0) / self.step
        d2 = np.diff(np.eye(num), n = 2, axis = 0) / self.step ** 2
        s1, s2 = d1.T @ d1, d2.T @ d2
        w1 = 0.05 ** 2 * np.array([0.0] * 3 + [0.5] * 9 + [1.0] * 6)
        w2 = 0.02 ** 2 * np.array([1.0] * 3 + [0.5] * 9 + [1.0] * 6)
        smooth = lambda f: s1 @ f * w1 + s2 @ f * w2

        def cost(q):
            f = self.feature(q)
            return (self.residual(q, ref) ** 2).sum() + (f * smooth(f)).sum()

        damping, current, stall = 1e-2, cost(q), 0
        eps = 1e-5
        for _ in range(iteration): # Levenberg-Marquardt
            r, f = self.residual(q, ref), self.feature(q)
            q_eps = self.update(q, np.broadcast_to(eps * np.eye(self.DOF)[:, None, :], (self.DOF,) + q.shape))
            jac = (self.residual(q_eps, ref) - r) / eps # (12, T, M)
            f_jac = (self.feature(q_eps) - f) / eps # (12, T, 18)
            blocks = np.einsum('atm,btm->tab', jac, jac, optimize = True)
            grad = np.einsum('atm,tm->ta', jac, r) + np.einsum('atm,tm->ta', f_jac, smooth(f))
            improved = False
            for _ in range(12):
                dq = self.solve(blocks + damping * np.eye(self.DOF), s1, s2, w1, w2, f_jac.transpose(1, 0, 2), -grad)
                q_new = self.update(q, dq)
                new = cost(q_new)
                if new < current:
                    improved = True
                    break
                damping *= 5
            if not improved:
                break
            q, ratio, current, damping = q_new, (current - new) / current, new, max(damping / 5, 1e-6)
            stall = stall + 1 if ratio < 1e-3 else 0
            if stall >= 5:
                break
        self.cost = current
        q[:, 3:] = np.unwrap(q[:, 3:], axis = 0)
        return q

    # solve the linear equation of the block pentadiagonal matrix,
    # which is regarded as block tridiagonal by grouping two knots
    def solve(self, blocks, s1, s2, w1, w2, f_jac, rhs):
        num, n = len(blocks), self.DOF

        def sub(rows, cols):
            weight = s1[rows, cols][..., None] * w1 + s2[rows, cols][..., None] * w2
            mat = np.einsum('iam,ijm,jbm->iajb', f_jac[rows], weight, f_jac[cols], optimize = True)
            if rows == cols:
                for k, t in enumerate(range(rows.start, rows.stop)):
                    mat[k, :, k, :] += blocks[t]
            return mat.reshape(mat.shape[0] * n, -1)

        groups = [slice(t, min(t + 2, num)) for t in range(0, num, 2)]
        gain, y = [], []
        for i, g in enumerate(groups): # forward elimination
            diag, b = sub(g, g), rhs[g].ravel()
            if i > 0:
                lower = sub(g, groups[i - 1])
                diag = diag - lower @ gain[-1]
                b = b - lower @ y[-1]
            if i + 1 < len(groups):
                upper = sub(g, groups[i + 1])
                sol = np.linalg.solve(diag, np.column_stack([upper, b]))
                gain.append(sol[:, :-1])
                y.append(sol[:, -1])
            else:
                y.append(np.linalg.solve(diag, b))
        x = [y[-1]]
        for i in range(len(groups) - 2, -1, -1): # back substitution
            x.insert(0, y[i] - gain[i] @ x[0])
        return np.concatenate(x).reshape(rhs.shape)

    # time of each knot which satisfies the limits of the velocity [m/s, rad/s]
    def timing(self, q, speed = 0.12, joint_speed = 0.25, rot_speed = 0.15):
        points, rots = self.forward(q)
        move = np.linalg.norm(np.diff(points, axis = 0), axis = -1).max(axis = -1)
        joint = np.abs(np.diff(q[:, 6:], axis = 0)).max(axis = -1)
        # the target tilt of the baselink and the target yaw are sent separately, thus both of them should be slow
        tilt = rotY(q[:, 4]) @ rotX(q[:, 3])
        rel = np.swapaxes(tilt[:-1], -1, -2) @ tilt[1:]
        angle = np.arccos(np.clip((np.trace(rel, axis1 = -2, axis2 = -1) - 1) / 2, -1, 1))
        rot = np.maximum(angle, np.abs(np.diff(q[:, 5])))
        dt = np.max([move / speed, joint / joint_speed, rot / rot_speed], axis = 0)
        # smooth the change of the speed without exceeding the limits
        pad = np.pad(dt, 3, mode = 'edge')
        dt = np.max([pad[i:len(pad) - 6 + i] for i in range(7)], axis = 0)
        pad = np.pad(dt, 3, mode = 'edge')
        dt = np.mean([pad[i:len(pad) - 6 + i] for i in range(7)], axis = 0)
        return np.concatenate([[0], np.cumsum(dt)])
