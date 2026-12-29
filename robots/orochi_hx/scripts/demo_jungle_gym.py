#!/usr/bin/env python
# -*- coding: utf-8 -*-

# Software License Agreement (BSD License)

# Copyright (c) 2025, DRAGON Laboratory, The University of Tokyo
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#     * Redistributions of source code must retain the above copyright
#       notice, this list of conditions and the following disclaimer.
#     * Redistributions in binary form must reproduce the above copyright
#       notice, this list of conditions and the following disclaimer in the
#       documentation and/or other materials provided with the distribution.
#     * Neither the name of the Willow Garage, Inc. nor the names of its
#       contributors may be used to endorse or promote products derived from
#       this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


import rospy
import math
import numpy as np
import tf.transformations as tft

from orochi_hx.robot_interface import OrochiHxInterface
from orochi_hx.jungle_gym import JungleGym, WholeBodyPlanner
from aerial_robot_base.state_machine import *


# whole-body trajectory based on the configurations from WholeBodyPlanner
class Trajectory():
    def __init__(self, planner, q, times, ramp_time):
        self.q = q
        self.times = times
        self.cogs = planner.forward(q)[0]
        self.cogs = (self.cogs[:, :-1] + self.cogs[:, 1:]).mean(axis = 1) / 2 # approximated by the center of the links
        self.ramp_time = ramp_time
        self.duration = times[-1] + ramp_time

    # trapezoidal profile: return the time on self.times and its rate
    def phase(self, t):
        r, end = self.ramp_time, self.duration
        t = min(max(t, 0), end)
        if t < r:
            return t ** 2 / (2 * r), t / r
        if t > end - r:
            return self.times[-1] - (end - t) ** 2 / (2 * r), (end - t) / r
        return t - r / 2, 1.0

    def interpolate(self, values, phase):
        return np.array([np.interp(phase, self.times, values[:, k]) for k in range(values.shape[1])])

    # return the configuration, the linear velocity of the CoG and the yaw rate
    def get(self, t):
        phase, rate = self.phase(t)
        dt = 0.5
        p0, p1 = max(phase - dt, 0), min(phase + dt, self.times[-1])
        vel = (self.interpolate(self.cogs, p1) - self.interpolate(self.cogs, p0)) / (p1 - p0) * rate
        yaw_rate = (np.interp(p1, self.times, self.q[:, 5]) - np.interp(p0, self.times, self.q[:, 5])) / (p1 - p0) * rate
        return self.interpolate(self.q, phase), vel, yaw_rate


# common functions to send the whole-body configuration
class WholeBodyMotion(BaseState):
    # integral of the position error added to the target position, shared by all states.
    # the I gain of the xy position control is small, thus the steady-state error (~0.1 m) is not negligible for the clearance
    offset = np.zeros(3)
    offset_stamp = 0

    JOINT_NAMES = ['joint_yaw1', 'joint_yaw2', 'joint_yaw3', 'joint_roll1', 'joint_roll2', 'joint_roll3', 'joint_roll4']

    def __init__(self, robot):
        BaseState.__init__(self, robot, outcomes=['succeeded', 'preempted'])
        self.nav_rate = rospy.get_param('~nav_rate', 20.0) # hz
        self.offset_gain = rospy.get_param('~offset_gain', 0.3) # [1/s]
        self.offset_limit = rospy.get_param('~offset_limit', 0.15) # [m]

    def isHovering(self):
        if rospy.is_shutdown() or self.robot.getFlightState() != self.robot.HOVER_STATE:
            rospy.logerr(self.__class__.__name__ + ': the robot is not hovering, preempt!')
            return False
        return True

    # joint_roll1 only rotates the head (male1)
    def jointAngles(self, q):
        return q[6:9].tolist() + [0.0] + q[9:12].tolist()

    # the position of the CoG to place the baselink (female2) at the target, based on the latest joint state.
    # the attitude is the target one to avoid the vibration by the feedback of the current attitude
    def cogPos(self, q):
        ns = self.robot.robot_ns.strip('/')
        trans = self.robot.tf_buffer.lookup_transform(ns + '/cog', ns + '/female2', rospy.Time(0), rospy.Duration(0.5)).transform
        quat = [trans.rotation.x, trans.rotation.y, trans.rotation.z, trans.rotation.w]
        cog = -tft.quaternion_matrix(quat)[:3, :3].T.dot([trans.translation.x, trans.translation.y, trans.translation.z])
        return q[:3] + tft.euler_matrix(q[3], q[4], q[5])[:3, :3].dot(cog)

    # return the position error of the CoG
    def send(self, q, vel = (0, 0, 0), yaw_rate = 0):
        pos = self.cogPos(q)
        self.robot.setJointAngle(self.JOINT_NAMES, self.jointAngles(q), timeout = -1)
        self.robot.rotateCog(q[3], q[4])
        error = pos - self.robot.getCogPos()
        now = rospy.get_time()
        dt = min(max(now - WholeBodyMotion.offset_stamp, 0), 0.2)
        WholeBodyMotion.offset_stamp = now
        offset = WholeBodyMotion.offset + self.offset_gain * dt * error
        WholeBodyMotion.offset = np.clip(offset, -self.offset_limit, self.offset_limit)
        self.robot.navigate(pos = pos + WholeBodyMotion.offset, rot = [0, 0, q[5]], lin_vel = vel, ang_vel = [0, 0, yaw_rate])
        return np.linalg.norm(error)

    # move from the configuration to another one straight
    def move(self, q0, q1, duration, settle_time = 2.0):
        rate = rospy.Rate(self.nav_rate)
        start_t = rospy.get_time()
        while rospy.get_time() < start_t + duration + settle_time:
            if not self.isHovering():
                return False
            s = min((rospy.get_time() - start_t) / duration, 1.0)
            ds = 30 * s ** 2 * (1 - s) ** 2 / duration
            s = s ** 3 * (10 - 15 * s + 6 * s ** 2) # minimum jerk
            self.send(q0 + s * (q1 - q0), ds * (q1 - q0)[:3], ds * (q1 - q0)[5])
            rate.sleep()
        return True


# change to the first configuration, which is in front of the jungle gym
class Approach(WholeBodyMotion):
    def __init__(self, robot, q):
        WholeBodyMotion.__init__(self, robot)
        self.q = q
        self.transform_duration = rospy.get_param('~approach/transform_duration', 12.0)
        self.speed = rospy.get_param('~approach/speed', 0.2) # average speed [m/s]
        self.pos_thresh = rospy.get_param('~approach/pos_thresh', 0.05)
        self.rot_thresh = rospy.get_param('~approach/rot_thresh', 0.08)
        self.timeout = rospy.get_param('~approach/timeout', 30.0)

    def execute(self, userdata):
        if not self.isHovering():
            return 'preempted'

        # current configuration
        joint_state = self.robot.getJointState()
        joints = dict(zip(joint_state.name, joint_state.position))
        trans = self.robot.getTF(self.robot.robot_ns.strip('/') + '/female2').transform.translation
        q0 = np.array([trans.x, trans.y, trans.z] + list(self.robot.getBaseRPY()) + \
                      [joints[n] for n in self.JOINT_NAMES if n != 'joint_roll1'])
        goal = self.q.copy()
        goal[3:6] = q0[3:6] + (goal[3:6] - q0[3:6] + math.pi) % (2 * math.pi) - math.pi # shortest rotation

        # transform on the spot, and then move
        q1 = goal.copy()
        q1[:3] = q0[:3]
        q1[5] = q0[5]
        q1[2] = max(q0[2], goal[2])
        if not self.move(q0, q1, self.transform_duration):
            return 'preempted'
        duration = max(np.linalg.norm((goal - q1)[:3]) / self.speed, abs(goal[5] - q1[5]) / 0.15, 3.0)
        if not self.move(q1, goal, duration):
            return 'preempted'

        # check the convergence, since the clearance is small after this state
        start_t = rospy.get_time()
        while rospy.get_time() < start_t + self.timeout:
            if not self.isHovering():
                return 'preempted'
            error = self.send(goal)
            rot = tft.euler_matrix(*goal[3:6])[:3, :3].T.dot(tft.euler_matrix(*self.robot.getBaseRPY())[:3, :3])
            angle = math.acos(min(max((np.trace(rot) - 1) / 2, -1), 1))
            if error < self.pos_thresh and angle < self.rot_thresh:
                return 'succeeded'
            rospy.sleep(0.1)
        rospy.logerr('Approach: cannot converge to the start pose')
        return 'preempted'


# pass through the jungle gym with the whole body following the path
class PassThrough(WholeBodyMotion):
    def __init__(self, robot, trajectory):
        WholeBodyMotion.__init__(self, robot)
        self.trajectory = trajectory
        # slow down according to the position error: full speed below the 1st value, stop above the 2nd value [m]
        self.error_range = rospy.get_param('~pass_through/error_range', [0.05, 0.12])
        self.timeout = rospy.get_param('~pass_through/timeout', 15.0)

    def execute(self, userdata):
        rospy.loginfo('PassThrough: start, it takes {:.0f} sec'.format(self.trajectory.duration))
        rate = rospy.Rate(self.nav_rate)
        t, speed_rate, max_error = 0.0, 1.0, 0.0
        prev = moving_stamp = rospy.get_time()
        while t < self.trajectory.duration:
            if not self.isHovering():
                return 'preempted'
            q, vel, yaw_rate = self.trajectory.get(t)
            error = self.send(q, speed_rate * vel, speed_rate * yaw_rate)
            max_error = max(max_error, error)

            now = rospy.get_time()
            dt, prev = now - prev, now
            t += speed_rate * dt
            # change the speed smoothly, since the sudden stop is a disturbance
            target_rate = np.interp(error, self.error_range, [1.0, 0.0])
            speed_rate += (target_rate - speed_rate) * min(dt / 1.0, 1.0)
            if speed_rate > 0.1:
                moving_stamp = now
            elif now - moving_stamp > self.timeout:
                rospy.logerr('PassThrough: cannot follow the trajectory (position error: {:.3f} m), stop here'.format(error))
                return 'preempted'
            rospy.loginfo_throttle(10.0, 'PassThrough: {:.0f} %'.format(100 * t / self.trajectory.duration))
            rate.sleep()
        rospy.loginfo('PassThrough: finish, the max position error of the CoG is {:.3f} m'.format(max_error))
        return 'succeeded'


# leave the jungle gym, and descend in front of it
class Descend(WholeBodyMotion):
    def __init__(self, robot, q, direction):
        WholeBodyMotion.__init__(self, robot)
        self.q = q
        self.offset = rospy.get_param('~descend/distance', 0.7) * np.array(direction)
        self.height = rospy.get_param('~descend/height', 0.7)
        self.speed = rospy.get_param('~descend/speed', 0.25) # average speed [m/s]

    def execute(self, userdata):
        q1 = self.q.copy()
        q1[:3] += self.offset
        q1[3:5] = 2 * math.pi * np.round(q1[3:5] / (2 * math.pi)) # level
        q1[9:12] = 0
        q2 = q1.copy()
        q2[2] = self.height
        if self.move(self.q, q1, 12.0) and self.move(q1, q2, max(q1[2] - q2[2], 0.5) / self.speed):
            return 'succeeded'
        return 'preempted'


# pass through the inside of the jungle gym (full vectoring mode)
class OrochiHxJungleGymDemo():
    # cells (x, y, z) to pass through. the jungle gym is from (0, 0, 0) to (2, 2, 3), others are outside.
    # the first and last three turns outside are for the whole body to start / finish with the arc shape,
    # and the first and last cells only specify the direction
    # the body is easily close to a straight line if the turns are alternate, thus the route is selected to avoid it
    ROUTE = [[-1, 1, 0], [-2, 1, 0], [-2, 2, 0], [-1, 2, 0], [-1, 1, 0],
             [0, 1, 0], [0, 2, 0],                       # 1st tier
             [0, 2, 1], [0, 1, 1], [1, 1, 1], [1, 2, 1], # 2nd tier
             [1, 2, 2], [1, 1, 2], [2, 1, 2], [2, 2, 2], # 3rd tier
             [2, 2, 3], [2, 1, 3],                       # 4th tier
             [3, 1, 3], [3, 2, 3], [4, 2, 3], [4, 1, 3], [3, 1, 3]]

    def __init__(self):
        self.robot = OrochiHxInterface()

        # joint_roll{i} is only available in the full vectoring mode
        start_t = rospy.get_time()
        while self.robot.joint_roll_ctrl_pub.get_num_connections() == 0 and rospy.get_time() < start_t + 10.0:
            rospy.sleep(0.1)
        if self.robot.joint_roll_ctrl_pub.get_num_connections() == 0:
            rospy.logerr('jungle gym demo requires the full vectoring mode (joint_roll_ctrl is not subscribed)')
            return

        # should be same as the mujoco scene (scene_jungle_gym.xml)
        gym = JungleGym(pitch = rospy.get_param('~jungle_gym/pitch', 1.0), \
                        diameter = rospy.get_param('~jungle_gym/diameter', 0.1), \
                        cells = rospy.get_param('~jungle_gym/cells', [3, 3, 4]), \
                        origin = rospy.get_param('~jungle_gym/origin', [2.0, -1.5]))
        route = rospy.get_param('~route', self.ROUTE)

        rospy.loginfo('jungle gym demo: planning the whole-body motion, please wait')
        planner = WholeBodyPlanner(gym)
        q = planner.plan(planner.choosePath(route))
        clearance = planner.clearance(q).min()
        times = planner.timing(q, speed = rospy.get_param('~pass_through/speed', 0.12), \
                               joint_speed = rospy.get_param('~pass_through/joint_speed', 0.25), \
                               rot_speed = rospy.get_param('~pass_through/rot_speed', 0.15))
        trajectory = Trajectory(planner, q, times, ramp_time = 3.0)
        rospy.loginfo('jungle gym demo: planned, clearance {:.3f} m, duration {:.0f} sec'.format(clearance, trajectory.duration))
        if clearance < rospy.get_param('~min_clearance', 0.06):
            rospy.logerr('jungle gym demo: the clearance is not enough, please check the route')
            return

        # horizontal direction to leave the jungle gym
        center = gym.origin + gym.pitch * np.array(gym.cells) / 2
        direction = q[-1, :3] - center
        direction[2] = 0
        direction /= np.linalg.norm(direction)

        self.sm_top = smach.StateMachine(outcomes=['succeeded', 'preempted'])
        self.sm_top.userdata.flags = {}
        self.sm_top.userdata.extra = {}

        with self.sm_top:
            states = [('Start', Start(self.robot)),
                      ('Arm', Arm(self.robot)),
                      ('Takeoff', Takeoff(self.robot)),
                      ('Approach', Approach(self.robot, q[0])),
                      ('PassThrough', PassThrough(self.robot, trajectory)),
                      ('Descend', Descend(self.robot, q[-1], direction)),
                      ('Land', Land(self.robot))]

            for i, (name, state) in enumerate(states):
                next_state = states[i + 1][0] if i + 1 < len(states) else 'succeeded'
                smach.StateMachine.add(name, state,
                                       transitions={'succeeded':next_state,
                                                    'preempted':'preempted'},
                                       remapping={'flags':'flags', 'extra':'extra'})

            self.sis = smach_ros.IntrospectionServer('task_smach_server', self.sm_top, '/SM_ROOT')

        self.sis.start()
        outcome = self.sm_top.execute()
        rospy.loginfo('jungle gym demo: {}'.format(outcome))

        self.sis.stop()


if __name__ == '__main__':

    rospy.init_node('orochi_hx_jungle_gym_demo')

    demo = OrochiHxJungleGymDemo()
