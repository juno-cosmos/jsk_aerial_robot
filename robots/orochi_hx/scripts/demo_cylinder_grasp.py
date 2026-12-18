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
from aerial_robot_base.state_machine import *
from aerial_robot_model.srv import AddExtraModule, AddExtraModuleRequest


# helical body shape around a vertical cylinder
#  all joints are on a helix with constant pitch, and joint_yaw2 (the center of the body) is the origin of the shape frame:
#  x: horizontal, toward the axis of the helix, z: upward
#  the side frame of body{i} (the widest part of the link) touches the cylinder at the center of each link
# NOTE: the relative rotation between female{i} and female{i+1} is Rz(joint_yaw{i}) * Rx(joint_roll{i+1}),
#       and each link extends along -x axis of female{i}.
class HelixShape():
    def __init__(self, cylinder_radius, link_num = 4, link_length = 0.53053, body_half_width = 0.147, \
                 link_rise = 0.06, grasp_offset = 0.05, baselink_index = 1):
        self.cylinder_radius = cylinder_radius # [m]
        self.link_num = link_num
        self.link_length = link_length # [m]
        self.body_half_width = body_half_width # from the link axis to the outer surface of the side frame [m]
        self.link_rise = link_rise # height difference between the both ends of each link [m]
        self.grasp_offset = grasp_offset # height of the center of the helix from the CoG of the cylinder [m]
        self.baselink_index = baselink_index # fc is on female2

        self.chord = math.sqrt(link_length ** 2 - link_rise ** 2) # link length in the horizontal plane

    # the azimuth angle for each link with which all links touch the cylinder
    def contactAngle(self):
        return 2 * math.atan2(self.chord / 2, self.cylinder_radius + self.body_half_width)

    # angle: azimuth angle for each link [rad], gap: clearance between the cylinder and the central links [m]
    # return joint_yaw (link_num - 1), joint_roll (link_num), roll, pitch, yaw of the baselink in the shape frame,
    # and the center of the cylinder in the baselink (female2) frame
    def calc(self, angle, gap = 0.0):
        n = self.link_num
        radius = self.chord / (2 * math.sin(angle / 2))

        # the body goes clockwise and downward from head to tail, thus joint_yaw is positive as same as the initial pose
        points = []
        for i in range(n + 1):
            k = i - n / 2.0
            th = math.pi + k * angle
            points.append(np.array([radius * (1 + math.cos(th)), radius * math.sin(th), -k * self.link_rise]))

        # x axis of female{i} (pointing to the head)
        x_axes = [(points[i] - points[i + 1]) / self.link_length for i in range(n)]

        # z axis of female{i}: normal of the plane spanned by the neighboring links
        z_axes = []
        for i in range(n - 1):
            normal = np.cross(x_axes[i], x_axes[i + 1])
            z_axes.append(normal / np.linalg.norm(normal))
        # tail link: keep level as much as possible
        normal = np.array([0, 0, 1.0]) - x_axes[-1][2] * x_axes[-1]
        z_axes.append(normal / np.linalg.norm(normal))

        joint_yaw = [math.atan2(np.cross(x_axes[i], x_axes[i + 1]).dot(z_axes[i]), x_axes[i].dot(x_axes[i + 1])) \
                     for i in range(n - 1)]
        joint_roll = [0.0] + [math.atan2(np.cross(z_axes[i], z_axes[i + 1]).dot(x_axes[i + 1]), z_axes[i].dot(z_axes[i + 1])) \
                              for i in range(n - 1)]

        b = self.baselink_index
        rot = np.column_stack([x_axes[b], np.cross(z_axes[b], x_axes[b]), z_axes[b]])
        rpy = tft.euler_from_matrix(rot)

        center = np.array([(self.cylinder_radius + self.body_half_width + gap) / math.cos(angle / 2), 0, -self.grasp_offset])
        # the origin of female{i} is the tail side of the link
        center_from_baselink = rot.T.dot(center - points[b + 1])

        return joint_yaw, joint_roll, rpy, center_from_baselink


# common functions to move the robot w.r.t. the cylinder
class CylinderManipulation(BaseState):
    def __init__(self, robot, shape, joint_names, approach_yaw):
        BaseState.__init__(self, robot, outcomes=['succeeded', 'preempted'])
        self.shape = shape
        self.joint_names = joint_names
        self.approach_yaw = approach_yaw # x axis of the shape frame in the world frame
        self.nav_rate = rospy.get_param('~nav_rate', 20.0) # hz
        self.grasp_pose = None # actual attitude of the baselink and position of the cylinder after grasping

    # the position of the CoG to place the center of the cylinder at "pos", based on the current robot model.
    # the CoG from tf contains the extra module (= the grasped cylinder)
    def cogPos(self, pos, rpy, center_from_baselink):
        # the attitude is the target one to avoid the vibration by the feedback of the current attitude
        rot = tft.euler_matrix(rpy[0], rpy[1], rpy[2] + self.approach_yaw)[:3, :3]
        return np.array(pos) + rot.dot(self.cogFromBaselink() - center_from_baselink)

    # the position of the CoG in the baselink (female2) frame, based on the latest joint state
    def cogFromBaselink(self):
        ns = self.robot.robot_ns.strip('/')
        trans = self.robot.tf_buffer.lookup_transform(ns + '/cog', ns + '/female2', rospy.Time(0), rospy.Duration(0.5)).transform
        q = [trans.rotation.x, trans.rotation.y, trans.rotation.z, trans.rotation.w]
        return -tft.quaternion_matrix(q)[:3, :3].T.dot([trans.translation.x, trans.translation.y, trans.translation.z])

    # func(s) returns the angle, gap, tighten angle and cylinder position (s: 0 -> 1)
    def track(self, duration, func, settle_time = 2.0):
        rate = rospy.Rate(self.nav_rate)
        start_t = rospy.get_time()
        while True:
            if rospy.is_shutdown() or self.robot.getFlightState() != self.robot.HOVER_STATE:
                rospy.logerr(self.__class__.__name__ + ': the robot is not hovering, preempt!')
                return False

            t = rospy.get_time() - start_t
            if t > duration + settle_time:
                return True
            s = min(t / duration, 1.0)
            s = s ** 3 * (10 - 15 * s + 6 * s ** 2) # minimum jerk

            angle, gap, tighten, pos = func(s)
            joint_yaw, joint_roll, rpy, center = self.shape.calc(angle, gap)
            if self.grasp_pose is not None:
                rpy, center = self.grasp_pose
            joint_yaw = [min(y + tighten * w, self.yaw_limit) for y, w in zip(joint_yaw, self.tighten_ratio)]
            self.target_joint_yaw = joint_yaw
            self.robot.setJointAngle(self.joint_names, joint_yaw + joint_roll, timeout = -1)
            self.robot.rotateCog(rpy[0], rpy[1])
            self.robot.navigate(pos = self.cogPos(pos, rpy, center), rot = [0, 0, rpy[2] + self.approach_yaw], \
                                lin_vel = [0, 0, 0], ang_vel = [0, 0, 0])
            rate.sleep()

    yaw_limit = 1.55 # the limit of joint_yaw is pi / 2
    # the moment by the contact forces at joint_yaw2 is about twice as large as those at the both sides
    tighten_ratio = [0.5, 1.0, 0.5]

    # the cylinder blocks joint_yaw2 from reaching the target angle while it is grasped
    def isGrasping(self, tighten):
        joint_state = self.robot.getJointState()
        error = self.target_joint_yaw[1] - joint_state.position[joint_state.name.index('joint_yaw2')]
        rospy.loginfo('{}: the error of joint_yaw2 by the grasping force is {:.3f} rad'.format(self.__class__.__name__, error))
        return error > 0.4 * tighten


# change to the open helix, and approach to the cylinder from the side
class Approach(CylinderManipulation):
    def __init__(self, robot, shape, joint_names, approach_yaw, cylinder_pos, open_angle, open_gap, approach_distance):
        CylinderManipulation.__init__(self, robot, shape, joint_names, approach_yaw)
        self.cylinder_pos = np.array(cylinder_pos)
        self.open_angle = open_angle
        self.open_gap = open_gap
        self.approach_distance = approach_distance
        self.timeout = rospy.get_param('~approach/timeout', 40.0)
        self.duration = rospy.get_param('~approach/duration', 12.0)
        self.transform_duration = rospy.get_param('~approach/transform_duration', 15.0)

    def transform(self, target_angles, target_rpy):
        joint_state = self.robot.getJointState()
        joints = dict(zip(joint_state.name, joint_state.position))
        init_angles = np.array([joints[n] for n in self.joint_names])

        rate = rospy.Rate(self.nav_rate)
        start_t = rospy.get_time()
        s = 0
        while s < 1:
            if rospy.is_shutdown() or self.robot.getFlightState() != self.robot.HOVER_STATE:
                rospy.logerr('Approach: the robot is not hovering, preempt!')
                return False
            s = min((rospy.get_time() - start_t) / self.transform_duration, 1.0)
            angles = (1 - s) * init_angles + s * np.array(target_angles)
            self.robot.setJointAngle(self.joint_names, angles.tolist(), timeout = -1)
            self.robot.rotateCog(s * target_rpy[0], s * target_rpy[1])
            rate.sleep()

        return self.robot.setJointAngle(self.joint_names, target_angles, thresh = 0.1, timeout = self.timeout)

    def execute(self, userdata):
        joint_yaw, joint_roll, rpy, center = self.shape.calc(self.open_angle, self.open_gap)

        # change the joints and the attitude of the baselink slowly and synchronously to keep the stability
        if not self.transform(joint_yaw + joint_roll, rpy):
            return 'preempted'

        # regard the cylinder as being ahead of its actual position, and then shift to the actual position
        offset = self.approach_distance * np.array([math.cos(self.approach_yaw), math.sin(self.approach_yaw), 0])
        standby_pos = self.cogPos(self.cylinder_pos - offset, rpy, center)
        yaw = rpy[2] + self.approach_yaw
        self.robot.goPosYaw(standby_pos, yaw, timeout = -1)
        # the attitude of the baselink is checked, thus the target roll and pitch are also necessary
        if not self.robot.poseConvergenceCheck(self.timeout, target_pos = standby_pos, target_rot = [rpy[0], rpy[1], yaw], \
                                               pos_thresh = 0.1, vel_thresh = 0.1, rot_thresh = 0.15):
            return 'preempted'
        rospy.loginfo('Approach: reach the standby position, start to approach')

        if not self.track(self.duration, lambda s: (self.open_angle, self.open_gap, 0, self.cylinder_pos - (1 - s) * offset)):
            return 'preempted'
        return 'succeeded'


# wrap around the cylinder by winding the helix, and then tighten
class Wrap(CylinderManipulation):
    def __init__(self, robot, shape, joint_names, approach_yaw, cylinder_pos, open_angle, open_gap, tighten):
        CylinderManipulation.__init__(self, robot, shape, joint_names, approach_yaw)
        self.cylinder_pos = np.array(cylinder_pos)
        self.open_angle = open_angle
        self.open_gap = open_gap
        self.tighten = tighten
        self.duration = rospy.get_param('~wrap/duration', 12.0)
        self.tighten_duration = rospy.get_param('~wrap/tighten_duration', 4.0)

    def execute(self, userdata):
        close_angle = self.shape.contactAngle()
        if not self.track(self.duration, lambda s: (self.open_angle + s * (close_angle - self.open_angle), \
                                                    self.open_gap * (1 - s), 0, self.cylinder_pos)):
            return 'preempted'
        rospy.loginfo('Wrap: all links are around the cylinder, start to tighten')
        if not self.track(self.tighten_duration, lambda s: (close_angle, 0, s * self.tighten, self.cylinder_pos)):
            return 'preempted'
        if not self.isGrasping(self.tighten):
            rospy.logerr('Wrap: cannot grasp the cylinder, please check the position of the cylinder')
            return 'preempted'
        return 'succeeded'


# add the cylinder to the robot model for the gravity compensation, and carry it to the goal
class Carry(CylinderManipulation):
    def __init__(self, robot, shape, joint_names, approach_yaw, cylinder_pos, goal_pos, tighten, mass, height):
        CylinderManipulation.__init__(self, robot, shape, joint_names, approach_yaw)
        self.cylinder_pos = np.array(cylinder_pos)
        self.goal_pos = np.array(goal_pos)
        self.tighten = tighten
        self.mass = mass
        self.height = height
        self.lift_speed = rospy.get_param('~carry/lift_speed', 0.1) # average speed [m/s]
        self.speed = rospy.get_param('~carry/speed', 0.15) # average speed [m/s]
        self.load_num = rospy.get_param('~carry/load_num', 10)
        self.load_duration = rospy.get_param('~carry/load_duration', 5.0)
        self.add_extra_module_client = rospy.ServiceProxy(self.robot.robot_ns + '/add_extra_module', AddExtraModule)

    # the links are deflected by the grasping force, thus the planned pose is not consistent with the actual grasp.
    # if the planned one is used, the cylinder is inclined and slips when it leaves the ground.
    # the cylinder is still standing on the ground at the known position, so use it to get the actual relative pose.
    def measureGraspPose(self, duration = 1.0):
        rpys, centers = [], []
        start_t = rospy.get_time()
        while rospy.get_time() < start_t + duration and not rospy.is_shutdown():
            rpy = self.robot.getBaseRPY()
            rot = tft.euler_matrix(*rpy)[:3, :3]
            rpys.append([rpy[0], rpy[1], tft.euler_from_matrix(tft.rotation_matrix(rpy[2] - self.approach_yaw, [0, 0, 1]))[2]])
            centers.append(rot.T.dot(self.cylinder_pos - self.robot.getCogPos()) + self.cogFromBaselink())
            rospy.sleep(0.05)
        self.grasp_pose = (np.mean(rpys, axis = 0), np.mean(centers, axis = 0))
        rospy.loginfo('Carry: actual grasp pose: rpy {}, cylinder in female2 {}'.format(*self.grasp_pose))

    def removeCylinderFromModel(self):
        for i in range(self.load_num):
            req = AddExtraModuleRequest()
            req.action = AddExtraModuleRequest.REMOVE
            req.module_name = 'cylinder{}'.format(i + 1)
            try:
                self.add_extra_module_client(req)
            except rospy.ServiceException as e:
                rospy.logerr('Carry: fail to remove the cylinder from the robot model: {}'.format(e))

    # the mass is divided and added step by step, since the sudden increase of the thrust makes the cylinder slip
    def addCylinderToModel(self, index):
        rpy, center = self.grasp_pose
        r = self.shape.cylinder_radius

        req = AddExtraModuleRequest()
        req.action = AddExtraModuleRequest.ADD
        req.module_name = 'cylinder{}'.format(index + 1)
        req.parent_link_name = 'female2'
        req.transform.translation.x, req.transform.translation.y, req.transform.translation.z = center
        q = tft.quaternion_from_matrix(tft.euler_matrix(*rpy).T) # the cylinder is vertical
        req.transform.rotation.x, req.transform.rotation.y, req.transform.rotation.z, req.transform.rotation.w = q
        mass = self.mass / self.load_num
        req.inertia.m = mass
        req.inertia.ixx = req.inertia.iyy = mass * (3 * r ** 2 + self.height ** 2) / 12
        req.inertia.izz = mass * r ** 2 / 2
        try:
            return self.add_extra_module_client(req).status
        except rospy.ServiceException as e:
            rospy.logerr('Carry: fail to add the cylinder to the robot model: {}'.format(e))
            return False

    def execute(self, userdata):
        if self.robot.getFlightState() != self.robot.HOVER_STATE:
            return 'preempted'

        self.measureGraspPose()

        # shift the load from the ground to the robot
        angle = self.shape.contactAngle()
        for i in range(self.load_num):
            if not self.addCylinderToModel(i) or \
               not self.track(self.load_duration / self.load_num, lambda s: (angle, 0, self.tighten, self.cylinder_pos), settle_time = 0):
                self.removeCylinderFromModel()
                return 'preempted'

        # lift up vertically, and then move horizontally
        lift_pos = np.array([self.cylinder_pos[0], self.cylinder_pos[1], self.goal_pos[2]])
        pos = self.cylinder_pos
        for target, speed in [(lift_pos, self.lift_speed), (self.goal_pos, self.speed)]:
            duration = max(np.linalg.norm(target - pos) / speed, 1.0)
            if not self.track(duration, lambda s: (angle, 0, self.tighten, pos + s * (target - pos)), settle_time = 3.0):
                return 'preempted'
            if not self.isGrasping(self.tighten):
                rospy.logerr('Carry: the cylinder is dropped')
                self.removeCylinderFromModel()
                return 'preempted'
            pos = target

        rospy.loginfo('Carry: the cylinder is at the goal {}'.format(self.goal_pos))
        return 'succeeded'


# wrap around a light cylinder standing on the ground, and carry it (full vectoring mode)
class OrochiHxCylinderDemo():
    def __init__(self):
        self.robot = OrochiHxInterface()
        rospy.sleep(1.0) # wait for joint updated

        # joint_roll{i} is only available in the full vectoring mode
        start_t = rospy.get_time()
        while self.robot.joint_roll_ctrl_pub.get_num_connections() == 0 and rospy.get_time() < start_t + 10.0:
            rospy.sleep(0.1)
        start_t = rospy.get_time()
        while self.robot.joint_roll_ctrl_pub.get_num_connections() == 0 and rospy.get_time() < start_t + 10.0:
            rospy.sleep(0.1)
        if self.robot.joint_roll_ctrl_pub.get_num_connections() == 0:
            rospy.logerr('cylinder demo requires the full vectoring mode (joint_roll_ctrl is not subscribed)')
            return

        # the side frame of body{i} touching the cylinder is rotated by the gimbal roll,
        # thus the attitude feedback by the gimbal roll makes the cylinder slip down
        if rospy.get_param(self.robot.robot_ns + '/controller/gimbal_roll_feedback', False):
            rospy.logerr('cylinder demo requires "gimbal_roll_feedback: false" in FlightControl.yaml to keep grasping')
            return

        # cylinder standing on the ground
        radius = rospy.get_param('~cylinder/diameter', 0.3) / 2
        height = rospy.get_param('~cylinder/height', 0.8)
        density = rospy.get_param('~cylinder/density', 15.0) # expanded polystyrene [kg/m^3]
        mass = rospy.get_param('~cylinder/mass', density * math.pi * radius ** 2 * height)
        xy = rospy.get_param('~cylinder/pos', [2.0, 0.0]) # [m], world frame
        cylinder_pos = [xy[0], xy[1], height / 2]
        goal_pos = rospy.get_param('~goal_pos', [0.0, 0.0, 1.5]) # CoG of the cylinder
        rospy.loginfo('cylinder: radius {:.3f} m, mass {:.2f} kg, pos {}, goal {}'.format(radius, mass, cylinder_pos, goal_pos))

        shape = HelixShape(radius, \
                           link_rise = rospy.get_param('~link_rise', 0.06), # the cylinder is tilted by the grasping force if too large
                           grasp_offset = rospy.get_param('~grasp_offset', 0.05))
        approach_yaw = rospy.get_param('~approach/yaw', 0.0) # moving direction to approach the cylinder
        approach_distance = rospy.get_param('~approach/distance', 0.8)
        open_angle = rospy.get_param('~open_angle', 0.8) # azimuth angle for each link before wrapping, unstable if too small (close to a straight line)
        open_gap = rospy.get_param('~open_gap', 0.12)
        tighten = rospy.get_param('~tighten', 0.25) # additional angle of joint_yaw2 (half for the other joint_yaw) to generate the grasping force [rad]

        joint_names = ['joint_yaw{}'.format(i + 1) for i in range(shape.link_num - 1)] + \
                      ['joint_roll{}'.format(i + 1) for i in range(shape.link_num)]

        if shape.contactAngle() + tighten > Wrap.yaw_limit:
            rospy.logwarn('the cylinder is too thin for the range of joint_yaw')

        self.sm_top = smach.StateMachine(outcomes=['succeeded', 'preempted'])
        self.sm_top.userdata.flags = {}
        self.sm_top.userdata.extra = {}

        with self.sm_top:
            common = [self.robot, shape, joint_names, approach_yaw, cylinder_pos]
            states = [('Start', Start(self.robot)),
                      ('Arm', Arm(self.robot)),
                      ('Takeoff', Takeoff(self.robot)),
                      ('Approach', Approach(*common, open_angle = open_angle, open_gap = open_gap, \
                                            approach_distance = approach_distance)),
                      ('Wrap', Wrap(*common, open_angle = open_angle, open_gap = open_gap, tighten = tighten)),
                      ('Carry', Carry(*common, goal_pos = goal_pos, tighten = tighten, mass = mass, height = height))]

            for i, (name, state) in enumerate(states):
                next_state = states[i + 1][0] if i + 1 < len(states) else 'succeeded'
                smach.StateMachine.add(name, state,
                                       transitions={'succeeded':next_state,
                                                    'preempted':'preempted'},
                                       remapping={'flags':'flags', 'extra':'extra'})

            self.sis = smach_ros.IntrospectionServer('task_smach_server', self.sm_top, '/SM_ROOT')

        self.sis.start()
        outcome = self.sm_top.execute()
        rospy.loginfo('cylinder demo: {}. the robot keeps hovering'.format(outcome))

        self.sis.stop()


if __name__ == '__main__':

    rospy.init_node('orochi_hx_cylinder_demo')

    demo = OrochiHxCylinderDemo()
