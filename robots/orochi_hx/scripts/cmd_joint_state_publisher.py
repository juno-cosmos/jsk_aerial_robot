#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
指令関節角度 (<group>_ctrl, e.g. joints_ctrl / gimbals_ctrl) をまとめて
1つの sensor_msgs/JointState として publish する (rosbag 可視化用)。

  sub: ~ctrl_topics の各 topic  (sensor_msgs/JointState, 部分的な関節のみでも可)
       ~real_joint_states       (sensor_msgs/JointState, 実機の関節角度)
  pub: ~output                  (sensor_msgs/JointState, URDF の全可動関節)

- 一度も指令が来ていない関節は、~fallback_to_real が true なら実機の角度、
  false なら 0 を表示する。
- name が空の ctrl msg は servo_bridge と同様に
  servo_controller/<group>/controllerN/name の順に対応付ける
  (Servo.yaml が rosparam に load されている必要がある)。
- continuous 関節 (rotor) は 0 で埋める。
- 実機の joint_states を受け取るたびに、その stamp で publish する
  (rosbag play に --clock が無く sim time が進まない場合でも動くように)。
"""

import rospy
from sensor_msgs.msg import JointState
from urdf_parser_py.urdf import URDF


class CmdJointStatePublisher(object):
    def __init__(self):
        self.ctrl_topics = rospy.get_param("~ctrl_topics", ["joints_ctrl", "gimbals_ctrl"])
        self.fallback_to_real = rospy.get_param("~fallback_to_real", True)
        description = rospy.get_param("~robot_description", "robot_description")

        robot = URDF.from_parameter_server(description)
        self.joint_names = [j.name for j in robot.joints
                            if j.type in ("revolute", "continuous", "prismatic")]

        self.cmd = {}   # 指令値
        self.real = {}  # 実機の値

        self.pub = rospy.Publisher("~output", JointState, queue_size=1)
        self.subs = []
        for topic in self.ctrl_topics:
            group = topic[:-len("_ctrl")] if topic.endswith("_ctrl") else topic
            self.subs.append(rospy.Subscriber(topic, JointState, self.ctrl_cb, group, queue_size=10))
        self.subs.append(rospy.Subscriber("real_joint_states", JointState, self.real_cb, queue_size=10))

    def group_names(self, group):
        # servo_bridge と同じく controller1, controller2, ... の順
        param = rospy.get_param("servo_controller/" + group, {})
        keys = [k for k in param.keys() if k.startswith("controller")]
        keys.sort(key=lambda k: int(k[len("controller"):]))
        return [param[k]["name"] for k in keys]

    def ctrl_cb(self, msg, group):
        names = list(msg.name)
        if len(names) == 0:
            names = self.group_names(group)
            if len(names) != len(msg.position):
                rospy.logwarn_throttle(5.0, "[cmd_joint_state_publisher] cannot resolve unnamed %s_ctrl (%d positions, %d servos in rosparam)",
                                       group, len(msg.position), len(names))
                return
        for n, p in zip(names, msg.position):
            self.cmd[n] = p

    def real_cb(self, msg):
        for n, p in zip(msg.name, msg.position):
            self.real[n] = p
        self.publish(msg.header.stamp)

    def publish(self, stamp):
        msg = JointState()
        msg.header.stamp = stamp
        for n in self.joint_names:
            if n in self.cmd:
                p = self.cmd[n]
            elif self.fallback_to_real and n in self.real:
                p = self.real[n]
            else:
                p = 0.0
            msg.name.append(n)
            msg.position.append(p)
        self.pub.publish(msg)


if __name__ == "__main__":
    rospy.init_node("cmd_joint_state_publisher")
    CmdJointStatePublisher()
    rospy.spin()
