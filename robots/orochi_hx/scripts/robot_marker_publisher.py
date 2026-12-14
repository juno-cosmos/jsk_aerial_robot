#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
URDF の visual を単色の MarkerArray として publish する (rosbag 可視化用)。
rviz の RobotModel は色を変えられず、.dae に埋め込まれた色が使われるため、
指令角度のモデルを赤などで表示したいときにこちらを使う。

  pub: ~markers (visualization_msgs/MarkerArray, latched)
  params:
    ~robot_description : URDF の rosparam 名 (default: robot_description)
    ~tf_prefix         : 各 link frame の prefix (e.g. orochi_hx_cmd)
    ~color             : [r, g, b, a] (default: [1, 0, 0, 0.5])

marker は frame_locked なので、TF (robot_state_publisher) が更新されれば追従する。
"""

import rospy
from geometry_msgs.msg import Pose
from tf.transformations import quaternion_from_euler
from urdf_parser_py.urdf import URDF, Mesh, Box, Cylinder, Sphere
from visualization_msgs.msg import Marker, MarkerArray


def origin_to_pose(origin):
    pose = Pose()
    pose.orientation.w = 1.0
    if origin is None:
        return pose
    xyz = origin.xyz if origin.xyz is not None else [0, 0, 0]
    rpy = origin.rpy if origin.rpy is not None else [0, 0, 0]
    pose.position.x, pose.position.y, pose.position.z = xyz
    q = quaternion_from_euler(*rpy)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
    return pose


def main():
    rospy.init_node("robot_marker_publisher")
    description = rospy.get_param("~robot_description", "robot_description")
    tf_prefix = rospy.get_param("~tf_prefix", "")
    color = rospy.get_param("~color", [1.0, 0.0, 0.0, 0.5])

    robot = URDF.from_parameter_server(description)

    msg = MarkerArray()
    marker_id = 0
    for link in robot.links:
        for visual in link.visuals:
            g = visual.geometry
            m = Marker()
            m.header.frame_id = (tf_prefix + "/" + link.name) if tf_prefix else link.name
            m.header.stamp = rospy.Time(0)  # 最新の TF を使う
            m.ns = link.name
            m.id = marker_id
            m.action = Marker.ADD
            m.frame_locked = True
            m.pose = origin_to_pose(visual.origin)
            m.color.r, m.color.g, m.color.b, m.color.a = color
            if isinstance(g, Mesh):
                m.type = Marker.MESH_RESOURCE
                m.mesh_resource = g.filename
                m.mesh_use_embedded_materials = False
                s = g.scale if g.scale is not None else [1.0, 1.0, 1.0]
                m.scale.x, m.scale.y, m.scale.z = s
            elif isinstance(g, Box):
                m.type = Marker.CUBE
                m.scale.x, m.scale.y, m.scale.z = g.size
            elif isinstance(g, Cylinder):
                m.type = Marker.CYLINDER
                m.scale.x = m.scale.y = 2.0 * g.radius
                m.scale.z = g.length
            elif isinstance(g, Sphere):
                m.type = Marker.SPHERE
                m.scale.x = m.scale.y = m.scale.z = 2.0 * g.radius
            else:
                continue
            msg.markers.append(m)
            marker_id += 1

    pub = rospy.Publisher("~markers", MarkerArray, queue_size=1, latch=True)
    pub.publish(msg)
    rospy.loginfo("[robot_marker_publisher] publish %d markers (tf_prefix: %s)", len(msg.markers), tf_prefix)
    rospy.spin()


if __name__ == "__main__":
    main()
