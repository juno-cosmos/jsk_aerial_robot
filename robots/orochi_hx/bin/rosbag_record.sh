#!/bin/bash
# usage: rosrun orochi_hx rosbag_record.sh [name] [robot_ns] [extra topics...]
#   e.g. rosrun orochi_hx rosbag_record.sh hover_fail
#        -> logs/hover_fail_2026-10-26-11-30-00.bag

if [ $# -ne 1 ];then
    echo "Usage: rosrun orochi_hx rosbag_record.sh file_name_prefix";
    exit 1
fi

rosbag record -a -x ".*/cloud_registered.*" -o $1
