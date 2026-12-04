#!/bin/bash
# usage: rosrun orochi_hx rosbag_record.sh [name]
#   e.g. rosrun orochi_hx rosbag_record.sh hover_fail
#        -> <orochi_hx>/logs/hover_fail_2026-10-26-11-30-00.bag

if [ $# -ne 1 ];then
    echo "Usage: rosrun orochi_hx rosbag_record.sh file_name_prefix";
    exit 1
fi

LOG_DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)/logs"
mkdir -p "${LOG_DIR}"
echo "Saving rosbag to ${LOG_DIR}"

rosbag record -a -x ".*/cloud_registered.*" -o "${LOG_DIR}/$1"
