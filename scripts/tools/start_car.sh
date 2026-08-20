#!/bin/bash

echo "=============================="
echo "  Wheeltec X5 Robot Starting"
echo "=============================="


# ROS2环境
source /opt/ros/humble/setup.bash

# 工作空间
source ~/turtle_ws/install/setup.bash


# 等待系统初始化
sleep 5


echo "Starting Wheeltec Robot..."


# 启动机器人底盘
ros2 launch turn_on_wheeltec_robot \
turn_on_wheeltec_robot.launch.py
