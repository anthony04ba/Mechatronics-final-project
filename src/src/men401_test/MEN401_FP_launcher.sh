#!/bin/bash

echo "Cleaning old ROS/Gazebo/Nav2 processes..."

pkill -9 -f nav2
pkill -9 -f slam_toolbox
pkill -9 -f async_slam_toolbox_node
pkill -9 -f rviz2
pkill -9 -f static_transform_publisher
pkill -9 -f robot_state_publisher
pkill -9 -f gazebo
pkill -9 -f gzserver
pkill -9 -f gzclient
pkill -9 -f spawn_entity.py

sleep 3

echo "Starting maze stack..."

source /opt/ros/humble/setup.bash

cd /home/anthony/men_401_FP || exit
source install/setup.bash

export TURTLEBOT3_MODEL=burger
export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:/home/anthony/men_401_FP/src/men401_test/models

# Gazebo maze
ros2 launch gazebo_ros gazebo.launch.py \
  world:=/home/anthony/men_401_FP/src/men401_test/worlds/maze_world.world &

sleep 7

# Spawn TurtleBot3 Burger at fixed start
ros2 run gazebo_ros spawn_entity.py \
  -entity burger \
  -file /opt/ros/humble/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf \
  -x 0.0 -y 0.3 -z 0.05 -Y 0.0

sleep 2

# TF fixes
ros2 run tf2_ros static_transform_publisher \
  0 0 0.01 0 0 0 base_footprint base_link &

ros2 run tf2_ros static_transform_publisher \
  0 0 0.12 0 0 0 base_footprint base_scan &

sleep 2

# SLAM Toolbox
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true &

sleep 5

# Nav2 with custom maze params
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=/home/anthony/men_401_FP/src/men401_test/nav2_maze_params.yaml &

sleep 6

# RViz
LIBGL_ALWAYS_SOFTWARE=1 rviz2 --ros-args -p use_sim_time:=true &&

wait
