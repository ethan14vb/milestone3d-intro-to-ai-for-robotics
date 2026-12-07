#!/bin/bash
# Start the Create 3 simulation headless (Xvfb display for the IR/cliff ray sensors), wait for /odom, run "$@".
#   in_sim.sh <world> <x> <y> <yaw> <command...>
# Parallel trials: run each container on Docker's default bridge network with its own ROS_DOMAIN_ID (docker run
# -e ROS_DOMAIN_ID=k). Do not use ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: the simulation starts about 25 ROS
# processes, and Fast DDS's localhost discovery misses the ones started last (the mission among them).
source /opt/ros/jazzy/setup.bash
export GZ_IP=127.0.0.1 GZ_PARTITION=m3d_${ROS_DOMAIN_ID:-0}
Xvfb :99 -screen 0 640x480x24 >/dev/null 2>&1 &
export DISPLAY=:99
W=$1 X=$2 Y=$3 YAW=$4; shift 4
ros2 launch /m3d/sim/sim_c3.launch.py worlds:=${WORLDS:-/m3d/worlds} world:=$W x:=$X y:=$Y yaw:=$YAW > /tmp/launch.log 2>&1 &
for i in $(seq 90); do
  timeout 3 ros2 topic echo --once /odom >/dev/null 2>&1 && break
  sleep 1
done
sleep 3
"$@"
