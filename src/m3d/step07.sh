#!/bin/bash
# Step 7: network and ROS 2 connection.
#   ./step07.sh          the mission's interface in simulation: stamped:=false publishes Twist, which nobody takes
#   ./step07.sh robot    7b: the robot's topics from the laptop (robot on, DOMAIN in robot.env); the /cmd_vel type
#                        it prints decides STAMPED in robot.env
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step07.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
source ./robot.env
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }

if [ "$1" = robot ]; then
  [ -n "$DOMAIN" ] || { echo "set DOMAIN (the robot's domain ID) in robot.env first"; exit 1; }
  # the commands that run forever (topic hz) are cut after 10 s
  docker run --rm -i --net=host -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp "$IMG" \
    bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s' <<'EOF' 2>&1 | logged
ros2 topic list --no-daemon --spin-time 10
# expect /battery_state /cmd_vel /hazard_detection /imu /ir_intensity /mouse /odom /wheel_vels ... (about 25)
# geometry_msgs/msg/Twist on Humble firmware; TwistStamped on newer firmware
ros2 topic info /cmd_vel
timeout 10 ros2 topic hz /ir_intensity | tail -3 # about 62 Hz over good Wi-Fi
timeout 10 ros2 topic hz /odom | tail -3 # about 20 Hz
ros2 topic echo /battery_state --once
# 7 readings; hold a hand 5 cm in front: the front values rise to hundreds
ros2 topic echo /ir_intensity --once
EOF
  exit 0
fi

ros <<'EOF' 2>&1 | logged
# the usage line of the reference's arguments
python3 m3d/mission.py --help | head -3
EOF
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" -w /m3d "$IMG" \
/m3d/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 bash -c '
python3 m3d/mission.py --timeout 30 --ros-args -p use_sim_time:=true -p \
stamped:=false > /tmp/m.log 2>&1 &
sleep 12
ros2 node info /m3d_mission | sed -n "/Subscribers/,/Service Servers/p" | grep -v \
Service
ros2 topic info /cmd_vel --verbose | grep -E "Node name|Topic type:|Endpoint type"
kill -INT %1; wait' 2>&1 | logged
# subscribers /hazard_detection /imu /ir_intensity /odom (and /clock); publishers /cmd_vel /m3d/belief
# /m3d/status
# /cmd_vel: m3d_mission publishes geometry_msgs/msg/Twist, motion_control subscribes TwistStamped. The
# simulation's cmd_vel_bridge (a ros_gz_bridge of irobot_create_gz) is listed as a TwistStamped
# publisher too: it relays the Gazebo topic /cmd_vel to ROS. Without -p stamped:=false the mission's type is
# the same as motion_control's, and the robot drives
