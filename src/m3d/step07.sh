export ROS_DOMAIN_ID=<the robot's domain ID> RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 topic list --no-daemon --spin-time 10
# expect /battery_state /cmd_vel /hazard_detection /imu /ir_intensity /mouse /odom /wheel_vels ... (about 25)
# geometry_msgs/msg/Twist on Humble firmware; TwistStamped on newer firmware
ros2 topic info /cmd_vel
ros2 topic hz /ir_intensity # about 62 Hz over good Wi-Fi
ros2 topic hz /odom # about 20 Hz
ros2 topic echo /battery_state --once
# 7 readings; hold a hand 5 cm in front: the front values rise to hundreds
ros2 topic echo /ir_intensity --once

# the usage line of the reference's arguments
python3 m3d/mission.py --help | head -3
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" -w /m3d air-robotics:create3 \
/m3d/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 bash -c '
python3 m3d/mission.py --timeout 30 --ros-args -p use_sim_time:=true -p \
stamped:=false > /tmp/m.log 2>&1 &
sleep 12
ros2 node info /m3d_mission | sed -n "/Subscribers/,/Service Servers/p" | grep -v \
Service
ros2 topic info /cmd_vel --verbose | grep -E "Node name|Topic type:|Endpoint type"
kill -INT %1; wait'
# subscribers /hazard_detection /imu /ir_intensity /odom (and /clock); publishers /cmd_vel /m3d/belief
# /m3d/status
# /cmd_vel: m3d_mission publishes geometry_msgs/msg/Twist, motion_control subscribes TwistStamped. The
# simulation's cmd_vel_bridge (a ros_gz_bridge of irobot_create_gz) is listed as a TwistStamped
# publisher too: it relays the Gazebo topic /cmd_vel to ROS. Without -p stamped:=false the mission's type is
# the same as motion_control's, and the robot drives
