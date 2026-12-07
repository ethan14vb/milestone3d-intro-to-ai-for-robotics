gnome-terminal -- bash -c 'docker build -t air-robotics:create3 sim
ros2 launch sim/sim_c3.launch.py world:=room206_v0 x:=7.9 y:=8.9 yaw:=3.1416 \
gui:=true'
# drive into a table leg
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
# 7 named readings, about 15 with nothing in range
ros2 topic echo /ir_intensity
ros2 topic echo /hazard_detection # BUMP detections, by bumper zone
# for the measures only; the mission never reads it
ros2 topic echo /sim_ground_truth_pose

docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" air-robotics:create3 \
/m3d/sim/in_sim.sh room206_v0 0.27 4.9 3.1416 bash -c '
ros2 topic list | grep -E \
"^/(cmd_vel|hazard_detection|imu|ir_intensity|odom|sim_ground_truth_pose)$"
ros2 topic echo /ir_intensity --once | grep -E "frame_id|value"
timeout 8 ros2 topic hz /ir_intensity | grep 'average rate' | tail -1
timeout 8 ros2 topic hz /imu | grep 'average rate' | tail -1
ros2 topic echo /sim_ground_truth_pose --once --field pose.pose.position'
# the six topics; seven readings named side_left ... right, in that order: 15 (no return) on the sides, and
# about 75-80, 145-151 and 72-78 for front_left, front_center_left, front_center_right (they vary from run to
# run; 149 is 0.115 m by Equation 2: the sensor sits a little behind the bumper's front)
# both rates about 45 Hz: the 62 Hz of the robot's topics, on a simulation that runs slower than real time
# (the IR values change at 20 Hz, Step 1)
# the true position: x = 0.27, y = 4.90
