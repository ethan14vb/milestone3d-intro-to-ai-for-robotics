cd ../.. && colcon build --packages-select m3d && source install/setup.bash && cd \
src/m3d
# m3d mission ("Package not found": package.xml did not parse)
ros2 pkg executables m3d
ros2 run m3d mission --help | head -2
# on the robot, three of each, the tape value typed after each run
python3 tools/odom_check.py drive --distance 1.0
python3 tools/odom_check.py turn
column -s, -t < logs/odom_check.csv
# one row per run: odom_err and mouse_err in m, imu_err_deg in degrees (they go into Step 11)
# while your node drives ('your node' above)
ros2 topic info /cmd_vel --verbose | grep -E 'Node name|Topic type:|Endpoint type'
# the PUBLISHER m3d_mission and the SUBSCRIPTION motion_control with the same type
