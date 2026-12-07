# the same number on both machines; 0-101
export ROS_DOMAIN_ID=<your team number>
# Fast DDS, the RMW set on the robot in Step 7a
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 run demo_nodes_cpp talker # machine 1
# machine 2: must print "I heard: [Hello World: n]"
ros2 run demo_nodes_cpp listener

docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" air-robotics:create3 \
/m3d/sim/in_sim.sh room206_v0 7.9 8.9 3.1416 \
python3 /m3d/tools/safety_test.py > logs/check/step06.txt 2>&1
grep -E 'PASS|FAIL' logs/check/step06.txt
# PASS stale: stops within 1 s / stays stopped / drives on after the sensor returns
# PASS Ctrl-C: last command is zero / robot stops within 1 s
# PASS limits: max |v| = 0.150 <= 0.2, max |w| = 1.000 <= 1.2 (179 commands in the reference)
# ALL PASS
