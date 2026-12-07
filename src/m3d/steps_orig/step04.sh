# the planner's self-test in the model (about 50 s): "reached 10/10"
python3 provided/room206.py
# one trial with the Gazebo window, three terminals, each in src/m3d:
ros2 launch sim/sim_c3.launch.py world:=room206_v2 x:=7.9 y:=8.9 yaw:=3.1416 \
gui:=true
python3 m3d/mission.py --debug-gt --ros-args -p use_sim_time:=true
ros2 topic echo /m3d/status --field data
# PLAN after every macro-action (the action, the belief mean, P(doorway)), OBSTACLE when a bump is marked,
# EDGE and DOORNET where the west wall ends, ANCHOR when the door check fixes the pose, then STOP or TIMEOUT
# the same, for a trial of Step 5
grep -E 'PLAN|OBSTACLE|EDGE|DOORNET|ANCHOR|STOP|TIMEOUT' logs/room206_v2_4.log
