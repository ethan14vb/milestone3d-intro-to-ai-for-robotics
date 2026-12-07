#!/bin/bash
# Step 1: the simulated Create 3.
#   ./step01.sh             Gazebo with its window and teleop, then the headless sensor check
#   ./step01.sh headless    the headless sensor check only (its output goes to logs/check/step01.txt)
# The Gazebo window and the side terminals close by themselves when the script ends.
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step01.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ROS='source /opt/ros/jazzy/setup.bash &&'
MODE=${1:-all}

stop_sim() { docker stop -t 5 m3d_sim >/dev/null 2>&1; }
trap stop_sim EXIT                                  # runs however the script ends, Ctrl+C included

if [ "$MODE" != headless ]; then
  # the simulation with its window, in a named container in the background. Domain 12 and the host network, so
  # that it cannot meet the headless check (domain 11) below
  xhost +local:root >/dev/null 2>&1
  docker run -d --rm --name m3d_sim --net=host -e ROS_DOMAIN_ID=12 \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri \
    -v "$PWD:/m3d" -w /m3d "$IMG" \
    bash -c "$ROS ros2 launch sim/sim_c3.launch.py world:=room206_v0 x:=7.9 y:=8.9 yaw:=3.1416 gui:=true" >/dev/null
  echo "waiting for the simulation..."
  until docker exec m3d_sim bash -c "$ROS timeout 3 ros2 topic echo --once /odom" >/dev/null 2>&1; do sleep 1; done

  # side windows; each one closes when the container stops
  gnome-terminal --title=launch -- docker logs -f m3d_sim
  # 7 named readings, about 15 with nothing in range
  gnome-terminal --title=ir_intensity -- docker exec -it m3d_sim bash -c "$ROS ros2 topic echo /ir_intensity"
  # BUMP detections, by bumper zone
  gnome-terminal --title=hazard_detection -- docker exec -it m3d_sim bash -c "$ROS ros2 topic echo /hazard_detection"
  # for the measures only; the mission never reads it
  gnome-terminal --title=ground_truth -- docker exec -it m3d_sim bash -c "$ROS ros2 topic echo /sim_ground_truth_pose"

  # teleop in this terminal: drive into a table leg, watch the IR and the bumps, then Ctrl+C to go on
  docker exec -it m3d_sim bash -c "$ROS ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true"
  stop_sim                                          # closes Gazebo and the side windows
fi

# the headless check, robot facing the west wall 0.1 m from its bumper (in the aisle); its own container
# ("average rate" in double quotes: the assignment's single quotes end the bash -c '...' string)
docker run --rm -e ROS_DOMAIN_ID=11 -v "$PWD:/m3d" "$IMG" \
/m3d/sim/in_sim.sh room206_v0 0.27 4.9 3.1416 bash -c '
ros2 topic list | grep -E \
"^/(cmd_vel|hazard_detection|imu|ir_intensity|odom|sim_ground_truth_pose)$"
ros2 topic echo /ir_intensity --once | grep -E "frame_id|value"
timeout 8 ros2 topic hz /ir_intensity | grep "average rate" | tail -1
timeout 8 ros2 topic hz /imu | grep "average rate" | tail -1
ros2 topic echo /sim_ground_truth_pose --once --field pose.pose.position' 2>&1 | logged
# the six topics; seven readings named side_left ... right, in that order: 15 (no return) on the sides, and
# about 75-80, 145-151 and 72-78 for front_left, front_center_left, front_center_right (they vary from run to
# run; 149 is 0.115 m by Equation 2: the sensor sits a little behind the bumper's front)
# both rates about 45 Hz: the 62 Hz of the robot's topics, on a simulation that runs slower than real time
# (the IR values change at 20 Hz, Step 1)
# the true position: x = 0.27, y = 4.90
