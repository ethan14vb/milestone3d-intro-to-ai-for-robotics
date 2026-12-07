#!/bin/bash
# Step 4: planning, execution and stopping.
#   ./step04.sh             the planner's self-test (about 50 s), then one trial with the Gazebo window
#   ./step04.sh gui         the trial with the Gazebo window only
#   ./step04.sh selftest    the self-test only
# The trial: Gazebo and a window with /m3d/status (also appended to logs/check/step04.txt) open, the mission runs
# in this terminal; when it prints STOP or TIMEOUT and exits (or on Ctrl+C), everything closes.
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step04.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
ROS='source /opt/ros/jazzy/setup.bash &&'
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }
MODE=${1:-all}
WORLD=${WORLD:-room206_v2}                          # another world: WORLD=room206_v0 ./step04.sh gui

cleanup() {
  docker stop -t 5 m3d_sim >/dev/null 2>&1
  docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1
}
trap cleanup EXIT

if [ "$MODE" = all ] || [ "$MODE" = selftest ]; then
  ros <<'EOF' 2>&1 | logged
# the planner's self-test in the model (about 50 s): "reached 10/10"
python3 provided/room206.py
EOF
fi

if [ "$MODE" = all ] || [ "$MODE" = gui ]; then
  # 1. the simulation with its window (domain 12, host network), in a named container in the background
  xhost +local:root >/dev/null 2>&1
  docker run -d --rm --name m3d_sim --net=host -e ROS_DOMAIN_ID=12 \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix --device /dev/dri \
    -v "$PWD:/m3d" -w /m3d "$IMG" \
    bash -c "$ROS ros2 launch sim/sim_c3.launch.py world:=$WORLD x:=7.9 y:=8.9 yaw:=3.1416 gui:=true" >/dev/null
  echo "waiting for the simulation..."
  until docker exec m3d_sim bash -c "$ROS timeout 3 ros2 topic echo --once /odom" >/dev/null 2>&1; do sleep 1; done

  # 2. side windows, closed when the container stops: the launch output, and /m3d/status into the check record
  # PLAN after every macro-action (the action, the belief mean, P(doorway)), OBSTACLE when a bump is marked,
  # EDGE and DOORNET where the west wall ends, ANCHOR when the door check fixes the pose, then STOP or TIMEOUT
  gnome-terminal --title=launch -- docker logs -f m3d_sim
  echo "--- $(date '+%F %T') trial in $WORLD, /m3d/status:" | logged >/dev/null
  gnome-terminal --title=m3d_status -- bash -c "docker exec -e PYTHONUNBUFFERED=1 m3d_sim bash -c \
    '$ROS ros2 topic echo /m3d/status std_msgs/msg/String --field data' 2>&1 | tee -a '$LOG'"

  # 3. the mission in this terminal; it exits after its STOP or TIMEOUT line
  docker exec -it m3d_sim bash -c "$ROS python3 m3d/mission.py --debug-gt --ros-args -p use_sim_time:=true"
  sleep 2                                           # let the status window print the last line
fi

# the same, for a trial of Step 5 (once ./step05.sh has run)
if [ -f logs/room206_v2_4.log ]; then
  grep -E 'PLAN|OBSTACLE|EDGE|DOORNET|ANCHOR|STOP|TIMEOUT' logs/room206_v2_4.log 2>&1 | logged
fi
