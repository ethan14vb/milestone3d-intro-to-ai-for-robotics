#!/bin/bash
# Step 9: IR calibration and real feature data.
#   ./step09.sh                          the fit on synthetic readings (no robot): ends with "selftest PASS"
#   ./step09.sh record SENSOR DIST [TARGET]   50 readings of one sensor at one tape mark -> logs/ir_raw.csv
#                                        e.g. ./step09.sh record front_center_left 0.05 table_leg
#   ./step09.sh fit                      fit Equation 2 per sensor -> logs/ir_calib.json
#   ./step09.sh rref                     the wall servo's range (robot 0.30 m from a wall on its left): -> R_REF
#   ./step09.sh teleop N                 drive the route by teleop, recording the bag logs/teleop_N
#   ./step09.sh learn-door N             the mission in learning mode on the robot -> logs/learn_real_N.log
#   ./step09.sh label                    replay the teleop bags, suggest the labels -> logs/real_labeled.csv
#                                        (then fill the column 'label' from the video and the tape marks)
#   ./step09.sh learn                    the real CPTs from logs/real_labeled.csv, next to the simulated ones
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step09.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
WS=$(cd ../.. && pwd)
source ./robot.env
ROS='source /opt/ros/jazzy/setup.bash && { [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; };'
ros() { docker run --rm -i -v "$PWD:/m3d" -w /m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s'; }
cleanup() {
  docker exec m3d_robot pkill -INT -f 'ros2 bag record' >/dev/null 2>&1 && sleep 3   # close the bag cleanly
  docker stop -t 3 m3d_robot >/dev/null 2>&1
  docker run --rm -v "$PWD:/m3d" "$IMG" chown -R "$(id -u):$(id -g)" /m3d/logs >/dev/null 2>&1
}
trap cleanup EXIT
need_domain() { [ -n "$DOMAIN" ] || { echo "set DOMAIN (the robot's domain ID) in robot.env first"; exit 1; }; }
robot() { docker run --rm -it --net=host -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v "$WS:/ws" -w /ws/src/m3d "$IMG" bash -c "$ROS $1"; }
start_robot() {
  docker run -d --rm --init --name m3d_robot --net=host -e ROS_DOMAIN_ID="$DOMAIN" \
    -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -v "$WS:/ws" -w /ws/src/m3d "$IMG" sleep infinity >/dev/null
}
MODE=${1:-selftest}

case "$MODE" in
  selftest)
    ros <<'EOF' 2>&1 | logged
# no robot: the fit on synthetic readings; ends with "selftest PASS"
python3 tools/ir_calib.py selftest
EOF
    ;;
  record)
    need_domain
    [ -n "$3" ] || { echo "usage: ./step09.sh record SENSOR DIST [TARGET]"; exit 1; }
    robot "python3 tools/ir_calib.py record --sensor $2 --dist $3 ${4:+--target $4}"
    ;;
  fit)
    ros <<'EOF' 2>&1 | logged
python3 tools/ir_calib.py fit logs/ir_raw.csv -o logs/ir_calib.json
# per sensor: I0, s, the residuals in cm, the no-return level; compare s with 0.0365 m of Equation 2
EOF
    ;;
  rref)
    need_domain
    # robot at the center of the cell next to a wall (0.30 m from it, wall on the left); put the value in robot.env
    robot "python3 tools/ir_calib.py rref --calib logs/ir_calib.json" 2>&1 | logged
    ;;
  teleop)
    need_domain; N=${2:?usage: ./step09.sh teleop N}
    # drive the route (front lane, aisle, back lane, door) while the bag records; Ctrl+C in teleop ends it
    start_robot
    gnome-terminal --title="bag teleop_$N" -- docker exec -it m3d_robot bash -c "$ROS ros2 bag record \
      -o logs/teleop_$N /ir_intensity /hazard_detection /imu /odom /mouse"
    T=$([ "$STAMPED" = true ] && echo '--ros-args -p stamped:=true')
    docker exec -it m3d_robot bash -c "$ROS ros2 run teleop_twist_keyboard teleop_twist_keyboard $T"
    ;;
  learn-door)
    need_domain; N=${2:?usage: ./step09.sh learn-door N}
    # label each 'DOORNET ... learn' line of the log as door / other from the video
    start_robot
    docker exec -it m3d_robot bash -c "$ROS ros2 run m3d mission --learn-door 20 --calib logs/ir_calib.json \
      ${R_REF:+--r-ref $R_REF} --ros-args -p use_sim_time:=false -p stamped:=$STAMPED" 2>&1 \
      | tee "logs/learn_real_$N.log"
    ;;
  label)
    ros <<'EOF' 2>&1 | logged
# the belief along each teleop drive over the map (logs/replay_teleop_N.png), and its windows as WIN lines
for b in logs/teleop_*/; do
  n=$(basename "$b"); python3 tools/replay.py "logs/$n" -o "logs/replay_$n" --calib logs/ir_calib.json
done
python3 tools/label_windows.py logs/replay_teleop_*.log $(ls logs/learn_real_*.log 2>/dev/null) \
-o logs/real_labeled.csv --suggest
# then fill the column 'label' from the video and the tape marks
EOF
    ;;
  learn)
    ros <<'EOF' 2>&1 | logged
python3 tools/learn_cpts.py logs/real_labeled.csv -o logs/cpts_real.json --compare \
logs/cpts_sim.json
EOF
    ;;
  *) sed -n '2,14p' "$0"; exit 1 ;;
esac
