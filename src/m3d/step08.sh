#!/bin/bash
# Step 8: first motion and odometry.
#   ./step08.sh           build the package (in the container) and check that "ros2 run m3d mission" finds it
#   ./step08.sh shell     a shell on the robot (DOMAIN in robot.env) for the manual list of Step 8: undock,
#                         parameters, teleop, built-in motions, dock; the commands are printed when it opens
#   ./step08.sh odom      the odometry check: 3 drives and 3 turns, the tape value typed after each run
#   ./step08.sh node      the mission on the real robot from the marked start, /m3d/status and the /cmd_vel
#                         type in side windows; Ctrl+C stops it (check that the robot stops at once)
cd "$(dirname "$(readlink -f "$0")")"              # src/m3d
mkdir -p logs/check
LOG=logs/check/step08.txt
# logged: append stdin to the check record (and show it), after one header per run of this script
RUN="===== $(date '+%F %T')  ./$(basename "$0") $* ====="
logged() { grep -qxF "$RUN" "$LOG" 2>/dev/null || echo "$RUN" >> "$LOG"; tee -a "$LOG"; }
IMG=air-robotics:create3
WS=$(cd ../.. && pwd)                               # the colcon workspace (it holds src/), mounted at /ws
source ./robot.env
# ROS and the package built in /ws/install
ROS='source /opt/ros/jazzy/setup.bash && { [ -f /ws/install/setup.bash ] && source /ws/install/setup.bash; };'
cleanup() {
  docker stop -t 3 m3d_robot >/dev/null 2>&1
  # what the containers wrote belongs to root: give it back to you
  docker run --rm -v "$WS:/ws" "$IMG" bash -c "chown -R $(id -u):$(id -g) /ws/src/m3d/logs \
    /ws/build /ws/install /ws/log 2>/dev/null" >/dev/null 2>&1
}
trap cleanup EXIT
need_domain() { [ -n "$DOMAIN" ] || { echo "set DOMAIN (the robot's domain ID) in robot.env first"; exit 1; }; }
# robot: run a command in a container on the robot's network and domain, in /ws/src/m3d
robot() { docker run --rm -it --net=host -e ROS_DOMAIN_ID="$DOMAIN" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  -v "$WS:/ws" -w /ws/src/m3d "$IMG" bash -c "$ROS $1"; }

case "${1:-build}" in
  build)
    docker run --rm -i -v "$WS:/ws" -w /ws/src/m3d "$IMG" bash -c 'source /opt/ros/jazzy/setup.bash && exec bash -s' \
      <<'EOF' 2>&1 | logged
cd ../.. && colcon build --packages-select m3d && source install/setup.bash && cd \
src/m3d
# m3d mission ("Package not found": package.xml did not parse)
ros2 pkg executables m3d
ros2 run m3d mission --help | head -2
EOF
    ;;
  shell)
    need_domain
    cat <<'EOF'
In the shell (each line one command; Ctrl+C stops a running one, "exit" leaves the shell):
  ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"
  ros2 param get /motion_control reflexes_enabled          # true: keep the reflexes, as in simulation
  ros2 param get /motion_control safety_override           # none: keep the backup limit
  ros2 run teleop_twist_keyboard teleop_twist_keyboard     # add --ros-args -p stamped:=true for TwistStamped firmware
  ros2 topic echo /hazard_detection                        # while you press the bumper by hand
  ros2 action send_goal /drive_distance irobot_create_msgs/action/DriveDistance "{distance: 1.0, max_translation_speed: 0.1}"
  ros2 action send_goal /rotate_angle irobot_create_msgs/action/RotateAngle "{angle: 6.283, max_rotation_speed: 0.5}"
  ros2 action send_goal /dock irobot_create_msgs/action/Dock "{}"
  ros2 service call /e_stop irobot_create_msgs/srv/EStop "{e_stop_on: true}"   # false to release
EOF
    robot "exec bash"
    ;;
  odom)
    need_domain
    # on the robot, three of each, the tape value typed after each run
    for i in 1 2 3; do robot "python3 tools/odom_check.py drive --distance 1.0"; done
    for i in 1 2 3; do robot "python3 tools/odom_check.py turn"; done
    column -s, -t < logs/odom_check.csv | logged
    # one row per run: odom_err and mouse_err in m, imu_err_deg in degrees (they go into Step 11)
    ;;
  node)
    need_domain
    # put the robot on the marked start of room 206, facing west
    : | logged                                       # the header, before the side window appends to the record
    docker run -d --rm --init --name m3d_robot --net=host -e ROS_DOMAIN_ID="$DOMAIN" \
      -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -v "$WS:/ws" -w /ws/src/m3d "$IMG" sleep infinity >/dev/null
    gnome-terminal --title=m3d_status -- docker exec -it m3d_robot bash -c "$ROS ros2 topic echo /m3d/status std_msgs/msg/String"
    # while your node drives: the PUBLISHER m3d_mission and the SUBSCRIPTION motion_control with the same type
    gnome-terminal --title=cmd_vel_type -- bash -c "sleep 8; docker exec -e PYTHONUNBUFFERED=1 m3d_robot bash -c \
      \"$ROS ros2 topic info /cmd_vel --verbose | grep -E 'Node name|Topic type:|Endpoint type'\" 2>&1 \
      | tee -a '$LOG'; docker wait m3d_robot >/dev/null"
    docker exec -it m3d_robot bash -c \
      "$ROS ros2 run m3d mission --ros-args -p use_sim_time:=false -p stamped:=$STAMPED"
    ;;
  *) sed -n '2,9p' "$0"; exit 1 ;;
esac
