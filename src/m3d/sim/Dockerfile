# Milestone 3D simulator: the official iRobot Create 3 Gazebo simulation on top of the course image.
FROM air-robotics:jazzy
RUN apt-get update && apt-get install -y ros-jazzy-irobot-create-gz-sim ros-jazzy-irobot-create-msgs xvfb \
    && rm -rf /var/lib/apt/lists/*
# The IR and cliff sensors are ray sensors rendered in software (no GPU in Docker). At their 62 Hz the simulation
# runs at about 0.45x real time; IR at 20 Hz and cliff at 2 Hz (the floor has no drop) bring it to about 0.8x.
RUN d=/opt/ros/jazzy/share/irobot_create_description/urdf/sensors \
    && sed -i 's/update_rate:=62.0 fov/update_rate:=20 fov/' $d/ir_intensity.urdf.xacro \
    && sed -i 's/name="update_rate"         value="62"/name="update_rate"         value="2"/' $d/cliff_sensor.urdf.xacro \
    && grep -q 'update_rate:=20 fov' $d/ir_intensity.urdf.xacro && grep -q 'name="update_rate" *value="2"' $d/cliff_sensor.urdf.xacro
