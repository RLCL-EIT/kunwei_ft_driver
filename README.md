# Kunwei FT driver

ROS 2 driver and C++ acquisition library for the Kunwei Ethernet force/torque sensor.
Publishes `geometry_msgs/msg/WrenchStamped` on `/ft_sensor/wrench`, with an optional 30 Hz display stream on `/ft_sensor/wrench_visualization`.

## Install

Place this package in `~/local_ws/src/`, then build from the workspace root:

```bash
source /opt/ros/humble/setup.bash
cd ~/local_ws
rosdep install --from-paths src/kunwei_ft_driver --ignore-src -r -y
colcon build --packages-select kunwei_ft_driver --symlink-install
source install/setup.bash
```

## Run

Replace the example IP with your sensor address. Choose one launch command.

```bash
# Publisher only
ros2 launch kunwei_ft_driver publish.launch.py host:=192.168.1.88 port:=5152

# Publisher and RViz
ros2 launch kunwei_ft_driver visualize.launch.py host:=192.168.1.88

# Offline preview of the KWR75B and 6 mm adapter
ros2 launch kunwei_ft_driver visualize.launch.py start_driver:=false
```

In another sourced terminal, check the wrench and zero the sensor after samples arrive.

```bash
ros2 topic echo --once /ft_sensor/wrench
ros2 service call /ft_sensor/zero std_srvs/srv/Trigger '{}'
```

## Publisher options

- `unit_scale` defaults to `9.80665` to convert kgf and kgf·m to N and N·m. Use `1.0` for SI input.
- `sensor_prefix:=wrist_ft` changes the topic and service prefix and the measurement frame. Nested prefixes such as `robot1/ft_sensor` work too.
- `sensor_frame` overrides the measurement frame (`frame_id` on the executable).
- `publish_visualization:=true` enables the display stream. The RViz launch enables it automatically.
- `target_frame:=fr3_hand_tcp` publishes the zeroed wrench about that frame on `/ft_sensor/wrench_tcp` with the original timestamp. Missing TF skips only this output.
- Override output topics with `wrench_topic`, `visualization_topic` and `wrench_tcp_topic`.

## Embed in a robot description

```xml
<xacro:include filename="$(find kunwei_ft_driver)/urdf/kunwei_sensor.urdf.xacro"/>
<xacro:kunwei_sensor parent="tool_flange" sensor_frame="ft_sensor"/>
```

The macro adds the adapter, sensor body and native measurement frame.
It accepts `xyz`, `roll`, `pitch`, `yaw`, `adapter_yaw`, `native_frame_yaw`, `adapter_height` and `sensor_height` (metres and radians).
The default native yaw is 120° and adapter yaw is 0°.
Use the measurement frame as the publisher's `frame_id`.
