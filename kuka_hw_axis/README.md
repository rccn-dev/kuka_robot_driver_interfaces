kuka_hw_axis provides a ROS 2 `ros2_control` hardware plugin for joint-space control of KUKA robots via KUKAVARPROXY.

## ROS 2 usage (Jazzy)
- Use the plugin class `kuka_hw_axis/KukaHardwareInterface` in your `ros2_control` URDF.
- Provide hardware parameters:
	- `robot_ip` (string)
	- `robot_port` (int, default: 7000)

If the KUKAVARPROXY server is not available, the driver stays online and logs a warning while operating in offline mode.

## Standalone bringup (no MoveIt)
Use the included ROS 2 launch file to bring up the hardware interface, controller manager, and a minimal robot description for connectivity testing. Provide the robot IP and port as launch arguments.
