kuka_hw_cart provides a ROS 2 `ros2_control` hardware plugin for Cartesian control of KUKA robots via KUKAVARPROXY.

## ROS 2 usage (Jazzy)
- Use the plugin class `kuka_hw_cart/KukaHardwareInterface` in your `ros2_control` URDF.
- Provide hardware parameters:
	- `robot_ip` (string)
	- `robot_port` (int, default: 7000)

If the KUKAVARPROXY server is not available, the driver stays online and logs a warning while operating in offline mode.
