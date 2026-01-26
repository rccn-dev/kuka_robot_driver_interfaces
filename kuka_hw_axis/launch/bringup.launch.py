from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch.substitutions import FindExecutable
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    robot_ip = LaunchConfiguration("robot_ip")
    robot_port = LaunchConfiguration("robot_port")
    use_sim_time = LaunchConfiguration("use_sim_time")

    description_file = PathJoinSubstitution(
        [FindPackageShare("kuka_hw_axis"), "urdf", "kuka_hw_axis.urdf.xacro"]
    )
    robot_description = Command(
        [
            FindExecutable(name="xacro"),
            " ",
            description_file,
            " ",
            "robot_ip:=",
            robot_ip,
            " ",
            "robot_port:=",
            robot_port,
        ]
    )

    controllers_file = PathJoinSubstitution(
        [FindPackageShare("kuka_hw_axis"), "config", "hardware_controllers.yaml"]
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": use_sim_time},
            controllers_file,
        ],
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}],
    )

    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["robot_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_ip", default_value="127.0.0.1"),
            DeclareLaunchArgument("robot_port", default_value="7000"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            ros2_control_node,
            robot_state_publisher,
            joint_state_spawner,
            robot_controller_spawner,
        ]
    )
