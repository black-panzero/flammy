"""Gazebo Sim 6 world + Flamy spawn + ros2_control wheel velocity controllers + IMU/camera bridge.
ros2 launch flamy_gazebo gazebo.launch.py [world:=flamy_world.sdf] [headless:=false]
Balancing is not done by Gazebo: run flamy_bridge (or your node) to close the loop on /flamy/imu ->
/wheel_velocity_controller/commands with the firmware law (protocol/PROTOCOL.md). MuJoCo
(studio/perceptx_studio/sim_core.py) is the primary, tuned simulator."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_share = get_package_share_directory("flamy_description")
    gz_share = get_package_share_directory("flamy_gazebo")
    world = LaunchConfiguration("world")
    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(desc_share, "urdf", "flamy.urdf.xacro"), " gazebo:=true",
        " controllers_yaml:=", os.path.join(gz_share, "config", "controllers.yaml")]), value_type=str)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": PythonExpression([
            "'-r ' + ('-s ' if '", LaunchConfiguration("headless"), "' == 'true' else '') + '",
            os.path.join(gz_share, "worlds", ""), "' + '", world, "'"])}.items())
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="flamy_world.sdf"),
        DeclareLaunchArgument("headless", default_value="false"),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", os.path.dirname(desc_share)),
        gz,
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description, "use_sim_time": True}], output="screen"),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", "flamy", "-topic", "robot_description", "-z", "0.002"]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             arguments=["/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock",
                        "/flamy/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU",
                        "/flamy/phone/image@sensor_msgs/msg/Image[ignition.msgs.Image"]),
        TimerAction(period=3.0, actions=[
            Node(package="controller_manager", executable="spawner", arguments=["joint_state_broadcaster"]),
            Node(package="controller_manager", executable="spawner", arguments=["wheel_velocity_controller"]),
        ]),
    ])
