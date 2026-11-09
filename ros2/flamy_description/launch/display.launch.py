"""robot_state_publisher (+ joint_state_publisher, optional RViz) for Flamy.
ros2 launch flamy_description display.launch.py [rviz:=true] [screen_forward:=true]"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("flamy_description")
    xacro_file = os.path.join(share, "urdf", "flamy.urdf.xacro")
    desc = ParameterValue(Command(["xacro ", xacro_file, " screen_forward:=", LaunchConfiguration("screen_forward")]),
                          value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("screen_forward", default_value="true"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": desc}], output="screen"),
        Node(package="joint_state_publisher", executable="joint_state_publisher"),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
