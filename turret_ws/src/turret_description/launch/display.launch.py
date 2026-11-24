"""RViz에서 터렛 관절을 슬라이더로 움직여 보는 실행 파일 (ros2_control 없이, 모양·TF·방향 확인용)
   ros2 launch turret_description display.launch.py
   ros2 launch turret_description display.launch.py cam_model:=wideangle
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("turret_description")
    xacro_file = PathJoinSubstitution([pkg, "urdf", "robot.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " sim_mode:=mock cam_model:=", LaunchConfiguration("cam_model")]), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument("cam_model", default_value="pinhole", description="pinhole | wideangle"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([pkg, "rviz", "turret.rviz"])]),
    ])
