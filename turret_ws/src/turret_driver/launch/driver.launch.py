"""turret_driver 단독 실행
  ros2 launch turret_driver driver.launch.py                 # mock (하드웨어 없이)
  ros2 launch turret_driver driver.launch.py backend:=sim use_sim_time:=true   # Gazebo (turret_bringup sim.launch.py와 함께)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("turret_driver"), "config", "driver.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("backend", default_value="mock", description="mock | sim | team"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="turret_driver", executable="turret_driver", name="turret_driver", output="screen",
             parameters=[cfg, {"backend": LaunchConfiguration("backend"),
                               "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
