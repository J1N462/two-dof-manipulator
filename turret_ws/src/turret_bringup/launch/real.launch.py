"""실물: 로봇 PC에서 터렛 서브시스템 전부 (팀 터렛 인터페이스 + 카메라가 이미 떠 있어야 함)

  ros2 launch turret_bringup real.launch.py image_topic:=/turret_camera/image_raw [armed:=false] [nav_mode:=both]
★ 실물 미검증. 레이저를 켜기 전에 docs/SAFETY.md "하드웨어 쪽 요구" 확인. armed 기본 false (실물 아밍 스위치도 필요)
- turret_driver backend team: turret_tools/config/turret.yaml ros2: (가정값 — 팀 명세가 오면 고칠 것), turret_calib.yaml
- aim_solver: turret_tools camera_info.yaml(02), laser_calib.yaml(10)
- robot_description: sim_mode real (ros2_control 하드웨어 플러그인은 아직 TODO라 robot_state_publisher용으로만)
- 터렛 관절 TF는 /turret/joint_states → robot_state_publisher (팀 URDF가 오면 그쪽 robot_state_publisher와 맞출 것)
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    A = lambda k: context.launch_configurations[k]  # noqa: E731
    share = get_package_share_directory
    desc = share("turret_description")
    xml = subprocess.run(["xacro", os.path.join(desc, "urdf", "robot.urdf.xacro"), "sim_mode:=real",
                          f"use_meshes:={A('use_meshes')}"], check=True, capture_output=True, text=True).stdout
    cfg = lambda pkg, f: os.path.join(share(pkg), "config", f)  # noqa: E731
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": ParameterValue(xml, value_type=str)}],
             remappings=[("/joint_states", "/turret/joint_states")]),
        Node(package="turret_driver", executable="turret_driver", name="turret_driver", output="screen",
             parameters=[cfg("turret_driver", "driver.yaml"), {"backend": "team"}]),
        Node(package="turret_perception", executable="fire_detector", name="fire_detector", output="screen",
             parameters=[cfg("turret_perception", "perception.yaml"), {"image_topic": A("image_topic")}]),
        Node(package="turret_aiming", executable="aim_solver", name="aim_solver", output="screen",
             parameters=[cfg("turret_aiming", "aiming.yaml"), {"camera_info_source": "turret_tools",
                                                               "laser_ref_source": "turret_tools"}]),
        Node(package="turret_safety", executable="turret_safety", name="turret_safety", output="screen",
             parameters=[cfg("turret_safety", "safety.yaml"), {"armed": A("armed").lower() == "true"}]),
        Node(package="turret_mission", executable="turret_mission", name="turret_mission", output="screen",
             parameters=[cfg("turret_mission", "mission.yaml"), {"nav_interface.mode": A("nav_mode"),
                                                                 "odom_topic": A("odom_topic"),
                                                                 "fire_enabled": A("armed").lower() == "true"}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/turret_camera/image_raw", description="카메라 영상 토픽 (조립 후 정함)"),
        DeclareLaunchArgument("armed", default_value="false", description="레이저 아밍 파라미터 (실물 스위치도 필요)"),
        DeclareLaunchArgument("nav_mode", default_value="both", description="action | topic | both"),
        DeclareLaunchArgument("odom_topic", default_value="/odom", description="로봇 자세 (Nav2 위치 추정이 있으면 그 토픽)"),
        DeclareLaunchArgument("use_meshes", default_value="false"),
        OpaqueFunction(function=setup),
    ])
