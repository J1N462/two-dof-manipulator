"""Gazebo Harmonic 시뮬: 로봇(본체 임시 모델 + 터렛) + 카메라 + 불 판 + ros2_control + 브리지

  ros2 launch turret_bringup sim.launch.py                       # Gazebo 창 + RViz
  ros2 launch turret_bringup sim.launch.py cam_model:=wideangle  # 어안(equidistant) 카메라
  ros2 launch turret_bringup sim.launch.py use_meshes:=false     # CAD 메시가 없을 때 (단순 모양)
  ros2 launch turret_bringup sim.launch.py headless:=true rviz:=false   # 화면 없이 (자동 점검용)

나오는 것
  /turret/image_raw, /turret/camera_info   터렛 카메라 (frame: turret_camera_optical_frame)
  /joint_states                            터렛 관절(joint_state_broadcaster) + 바퀴(gz)
  /turret_position_controller/commands     터렛 위치 명령 [pan, tilt] rad (Float64MultiArray) — 활성
  /turret_trajectory_controller            궤적 컨트롤러 — 비활성으로 올려 둠 (위치 컨트롤러와 관절을 같이 못 씀)
  /cmd_vel → 바퀴 구동, /odom, /tf (odom → base_footprint)
  turret_driver (backend sim, driver:=true일 때): /turret/cmd_angles → 위 위치 컨트롤러, /turret/joint_states, /turret/status
    ★ 터렛은 /turret/cmd_angles 로 움직일 것. 위치 컨트롤러에 직접 보내면 드라이버와 명령이 섞임
※ 시뮬 전용. 실물 미검증.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc = get_package_share_directory("turret_description")
    here = get_package_share_directory("turret_bringup")
    gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")

    cam_model = LaunchConfiguration("cam_model")
    use_meshes = LaunchConfiguration("use_meshes")
    world = LaunchConfiguration("world")
    headless = LaunchConfiguration("headless")
    rviz = LaunchConfiguration("rviz")
    driver = LaunchConfiguration("driver")
    robot_name = "safety_robot"

    robot_description = ParameterValue(Command([
        "xacro ", os.path.join(desc, "urdf", "robot.urdf.xacro"),
        " sim_mode:=gazebo",
        " controllers_file:=", os.path.join(desc, "config", "controllers.yaml"),
        " cam_model:=", cam_model,
        " use_meshes:=", use_meshes]), value_type=str)

    # gz가 package://turret_description/... (메시)와 model://fire_board 를 찾을 수 있게
    res_paths = [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(desc)),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(desc, "models")),
    ]

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={
            "gz_args": [PythonExpression(["'-s -r --headless-rendering ' if '", headless, "' == 'true' else '-r '"]),
                        world],
            "on_exit_shutdown": "true",
        }.items())

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": robot_description, "use_sim_time": True}])

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", robot_name, "-z", "0.01"])

    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": os.path.join(here, "config", "gz_bridge.yaml"), "use_sim_time": True}])

    def spawner(name, *extra):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "60", *extra])

    controllers = RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
        spawner("joint_state_broadcaster"),
        spawner("turret_position_controller"),
        spawner("turret_trajectory_controller", "--inactive"),
    ]))

    driver_node = Node(package="turret_driver", executable="turret_driver", name="turret_driver", output="screen",
                       condition=IfCondition(driver),
                       parameters=[os.path.join(get_package_share_directory("turret_driver"), "config", "driver.yaml"),
                                   {"backend": "sim", "use_sim_time": True}])

    rviz_node = Node(package="rviz2", executable="rviz2", output="log", condition=IfCondition(rviz),
                     arguments=["-d", os.path.join(here, "rviz", "sim.rviz")],
                     parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        DeclareLaunchArgument("cam_model", default_value="pinhole", description="pinhole | wideangle"),
        DeclareLaunchArgument("use_meshes", default_value="true",
                              description="true = CAD 메시 | false = 단순 상자·원기둥 (메시는 저장소에 없음)"),
        DeclareLaunchArgument("world", default_value=os.path.join(here, "worlds", "turret_check.sdf"),
                              description="월드 SDF 경로"),
        DeclareLaunchArgument("headless", default_value="false", description="true면 Gazebo 창 없이 서버만"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("driver", default_value="true", description="turret_driver(backend sim)도 띄움"),
        *res_paths, gz, rsp, spawn, bridge, controllers, driver_node, rviz_node,
    ])
