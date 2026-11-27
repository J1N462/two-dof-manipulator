"""Gazebo Harmonic 시뮬: 로봇(본체 임시 모델 + 터렛) + 카메라 + 불 판 + ros2_control + 브리지 + 터렛 노드

  ros2 launch turret_bringup sim.launch.py                       # 확인용 월드(turret_check), Gazebo 창 + RViz
  ros2 launch turret_bringup sim.launch.py world:=aim_range      # 정지 조준 시험장 (불 판 3, 헷갈리는 그림 2, 빨간 원기둥, 사람)
  ros2 launch turret_bringup sim.launch.py cam_model:=wideangle  # 어안(equidistant) 카메라
  ros2 launch turret_bringup sim.launch.py use_meshes:=false     # CAD 메시가 없을 때 (단순 모양)
  ros2 launch turret_bringup sim.launch.py headless:=true rviz:=false   # 화면 없이 (자동 점검용)

인자: world(worlds/<이름>.sdf), cam_model, use_meshes, headless, rviz, driver(turret_driver), stack(검출·조준·참값)
나오는 것
  /turret/image_raw, /turret/camera_info   터렛 카메라. ★ wideangle의 gz camera_info는 틀려서 aim_solver는
                                           config/sim_wideangle_camera_info.yaml 을 씀
  /joint_states                            터렛 관절(joint_state_broadcaster) + 바퀴(gz)
  /turret_position_controller/commands     위치 컨트롤러 (turret_driver가 보냄)
  /cmd_vel → 바퀴 구동, /odom, /tf (odom → base_footprint)
  driver:=true  turret_driver(backend sim): /turret/cmd_angles → 위치 컨트롤러, /turret/joint_states, /turret/status
                ★ 터렛은 /turret/cmd_angles 로 움직일 것
  mission:=fake turret_mission(상태머신) + fake_mission(5 m 왕복). world:=corridor 와 같이
  stack:=true   fire_detector → /turret/fire/*, /turret/persons, aim_solver → /turret/aim, turret_safety(인터록),
                laser_truth → /turret/sim/laser_truth, /turret/sim/laser_marker (config/<world>_targets.yaml 이 있을 때)
※ 시뮬 전용. 실물 미검증.
"""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROBOT = "safety_robot"


def launch_setup(context):
    A = lambda k: context.launch_configurations[k]  # noqa: E731
    on = lambda k: A(k).lower() in ("true", "1")     # noqa: E731
    desc = get_package_share_directory("turret_description")
    here = get_package_share_directory("turret_bringup")
    world = A("world")
    world_file = world if world.endswith(".sdf") else os.path.join(here, "worlds", world + ".sdf")
    world_name = os.path.splitext(os.path.basename(world_file))[0]
    wide = A("cam_model") == "wideangle"
    sim_time = {"use_sim_time": True}

    xml = subprocess.run(["xacro", os.path.join(desc, "urdf", "robot.urdf.xacro"), "sim_mode:=gazebo",
                          f"controllers_file:={os.path.join(desc, 'config', 'controllers.yaml')}",
                          f"cam_model:={A('cam_model')}", f"use_meshes:={A('use_meshes')}"],
                         check=True, capture_output=True, text=True).stdout
    robot_description = ParameterValue(xml, value_type=str)

    acts = [
        # gz가 package://turret_description/... (메시)와 model://fire_board 등을 찾을 수 있게
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(desc)),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(desc, "models")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch",
                                                       "gz_sim.launch.py")),
            launch_arguments={"gz_args": ("-s -r --headless-rendering " if on("headless") else "-r ") + world_file,
                              "on_exit_shutdown": "true"}.items()),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": robot_description, **sim_time}]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(here, "config", "gz_bridge.yaml"), **sim_time}]),
    ]
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", ROBOT, "-x", A("spawn_x"), "-y", A("spawn_y"),
                            "-z", "0.01", "-Y", A("spawn_yaw")])

    def spawner(name, *extra):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager",
                               "--controller-manager-timeout", "60", *extra])

    acts += [spawn, RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
        spawner("joint_state_broadcaster"), spawner("turret_position_controller"),
        spawner("turret_trajectory_controller", "--inactive")]))]

    if on("driver"):
        acts.append(Node(package="turret_driver", executable="turret_driver", name="turret_driver", output="screen",
                         parameters=[os.path.join(get_package_share_directory("turret_driver"), "config", "driver.yaml"),
                                     {"backend": "sim", **sim_time}]))
    if on("stack"):
        acts.append(Node(package="turret_perception", executable="fire_detector", name="fire_detector", output="screen",
                         parameters=[os.path.join(get_package_share_directory("turret_perception"), "config", "perception.yaml"),
                                     {"frame_id_override": "turret_camera_optical_frame" if wide else "", **sim_time}]))
        acts.append(Node(package="turret_aiming", executable="aim_solver", name="aim_solver", output="screen",
                         parameters=[os.path.join(get_package_share_directory("turret_aiming"), "config", "aiming.yaml"),
                                     {"camera_info_source": os.path.join(here, "config", "sim_wideangle_camera_info.yaml")
                                      if wide else "topic", "distance_method": A("distance_method"),
                                      "laser_ref_source": A("laser_ref"), **sim_time}]))
        targets = os.path.join(here, "config", f"{world_name}_targets.yaml")
        if os.path.exists(targets):
            acts.append(Node(package="turret_aiming", executable="laser_truth", name="laser_truth", output="screen",
                             parameters=[{"targets_file": targets, "ground_truth_topic": "/ground_truth/odom", **sim_time}]))
    if on("stack"):
        acts.append(Node(package="turret_safety", executable="turret_safety", name="turret_safety", output="screen",
                         parameters=[os.path.join(get_package_share_directory("turret_safety"), "config", "safety.yaml"),
                                     {"armed": on("fire_enabled"), **sim_time}]))
        if on("fire_enabled"):   # 실물 아밍 스위치 대신 (시뮬 전용). 실물은 하드웨어 스위치 입력이 이 토픽으로 와야 함
            acts.append(ExecuteProcess(cmd=["ros2", "topic", "pub", "-r", "5", "/turret/arm_switch", "std_msgs/msg/Bool",
                                            "{data: true}"], output="log"))
    if A("mission") == "fake":
        acts.append(Node(package="turret_mission", executable="turret_mission", name="turret_mission", output="screen",
                         parameters=[os.path.join(get_package_share_directory("turret_mission"), "config", "mission.yaml"),
                                     {"nav_interface.mode": A("nav_mode"), "aim.method": A("aim_method"),
                                      "odom_topic": "/ground_truth/odom",   # Nav2 위치 추정 대신 (바퀴 odom은 시뮬에서 크게 틀어짐)
                                      "fire_enabled": on("fire_enabled"), "results_tag": A("results_tag"), **sim_time}]))
        acts.append(Node(package="turret_mission", executable="fake_mission", name="fake_mission", output="screen",
                         parameters=[{"mode": "topic" if A("nav_mode") == "topic" else "action", **sim_time}]))
    # 월드 → odom = 소환 자세 → RViz에서 참값 마커(world)와 odom을 같이 보기 위한 고정 변환. 시뮬 전용
    acts.append(Node(package="tf2_ros", executable="static_transform_publisher", output="log",
                     arguments=["--x", A("spawn_x"), "--y", A("spawn_y"), "--yaw", A("spawn_yaw"),
                                "--frame-id", "world", "--child-frame-id", "odom"], parameters=[sim_time]))
    if on("rviz"):
        acts.append(Node(package="rviz2", executable="rviz2", output="log",
                         arguments=["-d", os.path.join(here, "rviz", "sim.rviz")], parameters=[sim_time]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="turret_check", description="worlds/<이름>.sdf 또는 .sdf 경로"),
        DeclareLaunchArgument("cam_model", default_value="pinhole", description="pinhole | wideangle"),
        DeclareLaunchArgument("use_meshes", default_value="true",
                              description="true = CAD 메시 | false = 단순 상자·원기둥 (메시는 저장소에 없음)"),
        DeclareLaunchArgument("headless", default_value="false", description="true면 Gazebo 창 없이 서버만"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("driver", default_value="true", description="turret_driver(backend sim)"),
        DeclareLaunchArgument("stack", default_value="true", description="fire_detector + aim_solver + laser_truth"),
        DeclareLaunchArgument("distance_method", default_value="plane", description="aim_solver 거리 추정: plane | box"),
        DeclareLaunchArgument("spawn_x", default_value="0.0", description="로봇 소환 위치 (월드) — odom 원점이 됨"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument("laser_ref", default_value="urdf",
                              description="aim_solver 레이저 기준점: urdf | turret_tools | laser_calib.yaml 경로"),
        DeclareLaunchArgument("mission", default_value="none", description="none | fake (turret_mission + 가짜 미션)"),
        DeclareLaunchArgument("nav_mode", default_value="both", description="turret_mission nav_interface.mode: action | topic | both"),
        DeclareLaunchArgument("aim_method", default_value="oneshot", description="oneshot | servo"),
        DeclareLaunchArgument("fire_enabled", default_value="false", description="미션이 조사를 요청할지 (레이저는 안전 노드가 켬)"),
        DeclareLaunchArgument("results_tag", default_value="", description="주면 results/mission_<tag>.csv"),
        OpaqueFunction(function=launch_setup),
    ])
