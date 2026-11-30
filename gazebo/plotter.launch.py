"""Запускает мир А4, загружает URDF и проверяет движение трёх суставов в Gazebo."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
MODEL = "/model/so101_a4"


def configure(context):
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    output = LaunchConfiguration("output").perform(context)
    snapshots = LaunchConfiguration("snapshots").perform(context)
    if headless and snapshots:
        raise ValueError("Снимкам Gazebo нужен графический режим")
    mode = ["-s"] if headless else ["--gui-config", str(HERE / "gui.config")]
    world = ExecuteProcess(cmd=["gz", "sim", "-r", *mode, str(HERE / "a4.sdf")],
                           output="screen")
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-world", "a4", "-name", "so101_a4", "-file", str(HERE / "robot.urdf")])
    commands = [f"{MODEL}/joint/{joint}/cmd_pos@std_msgs/msg/Float64]gz.msgs.Double"
                for joint in ("shoulder", "elbow", "lift")]
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen", arguments=[
        "/world/a4/model/so101_a4/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model",
        f"{MODEL}/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V", *commands,
    ])
    demo = ExecuteProcess(cmd=[sys.executable, "-u", str(HERE / "demo.py"), "--output", output,
                               *(["--snapshots", snapshots] if snapshots else [])], output="screen")

    def spawned(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f"Не удалось загрузить URDF в Gazebo (код {event.returncode})")
        return [bridge, demo]

    def demonstrated(event, context):
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f"Проверка Gazebo завершилась с кодом {event.returncode}")
        if headless or snapshots:
            return [EmitEvent(event=Shutdown(reason="Все контрольные позы пройдены"))]
        return []

    def world_stopped(event, context):
        if context.is_shutdown:
            return []
        if headless or snapshots or event.returncode:
            raise RuntimeError(f"Gazebo остановился до окончания проверки (код {event.returncode})")
        return [EmitEvent(event=Shutdown(reason="Окно Gazebo закрыто"))]

    return [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawned)),
            RegisterEventHandler(OnProcessExit(target_action=demo, on_exit=demonstrated)),
            RegisterEventHandler(OnProcessExit(target_action=world, on_exit=world_stopped)), world, spawn]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        DeclareLaunchArgument("output", default_value="/tmp/so101-gazebo.json"),
        DeclareLaunchArgument("snapshots", default_value=""),
        OpaqueFunction(function=configure),
    ])
