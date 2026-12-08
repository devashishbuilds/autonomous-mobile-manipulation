#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def success_then(actions, label):
    if not isinstance(actions, list):
        actions = [actions]

    def handler(event, context):
        if event.returncode == 0:
            return [
                LogInfo(msg="SUCCESS: {}".format(label)),
                *actions,
            ]

        return [
            LogInfo(
                msg="FAILED: {} (exit code {})".format(
                    label,
                    event.returncode,
                )
            ),
            EmitEvent(
                event=Shutdown(
                    reason="{} failed".format(label)
                )
            ),
        ]

    return handler


def controller_nodes(ws):
    base_cfg = os.path.join(
        ws,
        "install",
        "tiago_controller_configuration",
        "share",
        "tiago_controller_configuration",
        "config",
        "mobile_base_controller.yaml",
    )

    cfg = os.path.join(ws, "controller_configs")

    mobile = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "mobile_base_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-type",
            "diff_drive_controller/DiffDriveController",
            "--param-file",
            base_cfg,
        ],
        output="screen",
    )

    arm = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "arm_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-type",
            "joint_trajectory_controller/JointTrajectoryController",
            "--param-file",
            os.path.join(cfg, "arm_controller.yaml"),
        ],
        output="screen",
    )

    torso = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "torso_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-type",
            "joint_trajectory_controller/JointTrajectoryController",
            "--param-file",
            os.path.join(cfg, "torso_controller.yaml"),
        ],
        output="screen",
    )

    head = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "head_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-type",
            "joint_trajectory_controller/JointTrajectoryController",
            "--param-file",
            os.path.join(cfg, "head_controller.yaml"),
        ],
        output="screen",
    )

    return mobile, arm, torso, head


def generate_launch_description():
    ws = os.path.expanduser("~/tiago_ws")

    exam_share = get_package_share_directory("tiago_exam")
    nav_share = get_package_share_directory("tiago_2dnav")
    explore_share = get_package_share_directory("explore_lite")

    exam_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                exam_share,
                "launch",
                "tiago_exam.launch.py",
            )
        ),
        launch_arguments={
            "world_name": "group18",
            "moveit": "true",
        }.items(),
    )

    mobile, arm, torso, head = controller_nodes(ws)

    odom_relay = Node(
        package="topic_tools",
        executable="relay",
        arguments=[
            "/mobile_base_controller/odom",
            "/odom",
        ],
        output="screen",
    )

    scan_relay = Node(
        package="topic_tools",
        executable="relay",
        arguments=[
            "/scan_raw",
            "/scan",
        ],
        output="screen",
    )

    nav_vel_relay = Node(
        package="topic_tools",
        executable="relay",
        arguments=[
            "/nav_vel",
            "/mobile_base_controller/cmd_vel_unstamped",
        ],
        output="screen",
    )

    tuck_arm = Node(
        package="tiago_exam",
        executable="tuck_arm.py",
        output="screen",
    )

    slam_nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav_share,
                "launch",
                "tiago_nav_bringup.launch.py",
            )
        ),
        launch_arguments={
            "is_public_sim": "false",
            "rviz": "true",
            "slam": "true",
        }.items(),
    )

    explore = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                explore_share,
                "launch",
                "explore.launch.py",
            )
        )
    )

    return LaunchDescription([
        LogInfo(msg="TASK 1 - GROUP 18"),
        exam_sim,

        TimerAction(
            period=60.0,
            actions=[mobile],
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=mobile,
                on_exit=success_then(
                    arm,
                    "mobile_base_controller",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=arm,
                on_exit=success_then(
                    torso,
                    "arm_controller",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=torso,
                on_exit=success_then(
                    head,
                    "torso_controller",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=head,
                on_exit=success_then(
                    [
                        odom_relay,
                        scan_relay,
                        nav_vel_relay,
                        TimerAction(
                            period=5.0,
                            actions=[tuck_arm],
                        ),
                    ],
                    "head_controller",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=tuck_arm,
                on_exit=success_then(
                    [
                        slam_nav,
                        TimerAction(
                            period=15.0,
                            actions=[explore],
                        ),
                    ],
                    "tuck_arm",
                ),
            )
        ),
    ])
