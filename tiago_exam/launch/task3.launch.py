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

    tuck_arm = Node(
        package="tiago_exam",
        executable="tuck_arm.py",
        output="screen",
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                nav_share,
                "launch",
                "tiago_nav_bringup.launch.py",
            )
        ),
        launch_arguments={
            "is_public_sim": "false",
            "rviz": "True",
            "map_path": os.path.join(ws, "amr_exam"),
        }.items(),
    )

    auto_localize = Node(
        package="tiago_exam",
        executable="auto_localize.py",
        output="screen",
    )

    aruco_pick_table = Node(
        package="aruco_ros",
        executable="single",
        name="aruco_pick_table",
        parameters=[{
            "marker_id": 26,
            "marker_size": 0.25,
            "reference_frame": "base_footprint",
            "camera_frame":
                "head_front_camera_rgb_optical_frame",
            "marker_frame": "pick_table_marker_frame",
        }],
        remappings=[
            (
                "/camera_info",
                "/head_front_camera/rgb/camera_info",
            ),
            (
                "/image",
                "/head_front_camera/rgb/image_raw",
            ),
            (
                "/aruco_single/pose",
                "/aruco_pick_table/pose",
            ),
        ],
        output="screen",
    )

    aruco_place_table = Node(
        package="aruco_ros",
        executable="single",
        name="aruco_place_table",
        parameters=[{
            "marker_id": 238,
            "marker_size": 0.25,
            "reference_frame": "base_footprint",
            "camera_frame":
                "head_front_camera_rgb_optical_frame",
            "marker_frame": "place_table_marker_frame",
        }],
        remappings=[
            (
                "/camera_info",
                "/head_front_camera/rgb/camera_info",
            ),
            (
                "/image",
                "/head_front_camera/rgb/image_raw",
            ),
            (
                "/aruco_single/pose",
                "/aruco_place_table/pose",
            ),
        ],
        output="screen",
    )

    aruco63 = Node(
        package="aruco_ros",
        executable="single",
        name="aruco63",
        parameters=[{
            "marker_id": 63,
            "marker_size": 0.07,
            "reference_frame":
                "head_front_camera_rgb_optical_frame",
            "camera_frame":
                "head_front_camera_rgb_optical_frame",
            "marker_frame": "cube63_frame",
        }],
        remappings=[
            (
                "/camera_info",
                "/head_front_camera/rgb/camera_info",
            ),
            (
                "/image",
                "/head_front_camera/rgb/image_raw",
            ),
            (
                "/aruco_single/pose",
                "/aruco63/pose",
            ),
        ],
        output="screen",
    )

    aruco582 = Node(
        package="aruco_ros",
        executable="single",
        name="aruco582",
        parameters=[{
            "marker_id": 582,
            "marker_size": 0.07,
            "reference_frame":
                "head_front_camera_rgb_optical_frame",
            "camera_frame":
                "head_front_camera_rgb_optical_frame",
            "marker_frame": "cube582_frame",
        }],
        remappings=[
            (
                "/camera_info",
                "/head_front_camera/rgb/camera_info",
            ),
            (
                "/image",
                "/head_front_camera/rgb/image_raw",
            ),
            (
                "/aruco_single/pose",
                "/aruco582/pose",
            ),
        ],
        output="screen",
    )

    rqt = Node(
        package="rqt_image_view",
        executable="rqt_image_view",
        output="screen",
    )

    head_down = Node(
        package="tiago_exam",
        executable="head_down.py",
        output="screen",
    )

    reach63 = Node(
        package="tiago_exam",
        executable="task3_reach.py",
        arguments=["pick", "63"],
        output="screen",
    )

    pick63 = Node(
        package="tiago_exam",
        executable="task3_pick.py",
        arguments=["63"],
        output="screen",
    )

    reach_place63 = Node(
        package="tiago_exam",
        executable="task3_reach.py",
        arguments=["place"],
        output="screen",
    )

    place63 = Node(
        package="tiago_exam",
        executable="task3_place.py",
        arguments=["63"],
        output="screen",
    )

    reach582 = Node(
        package="tiago_exam",
        executable="task3_reach.py",
        arguments=["pick", "582"],
        output="screen",
    )

    pick582 = Node(
        package="tiago_exam",
        executable="task3_pick.py",
        arguments=["582"],
        output="screen",
    )

    reach_place582 = Node(
        package="tiago_exam",
        executable="task3_reach.py",
        arguments=["place"],
        output="screen",
    )

    place582 = Node(
        package="tiago_exam",
        executable="task3_place.py",
        arguments=["582"],
        output="screen",
    )

    detectors = [
        aruco_pick_table,
        aruco_place_table,
        aruco63,
        aruco582,
        rqt,
        TimerAction(
            period=8.0,
            actions=[head_down],
        ),
    ]

    return LaunchDescription([
        LogInfo(msg="TASK 3 - GROUP 18"),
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
                        navigation,
                        TimerAction(
                            period=25.0,
                            actions=[auto_localize],
                        ),
                    ],
                    "tuck_arm",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=auto_localize,
                on_exit=success_then(
                    detectors,
                    "auto_localize",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=head_down,
                on_exit=success_then(
                    reach63,
                    "head_down",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=reach63,
                on_exit=success_then(
                    pick63,
                    "cube 63 reach pick",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=pick63,
                on_exit=success_then(
                    reach_place63,
                    "cube 63 pick",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=reach_place63,
                on_exit=success_then(
                    place63,
                    "cube 63 reach place",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=place63,
                on_exit=success_then(
                    reach582,
                    "cube 63 place",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=reach582,
                on_exit=success_then(
                    pick582,
                    "cube 582 reach pick",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=pick582,
                on_exit=success_then(
                    reach_place582,
                    "cube 582 pick",
                ),
            )
        ),

        RegisterEventHandler(
            OnProcessExit(
                target_action=reach_place582,
                on_exit=success_then(
                    place582,
                    "cube 582 reach place",
                ),
            )
        ),
    ])
