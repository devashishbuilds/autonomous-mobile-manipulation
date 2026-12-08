#!/usr/bin/env python3

import os
from os import environ, pathsep

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_pal.include_utils import include_launch_py_description


def get_model_paths(package_names):
    model_paths = ""

    for package_name in package_names:
        if model_paths:
            model_paths += pathsep

        package_path = get_package_prefix(package_name)
        model_paths += os.path.join(package_path, "share")

    return model_paths


def generate_launch_description():
    world_name_arg = DeclareLaunchArgument(
        "world_name",
        default_value="group18",
        description="Exam Gazebo world name",
    )

    moveit_arg = DeclareLaunchArgument(
        "moveit",
        default_value="true",
        description="Specify if launching MoveIt 2",
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("tiago_exam_worlds"),
                "launch",
                "pal_gazebo_exam.launch.py",
            )
        ),
        launch_arguments={
            "world_name": LaunchConfiguration("world_name"),
        }.items(),
    )

    tiago_spawn = include_launch_py_description(
        "tiago_gazebo",
        ["launch", "tiago_spawn.launch.py"],
        launch_arguments={"use_sim_time": "True"}.items(),
    )

    tiago_bringup = include_launch_py_description(
        "tiago_bringup",
        ["launch", "tiago_bringup.launch.py"],
        launch_arguments={"use_sim_time": "True"}.items(),
    )

    move_group = include_launch_py_description(
        "tiago_moveit_config",
        ["launch", "move_group.launch.py"],
        launch_arguments={"use_sim_time": "True"}.items(),
        condition=IfCondition(LaunchConfiguration("moveit")),
    )

    packages = [
        "tiago_description",
        "pmb2_description",
        "pal_hey5_description",
        "pal_gripper_description",
        "pal_robotiq_description",
    ]

    model_path = get_model_paths(packages)

    if "GAZEBO_MODEL_PATH" in environ:
        model_path += pathsep + environ["GAZEBO_MODEL_PATH"]

    ld = LaunchDescription()

    ld.add_action(SetEnvironmentVariable("GAZEBO_MODEL_PATH", model_path))
    ld.add_action(world_name_arg)
    ld.add_action(moveit_arg)

    ld.add_action(gazebo)
    ld.add_action(tiago_spawn)
    ld.add_action(tiago_bringup)
    ld.add_action(move_group)

    return ld
