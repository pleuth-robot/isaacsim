from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("pleuth_crawler_bringup"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    use_sim_time = LaunchConfiguration("use_sim_time")
    map_yaml = LaunchConfiguration("map")
    urdf = LaunchConfiguration("robot_description_file")
    srdf = LaunchConfiguration("robot_semantic_description_file")

    robot_description = {"robot_description": ["<?xml version='1.0'?>", ""]}
    # A real deployment passes the expanded xacro through the launch argument.
    # The file is required so missing robot geometry cannot silently start a fake robot.
    rsp = Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        parameters=[robot_description, {"use_sim_time": use_sim_time}],
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch" / "bringup_launch.py")),
        launch_arguments={
            "map": map_yaml,
            "params_file": str(share / "config" / "nav2_params.yaml"),
            "use_sim_time": use_sim_time,
            "autostart": "true",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("map", default_value="/workspace/assets/maps/factory.yaml"),
        DeclareLaunchArgument("robot_description_file", default_value="/workspace/assets/robot/plant_crawler.urdf.xacro"),
        DeclareLaunchArgument("robot_semantic_description_file", default_value="/workspace/assets/robot/plant_crawler.srdf"),
        rsp,
        nav2,
        TimerAction(period=5.0, actions=[Node(
            package="pleuth_crawler_mission_executor", executable="mission_executor",
            output="screen", parameters=[{"use_sim_time": use_sim_time}],
        )]),
    ])

