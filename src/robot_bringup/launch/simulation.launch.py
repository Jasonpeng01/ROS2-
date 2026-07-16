#!/usr/bin/env python3
"""完整仿真+导航系统 (Classic Gazebo + Nav2 + RViz)
用法:
  ros2 launch robot_bringup simulation.launch.py                          # 默认
  ros2 launch robot_bringup simulation.launch.py world:=turtlebot3_house.world
  ros2 launch robot_bringup simulation.launch.py map:=/path/to/map.yaml
  ros2 launch robot_bringup simulation.launch.py gui:=true                  # 开启Gazebo GUI (需3D加速)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                             TimerAction, SetEnvironmentVariable, LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_bringup = get_package_share_directory("robot_bringup")
    pkg_tb3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")
    pkg_nav2_bringup = get_package_share_directory("nav2_bringup")

    world_name = LaunchConfiguration("world", default="turtlebot3_world.world")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    use_gui = LaunchConfiguration("gui", default="false")
    x_pose = LaunchConfiguration("x_pose", default="-2.0")
    y_pose = LaunchConfiguration("y_pose", default="-0.5")

    # 默认地图路径 → robot_bringup/maps/turtlebot3_world.yaml
    default_map = os.path.join(pkg_bringup, "maps", "turtlebot3_world.yaml")
    map_path = LaunchConfiguration("map", default=default_map)

    tb3_model = SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger")

    world_path = PathJoinSubstitution([pkg_tb3_gazebo, "worlds", world_name])

    # Gazebo 服务器
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py")),
        launch_arguments={"world": world_path}.items())

    # Gazebo GUI (可选, 需 VirtualBox 开启 3D 加速)
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")),
        condition=IfCondition(use_gui))

    launch_file_dir = os.path.join(pkg_tb3_gazebo, "launch")

    robot_state_pub = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items())

    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, "spawn_turtlebot3.launch.py")),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items())

    # Nav2 — 使用传入的 map 参数
    nav2_params = os.path.join(pkg_bringup, "config", "tb3_nav2_params.yaml")

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, "launch", "bringup_launch.py")),
        launch_arguments={
            "map": map_path,
            "params_file": nav2_params,
            "use_sim_time": use_sim_time,
            "autostart": "true", "use_composition": "False"}.items())

    # RViz
    rviz_config = os.path.join(pkg_bringup, "rviz", "tb3_nav.rviz")
    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="turtlebot3_world.world"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="Enable Gazebo GUI (needs 3D acceleration)"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),
        DeclareLaunchArgument("map", default_value=default_map,
                              description="Path to map YAML file for navigation"),

        tb3_model,
        LogInfo(msg=["World: ", world_name, " | Map: ", map_path, " | GUI: ", use_gui]),
        gzserver,
        gzclient,
        robot_state_pub,
        spawn_robot,
        TimerAction(period=8.0, actions=[nav2]),
        TimerAction(period=10.0, actions=[rviz]),
    ])
