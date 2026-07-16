#!/usr/bin/env python3
"""SLAM 建图模式 - Classic Gazebo 11 + TurtleBot3 + slam_toolbox + RViz
用法:
  ros2 launch robot_bringup slam.launch.py                           # 默认
  ros2 launch robot_bringup slam.launch.py world:=turtlebot3_house.world
  ros2 launch robot_bringup slam.launch.py gui:=true                   # 开启Gazebo GUI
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

    world_name = LaunchConfiguration("world", default="turtlebot3_world.world")
    use_sim_time = LaunchConfiguration("use_sim_time", default="true")
    use_gui = LaunchConfiguration("gui", default="false")
    x_pose = LaunchConfiguration("x_pose", default="-2.0")
    y_pose = LaunchConfiguration("y_pose", default="-0.5")

    tb3_model = SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger")

    world_path = PathJoinSubstitution([pkg_tb3_gazebo, "worlds", world_name])

    # Gazebo 服务器 (Classic Gazebo 11)
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py")),
        launch_arguments={"world": world_path}.items())

    # Gazebo GUI (可选, 建图时需要看到机器人位置来手动遥控)
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")),
        condition=IfCondition(use_gui))

    # Robot state publisher
    launch_file_dir = os.path.join(pkg_tb3_gazebo, "launch")
    robot_state_pub = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": use_sim_time}.items())

    # Spawn robot
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_file_dir, "spawn_turtlebot3.launch.py")),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items())

    # slam_toolbox - 在线异步建图
    slam_params_file = os.path.join(pkg_bringup, "config", "tb3_slam_params.yaml")
    slam_toolbox_node = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[slam_params_file, {"use_sim_time": use_sim_time}],
        output="screen"
    )

    # RViz (复用 Nav2 配置文件，包含 Map/TF/LaserScan/RobotModel 显示)
    rviz_config = os.path.join(pkg_bringup, "rviz", "tb3_slam.rviz")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen"
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="turtlebot3_world.world"),
        DeclareLaunchArgument("gui", default_value="false",
                              description="Enable Gazebo GUI for teleop mapping"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("x_pose", default_value="-2.0"),
        DeclareLaunchArgument("y_pose", default_value="-0.5"),

        tb3_model,
        LogInfo(msg=["SLAM World: ", world_name, " | GUI: ", use_gui]),
        gzserver,
        gzclient,
        robot_state_pub,
        TimerAction(period=6.0, actions=[spawn_robot]),
        TimerAction(period=8.0, actions=[slam_toolbox_node]),
        TimerAction(period=10.0, actions=[rviz]),
    ])
