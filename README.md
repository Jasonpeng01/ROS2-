# TurtleBot3 导航仿真与 Qt 控制台

基于 ROS 2 Humble 的 Turtlebot3 机器人工作空间，包含自定义导航启动配置和 Qt 可视化控制面板。

## 环境要求

- **OS**: Ubuntu 22.04 LTS
- **ROS 2**: Humble Hawksbill
- **依赖**:
  - Gazebo (仿真)
  - Navigation2 (导航)
  - slam_toolbox（在线异步建图）
  - rmw_cyclonedds_cpp（Qt 启动器指定的中间件）
  - Qt5 (GUI 面板)
  - Turtlebot3 相关包

## 包结构

| 包名 | 类型 | 说明 |
|------|------|------|
| `robot_bringup` | 自定义 | Turtlebot3 启动配置、SLAM/导航 launch 文件、地图和参数 |
| `ros2_qt_gui` | 自定义 | Qt5 可视化控制面板，支持导航控制和地图渲染 |
| `turtlebot3` | 第三方 | ROBOTIS-GIT/turtlebot3 — 机器人描述和基础功能 |
| `turtlebot3_msgs` | 第三方 | ROBOTIS-GIT/turtlebot3_msgs — 通信消息定义 |
| `turtlebot3_simulations` | 第三方 | ROBOTIS-GIT/turtlebot3_simulations — Gazebo 仿真 |

## 构建与运行

Qt 控制台会从 `~/ros2_ws2222` 读取地图和工作空间环境。以下示例按这个路径安装。已有同名工作空间时，请先检查其中的代码。

```bash
source /opt/ros/humble/setup.bash
git clone https://github.com/Jasonpeng01/ROS2-.git ~/ros2_ws2222
cd ~/ros2_ws2222
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export TURTLEBOT3_MODEL=burger
ros2 run ros2_qt_gui ros2_qt_gui
```

在面板里选择世界和导航或建图模式。面板会启动相应的 launch 文件。建议在独立的仿真环境中使用，避免与其他仿真进程或真实底盘共用 ROS 域。

### 单独调试启动文件

关闭面板后，从已加载上述环境的终端选择下列一条命令。

```bash
# 默认世界与预制地图，显示 Gazebo GUI
ros2 launch robot_bringup simulation.launch.py gui:=true

# 启动 slam_toolbox 和 RViz
ros2 launch robot_bringup slam.launch.py gui:=true
```

[导航启动文件](src/robot_bringup/launch/simulation.launch.py) 默认加载 `turtlebot3_world.world` 与 `turtlebot3_world.yaml`。更换 `world` 时用 `map:=` 指定与之对应的地图 YAML 绝对路径。[建图启动文件](src/robot_bringup/launch/slam.launch.py) 从扫描数据建立地图。两种模式都分阶段启动 Gazebo、机器人和 RViz。

## 从界面追到 ROS 接口

| 要查的问题 | 入口 | 检查项 |
| --- | --- | --- |
| 环境能否启动 | [launch_manager.cpp](src/ros2_qt_gui/src/launch_manager.cpp) | 工作空间路径、地图路径、Cyclone DDS |
| 地图与轨迹是否更新 | [ros_manager.cpp](src/ros2_qt_gui/src/ros_manager.cpp) | `/map`、`/odom`、`/plan` 和 `/local_plan` |
| 初始位姿和目标点 | [nav_controller.cpp](src/ros2_qt_gui/src/nav_controller.cpp) | `/initialpose` 和 `navigate_to_pose` action |
| 导航与建图参数 | [config](src/robot_bringup/config) | `tb3_nav2_params.yaml` 与 `tb3_slam_params.yaml` |

仓库中的 TurtleBot3 相关包来自下列上游项目。各包保留原作者和许可信息。

## 致谢

- [ROBOTIS-GIT/turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- [ROBOTIS-GIT/turtlebot3_msgs](https://github.com/ROBOTIS-GIT/turtlebot3_msgs)
- [ROBOTIS-GIT/turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations)
