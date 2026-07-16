# ros2_ws2222

基于 ROS 2 Humble 的 Turtlebot3 机器人工作空间，包含自定义导航启动配置和 Qt 可视化控制面板。

## 环境要求

- **OS**: Ubuntu 22.04 LTS
- **ROS 2**: Humble Hawksbill
- **依赖**:
  - Gazebo (仿真)
  - Navigation2 (导航)
  - Cartographer (SLAM 建图)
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

## 构建

```bash
cd ~/ros2_ws2222
colcon build --symlink-install
source install/setup.bash
```

## 使用

### 仿真环境

```bash
ros2 launch robot_bringup simulation.launch.py
```

### SLAM 建图

```bash
ros2 launch robot_bringup slam.launch.py
```

### 启动 Qt 控制面板

```bash
ros2 run ros2_qt_gui ros2_qt_gui
```

## 致谢

- [ROBOTIS-GIT/turtlebot3](https://github.com/ROBOTIS-GIT/turtlebot3)
- [ROBOTIS-GIT/turtlebot3_msgs](https://github.com/ROBOTIS-GIT/turtlebot3_msgs)
- [ROBOTIS-GIT/turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations)
