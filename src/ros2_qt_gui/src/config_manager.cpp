#include "ros2_qt_gui/config_manager.h"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <QDir>
#include <QDirIterator>
#include <QFileInfo>
#include <QFile>
#include <QDebug>

ConfigManager& ConfigManager::instance()
{
    static ConfigManager inst;
    return inst;
}

ConfigManager::ConfigManager()
{
    // 使用 ament_index 获取包共享目录
    try {
        bringup_share_ = ament_index_cpp::get_package_share_directory("robot_bringup");
    } catch (const std::exception& e) {
        qWarning() << "Failed to find robot_bringup package:" << e.what();
        bringup_share_ = "";
    }
    try {
        gazebo_share_ = ament_index_cpp::get_package_share_directory("turtlebot3_gazebo");
    } catch (const std::exception& e) {
        qWarning() << "Failed to find turtlebot3_gazebo package:" << e.what();
        gazebo_share_ = "";
    }
    try {
        nav2_share_ = ament_index_cpp::get_package_share_directory("turtlebot3_navigation2");
    } catch (const std::exception& e) {
        qWarning() << "Failed to find turtlebot3_navigation2 package:" << e.what();
        nav2_share_ = "";
    }

    // 统一使用 ~/ros2_ws2222 路径，与 onSaveMap 和 launch_manager 保持一致
    maps_dir_ = QDir::homePath().toStdString() + "/ros2_ws2222/src/robot_bringup/maps";
    save_dir_ = std::string(getenv("HOME")) + "/racecar_maps";

    // 确保保存目录存在
    QDir().mkpath(QString::fromStdString(save_dir_));

    // 世界->地图映射（每个世界对应自己的地图文件）
    world_map_mapping_ = {
        {"turtlebot3_world.world",        "turtlebot3_world.yaml"},
        {"turtlebot3_house.world",        "turtlebot3_house.yaml"},
        {"turtlebot3_dqn_stage1.world",   "turtlebot3_dqn_stage1.yaml"},
        {"turtlebot3_dqn_stage3.world",   "turtlebot3_dqn_stage3.yaml"},
    };

    current_planner_combo_ = "DWB + NavFn (默认)";
    scanWorlds();
    scanMaps();
}

void ConfigManager::scanWorlds()
{
    worlds_.clear();
    // 从 turtlebot3_gazebo 包扫描
    QString gazeboWorldsDir = QString::fromStdString(gazebo_share_) + "/worlds";
    QDirIterator it(gazeboWorldsDir, {"*.world"}, QDir::Files);
    while (it.hasNext()) {
        it.next();
        worlds_.append(it.fileName());
    }
    qDebug() << "Found" << worlds_.size() << "worlds in" << gazeboWorldsDir;
}

void ConfigManager::scanMaps()
{
    maps_.clear();
    QDirIterator it(QString::fromStdString(maps_dir_), {"*.yaml"}, QDir::Files);
    while (it.hasNext()) {
        it.next();
        maps_.append(it.fileName());
    }
    // 也扫描 turtlebot3_navigation2 的地图
    QString nav2MapDir = QString::fromStdString(nav2_share_) + "/map";
    QDirIterator it2(nav2MapDir, {"*.yaml"}, QDir::Files);
    while (it2.hasNext()) {
        it2.next();
        if (!maps_.contains(it2.fileName())) {
            maps_.append(it2.fileName());
        }
    }
    qDebug() << "Found" << maps_.size() << "maps";
}

std::string ConfigManager::getBringupSharePath() const { return bringup_share_; }
std::string ConfigManager::getGazeboSharePath() const { return gazebo_share_; }
std::string ConfigManager::getNav2SharePath() const { return nav2_share_; }

QStringList ConfigManager::availableWorlds() const
{
    // 只返回有对应地图的世界（过滤掉占位地图）
    QStringList result;
    for (const auto& w : worlds_) {
        if (hasProperMap(w)) {
            result.append(w);
        }
    }
    return result;
}

QString ConfigManager::getWorldPath(const QString& worldName) const
{
    return QString::fromStdString(gazebo_share_) + "/worlds/" + worldName;
}

QStringList ConfigManager::availableMaps() const { return maps_; }

QString ConfigManager::getMapPath(const QString& worldName) const
{
    auto it = world_map_mapping_.find(worldName.toStdString());
    QString mapName;
    if (it != world_map_mapping_.end()) {
        mapName = QString::fromStdString(it->second);
    } else {
        mapName = "turtlebot3_world.yaml";
    }

    QString fullPath = QString::fromStdString(maps_dir_) + "/" + mapName;

    // 如果地图文件不存在，回退到默认地图
    if (!QFile::exists(fullPath)) {
        qWarning() << "Map file not found:" << fullPath << ", falling back to turtlebot3_world";
        fullPath = QString::fromStdString(maps_dir_) + "/turtlebot3_world.yaml";
    }

    return fullPath;
}

bool ConfigManager::hasProperMap(const QString& worldName) const
{
    // turtlebot3_world 有原始地图，turtlebot3_house 有 SLAM 生成的地图
    // 其他世界目前使用占位地图（需要 SLAM 建图）
    if (worldName == "turtlebot3_world.world") return true;
    if (worldName == "turtlebot3_house.world") return true;

    // 检查地图 PGM 是否与 turtlebot3_world 大小不同（说明是独立的 SLAM 地图）
    auto it = world_map_mapping_.find(worldName.toStdString());
    if (it != world_map_mapping_.end()) {
        QString mapBase = QString::fromStdString(it->second);
        mapBase.replace(".yaml", "");
        if (mapBase != "turtlebot3_world") {
            QString pgmPath = QString::fromStdString(maps_dir_) + "/" + mapBase + ".pgm";
            QFileInfo info(pgmPath);
            QFileInfo defaultInfo(QString::fromStdString(maps_dir_) + "/turtlebot3_world.pgm");
            // 如果 PGM 大小与默认地图不同，说明是独立生成的地图
            if (info.exists() && info.size() != defaultInfo.size()) {
                return true;
            }
        }
    }
    return false;
}

QString ConfigManager::getSaveMapDir() const
{
    return QString::fromStdString(save_dir_);
}

QString ConfigManager::worldToMap(const QString& worldName) const
{
    auto it = world_map_mapping_.find(worldName.toStdString());
    if (it != world_map_mapping_.end()) {
        return QString::fromStdString(it->second);
    }
    return "turtlebot3_world.yaml";
}

QStringList ConfigManager::availableGlobalPlanners() const
{
    return {"NavFn (默认)", "SMAC 2D", "Theta*"};
}

QStringList ConfigManager::availableLocalPlanners() const
{
    return {"DWB (默认)", "MPPI", "Regulated Pure Pursuit"};
}

QString ConfigManager::currentPlannerCombo() const
{
    return current_planner_combo_;
}

void ConfigManager::setCurrentPlannerCombo(const QString& combo)
{
    current_planner_combo_ = combo;
}
