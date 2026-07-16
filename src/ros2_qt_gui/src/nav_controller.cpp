#include "ros2_qt_gui/nav_controller.h"
#include "ros2_qt_gui/ros_manager.h"
#include <QDebug>
#include <QMessageBox>
#include <QDateTime>
#include <QDir>

NavController::NavController(std::shared_ptr<RosManager> rosMgr, QObject* parent)
    : QObject(parent), ros_mgr_(rosMgr)
{
    initPlannerMap();
    current_planner_ = "DWB + NavFn (默认)";
}

void NavController::initPlannerMap()
{
    // 2 套规划器组合 (中文名 -> ROS 插件)
    // 共用 DWB 局部规划器，只切换全局规划器
    planner_map_ = {
        {"DWB + NavFn (默认)",
         {"nav2_navfn_planner::NavfnPlanner", "dwb_core::DWBLocalPlanner"}},
        {"DWB + SMAC 2D",
         {"nav2_smac_planner::SmacPlanner2D", "dwb_core::DWBLocalPlanner"}},
    };
}

QStringList NavController::availablePlanners() const
{
    QStringList list;
    for (const auto& pair : planner_map_) {
        list.append(pair.first);
    }
    return list;
}

void NavController::sendGoalFromMapClick(double worldX, double worldY)
{
    if (!nav_goal_mode_) return;

    // 取消之前的导航目标，避免旧结果覆盖状态栏
    ros_mgr_->cancelNavGoal();
    ros_mgr_->sendNavGoal(worldX, worldY, 0.0);
    qDebug() << "Nav goal from map click:" << worldX << worldY;
}

void NavController::emergencyStop()
{
    ros_mgr_->cancelNavGoal();
    ros_mgr_->publishStop();
    qDebug() << "Emergency stop";
}

void NavController::toggleNavGoalMode(bool enabled)
{
    nav_goal_mode_ = enabled;
    qDebug() << "Nav goal mode:" << enabled;
}

void NavController::switchPlanner(const QString& comboName)
{
    auto it = planner_map_.find(comboName);
    if (it == planner_map_.end()) {
        qWarning() << "Unknown planner combo:" << comboName;
        emit plannerChanged(current_planner_);
        return;
    }

    qDebug() << "Switching planner to:" << comboName;
    qDebug() << "  Global:" << it->second.globalPlugin;
    qDebug() << "  Local:" << it->second.localPlugin;

    // 先切换局部规划器，再切换全局规划器
    ros_mgr_->switchPlanner(it->second.localPlugin.toStdString(), true);  // is_local=true
    ros_mgr_->switchPlanner(it->second.globalPlugin.toStdString(), false); // is_local=false

    current_planner_ = comboName;
    emit plannerChanged(comboName);
}

void NavController::saveMap(const QString& filepath)
{
    if (map_saver_process_) {
        map_saver_process_->kill();
        map_saver_process_->deleteLater();
    }

    map_saver_process_ = new QProcess(this);

    // 需要 source ROS2 环境，并使用 Cyclone DDS
    QString homeDir = QDir::homePath();
    QString fullCmd = QString(
        "source /opt/ros/humble/setup.bash && "
        "source %1/ros2_ws2222/install/setup.bash && "
        "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
        "ros2 run nav2_map_server map_saver_cli -f %2 "
        "--ros-args -p map_subscribe_transient_local:=true")
        .arg(homeDir)
        .arg(filepath);

    connect(map_saver_process_,
            QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            this, [this, filepath](int code, QProcess::ExitStatus) {
        bool success = (code == 0);
        qDebug() << "Map save" << (success ? "success" : "failed") << "at" << filepath;
        emit mapSaved(filepath, success);
        map_saver_process_->deleteLater();
        map_saver_process_ = nullptr;
    });

    map_saver_process_->start("bash", QStringList() << "-c" << fullCmd);
    qDebug() << "Saving map to:" << filepath;
}

void NavController::cancelSlamSave()
{
    if (map_saver_process_) {
        map_saver_process_->kill();
        map_saver_process_->deleteLater();
        map_saver_process_ = nullptr;
    }
}
