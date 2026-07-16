#ifndef NAV_CONTROLLER_H
#define NAV_CONTROLLER_H

#include <QObject>
#include <QString>
#include <memory>
#include <QProcess>
#include <map>

class RosManager;

/**
 * 导航控制器
 * 管理导航目标发送、规划器切换、紧急停止、地图保存
 */
class NavController : public QObject
{
    Q_OBJECT

public:
    explicit NavController(std::shared_ptr<RosManager> rosMgr, QObject* parent = nullptr);

    // 从地图点击发送导航目标
    void sendGoalFromMapClick(double worldX, double worldY);
    void emergencyStop();
    void toggleNavGoalMode(bool enabled);

    // 规划器切换
    void switchPlanner(const QString& comboName);
    QString currentPlanner() const { return current_planner_; }
    QStringList availablePlanners() const;

    // 地图保存
    void saveMap(const QString& filepath);
    void cancelSlamSave();

    bool isNavGoalMode() const { return nav_goal_mode_; }

signals:
    void navResult(int code, const QString& message);
    void plannerChanged(const QString& combo);
    void mapSaved(const QString& path, bool success);

private:
    std::shared_ptr<RosManager> ros_mgr_;
    bool nav_goal_mode_ = false;
    QString current_planner_;

    // 规划器名称映射 (中文 -> ROS 插件名)
    struct PlannerEntry {
        QString globalPlugin;
        QString localPlugin;
    };
    std::map<QString, PlannerEntry> planner_map_;

    void initPlannerMap();
    QProcess* map_saver_process_ = nullptr;
};

#endif // NAV_CONTROLLER_H
