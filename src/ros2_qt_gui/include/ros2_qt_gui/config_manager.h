#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include <string>
#include <vector>
#include <map>
#include <QString>
#include <QStringList>

/**
 * 单例配置管理器
 * 管理世界文件、地图文件、规划器配置的发现和路径解析
 */
class ConfigManager
{
public:
    static ConfigManager& instance();

    // 包路径
    std::string getBringupSharePath() const;
    std::string getGazeboSharePath() const;
    std::string getNav2SharePath() const;

    // 世界文件
    QStringList availableWorlds() const;
    QString getWorldPath(const QString& worldName) const;
    bool hasProperMap(const QString& worldName) const;

    // 地图文件
    QStringList availableMaps() const;
    QString getMapPath(const QString& worldName) const;
    QString getSaveMapDir() const;

    // 规划器
    QStringList availableGlobalPlanners() const;
    QStringList availableLocalPlanners() const;
    QString currentPlannerCombo() const;
    void setCurrentPlannerCombo(const QString& combo);

    // 世界-地图映射
    QString worldToMap(const QString& worldName) const;

private:
    ConfigManager();
    ConfigManager(const ConfigManager&) = delete;
    ConfigManager& operator=(const ConfigManager&) = delete;

    void scanWorlds();
    void scanMaps();

    std::string bringup_share_;
    std::string gazebo_share_;
    std::string nav2_share_;
    std::string maps_dir_;
    std::string save_dir_;

    QStringList worlds_;
    QStringList maps_;
    std::map<std::string, std::string> world_map_mapping_;
    QString current_planner_combo_;
};

#endif // CONFIG_MANAGER_H
