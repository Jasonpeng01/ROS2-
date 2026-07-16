#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <QMainWindow>
#include <memory>
#include <QLCDNumber>
#include <QLabel>
#include <QComboBox>
#include <QPushButton>
#include <QGraphicsView>
#include <QGraphicsScene>
#include <QEvent>
#include <QWheelEvent>
#include <QMouseEvent>

class RosManager;
class MapRenderer;
class NavController;
class LaunchManager;

/**
 * 主窗口
 * 布局: 标题栏 -> 工具栏 -> 地图 -> 状态栏(速度/位置)
 */
class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow();

protected:
    bool eventFilter(QObject* obj, QEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void closeEvent(QCloseEvent* event) override;

private slots:
    void onSwitchMap();
    void onApplyPlanner();
    void onStopRobot();
    void onToggleNavGoal();
    void onStartSlam();
    void onSaveMap();
    void onPlannerComboChanged(int index);

    // ROS 数据更新
    void onSpeedUpdated(double linear, double angular);
    void onPositionUpdated(double x, double y, double theta);
    void onMapReceived(const QImage& map, double ox, double oy, double res,
                       double w, double h);
    void onPlanReceived(const QVector<QPointF>& points);
    void onNavResult(int code);
    void onSimulationStarted();
    void onSimulationStopped();
    void onSimulationError(const QString& msg);

private:
    void buildUI();
    void connectSignals();
    void setButtonsEnabled(bool enabled);
    void showMessage(const QString& title, const QString& msg);

    // 核心模块
    QGraphicsScene* map_scene_;
    MapRenderer* map_renderer_;
    std::shared_ptr<RosManager> ros_manager_;
    NavController* nav_controller_;
    LaunchManager* launch_manager_;

    // UI 控件
    QLabel* title_label_;
    QComboBox* map_combo_;
    QPushButton* switch_map_btn_;
    QComboBox* planner_combo_;
    QLabel* planner_desc_label_;
    QPushButton* apply_planner_btn_;
    QPushButton* slam_btn_;
    QPushButton* save_map_btn_;
    QPushButton* nav_goal_btn_;
    QPushButton* stop_btn_;
    QGraphicsView* map_view_;

    // 速度显示
    QLCDNumber* linear_speed_lcd_;
    QLCDNumber* angular_speed_lcd_;

    // 位置显示
    QLabel* pos_x_label_;
    QLabel* pos_y_label_;
    QLabel* pos_theta_label_;

    // 状态显示
    QLabel* status_label_;

    // 地图交互状态
    double current_zoom_ = 1.0;
    bool is_panning_ = false;
    QPoint last_pan_point_;
    bool nav_goal_active_ = false;
    bool slam_active_ = false;
    bool first_map_received_ = true;   // 用于在首次收到地图时发送初始位姿
};

#endif // MAINWINDOW_H
