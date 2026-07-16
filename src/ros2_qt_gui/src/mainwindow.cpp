#include "ros2_qt_gui/mainwindow.h"
#include "ros2_qt_gui/ros_manager.h"
#include "ros2_qt_gui/map_renderer.h"
#include "ros2_qt_gui/nav_controller.h"
#include "ros2_qt_gui/launch_manager.h"
#include "ros2_qt_gui/config_manager.h"

#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QStatusBar>
#include <QMessageBox>
#include <QApplication>
#include <QScrollBar>
#include <QDebug>
#include <QCloseEvent>
#include <QDateTime>
#include <QDir>
#include <QGraphicsTextItem>
#include <QPainter>
#include <QTimer>
#include <QFile>
#include <map>

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent)
{
    setWindowTitle("ROS2 机器人仿真导航控制台");
    setMinimumSize(1200, 800);

    // 初始化核心模块
    auto& cfg = ConfigManager::instance();
    map_scene_ = new QGraphicsScene(this);
    map_renderer_ = new MapRenderer(map_scene_, this);
    ros_manager_ = std::make_shared<RosManager>();
    nav_controller_ = new NavController(ros_manager_, this);
    launch_manager_ = new LaunchManager(this);

    buildUI();
    connectSignals();

    // 启动 ROS2 节点
    ros_manager_->start();

    // 初始状态: 只有启动按钮和紧急停止可用
    setButtonsEnabled(false);
    switch_map_btn_->setEnabled(true);
    status_label_->setText(QString::fromUtf8("就绪 - 请选择地图并点击「切换地图」启动仿真"));
}

MainWindow::~MainWindow()
{
    launch_manager_->stopAll();
    ros_manager_->stop();
}

void MainWindow::buildUI()
{
    auto* centralWidget = new QWidget(this);
    setCentralWidget(centralWidget);

    auto* mainLayout = new QVBoxLayout(centralWidget);
    mainLayout->setContentsMargins(12, 12, 12, 12);
    mainLayout->setSpacing(8);

    // ---- 第1行: 标题 ----
    title_label_ = new QLabel("ROS2 机器人仿真导航控制台");
    title_label_->setObjectName("titleLabel");
    title_label_->setFixedHeight(50);
    mainLayout->addWidget(title_label_);

    // ---- 第2行: 工具栏 ----
    auto* toolbarLayout = new QHBoxLayout();
    toolbarLayout->setSpacing(8);

    // 地图切换
    auto* mapLabel = new QLabel("地图:");
    mapLabel->setStyleSheet("color: #aaaacc; font-size: 13px;");
    toolbarLayout->addWidget(mapLabel);

    map_combo_ = new QComboBox();
    map_combo_->addItems(ConfigManager::instance().availableWorlds());
    map_combo_->setMinimumWidth(180);
    map_combo_->setCurrentText("turtlebot3_world.world");
    toolbarLayout->addWidget(map_combo_);

    switch_map_btn_ = new QPushButton("切换地图");
    switch_map_btn_->setObjectName("switchMapBtn");
    toolbarLayout->addWidget(switch_map_btn_);

    toolbarLayout->addSpacing(20);

    // 规划器切换
    auto* plannerLabel = new QLabel("避障算法:");
    plannerLabel->setStyleSheet("color: #aaaacc; font-size: 13px;");
    toolbarLayout->addWidget(plannerLabel);

    planner_combo_ = new QComboBox();
    planner_combo_->addItems(nav_controller_->availablePlanners());
    planner_combo_->setMinimumWidth(200);
    planner_combo_->setCurrentText("DWB + NavFn (默认)");
    toolbarLayout->addWidget(planner_combo_);

    planner_desc_label_ = new QLabel("经典稳定，速度最快");
    planner_desc_label_->setStyleSheet("color: #00ffcc; font-size: 11px; padding-left: 4px;");
    toolbarLayout->addWidget(planner_desc_label_);

    apply_planner_btn_ = new QPushButton("应用算法");
    apply_planner_btn_->setObjectName("applyPlannerBtn");
    toolbarLayout->addWidget(apply_planner_btn_);

    toolbarLayout->addSpacing(20);

    // SLAM / 保存地图
    slam_btn_ = new QPushButton("开始建图");
    slam_btn_->setObjectName("slamBtn");
    toolbarLayout->addWidget(slam_btn_);

    save_map_btn_ = new QPushButton("保存地图");
    save_map_btn_->setObjectName("saveMapBtn");
    toolbarLayout->addWidget(save_map_btn_);

    toolbarLayout->addSpacing(20);

    // 导航目标 / 紧急停止
    nav_goal_btn_ = new QPushButton("导航目标");
    nav_goal_btn_->setObjectName("navGoalButton");
    nav_goal_btn_->setCheckable(true);
    toolbarLayout->addWidget(nav_goal_btn_);

    stop_btn_ = new QPushButton("紧急停止");
    stop_btn_->setObjectName("stopButton");
    toolbarLayout->addWidget(stop_btn_);

    toolbarLayout->addStretch();
    mainLayout->addLayout(toolbarLayout);

    // ---- 第3行: 地图显示 ----
    map_view_ = new QGraphicsView(map_scene_);
    map_view_->setRenderHint(QPainter::Antialiasing);
    map_view_->setDragMode(QGraphicsView::NoDrag);
    map_view_->setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
    map_view_->setViewportUpdateMode(QGraphicsView::FullViewportUpdate);
    map_view_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    map_view_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    map_view_->setMinimumHeight(400);
    map_view_->viewport()->installEventFilter(this);
    map_view_->viewport()->setMouseTracking(true);
    mainLayout->addWidget(map_view_, 1);

    // ---- 第4行: 速度 | 位置 | 状态 ----
    auto* infoLayout = new QHBoxLayout();

    // 速度组
    auto* speedGroup = new QGroupBox("运动速度");
    speedGroup->setStyleSheet("QGroupBox { color: #00d4ff; font-weight: bold; font-size: 12px; "
                              "border: 1px solid #00aaff; border-radius: 4px; "
                              "margin-top: 4px; padding-top: 12px; }");
    auto* speedLayout = new QVBoxLayout(speedGroup);
    speedLayout->setContentsMargins(4, 2, 4, 4);
    speedLayout->setSpacing(1);

    auto* linearLayout = new QHBoxLayout();
    linearLayout->setSpacing(4);
    auto* linearLabel = new QLabel("线速度 (m/s):");
    linearLabel->setStyleSheet("color: #aaaacc; font-size: 12px;");
    linear_speed_lcd_ = new QLCDNumber(5);
    linear_speed_lcd_->setMaximumHeight(32);
    linear_speed_lcd_->display(0.00);
    linearLayout->addWidget(linearLabel);
    linearLayout->addWidget(linear_speed_lcd_);
    speedLayout->addLayout(linearLayout);

    auto* angularLayout = new QHBoxLayout();
    angularLayout->setSpacing(4);
    auto* angularLabel = new QLabel("角速度 (rad/s):");
    angularLabel->setStyleSheet("color: #aaaacc; font-size: 12px;");
    angular_speed_lcd_ = new QLCDNumber(5);
    angular_speed_lcd_->setMaximumHeight(32);
    angular_speed_lcd_->display(0.00);
    angular_speed_lcd_->setSmallDecimalPoint(true);
    angularLayout->addWidget(angularLabel);
    angularLayout->addWidget(angular_speed_lcd_);
    speedLayout->addLayout(angularLayout);

    infoLayout->addWidget(speedGroup, 1);

    // 位置组
    auto* posGroup = new QGroupBox("当前位置");
    posGroup->setStyleSheet("QGroupBox { color: #00d4ff; font-weight: bold; font-size: 12px; "
                            "border: 1px solid #00aaff; border-radius: 4px; "
                            "margin-top: 4px; padding-top: 12px; }");
    auto* posGrid = new QGridLayout(posGroup);
    posGrid->setContentsMargins(4, 2, 4, 2);
    posGrid->setSpacing(1);

    auto* pxLabel = new QLabel("X (m):");
    pxLabel->setStyleSheet("color: #aaaacc; font-size: 12px;");
    pos_x_label_ = new QLabel("0.000");
    pos_x_label_->setStyleSheet("color: #00ffcc; font-size: 14px; font-weight: bold;");
    posGrid->addWidget(pxLabel, 0, 0);
    posGrid->addWidget(pos_x_label_, 0, 1);

    auto* pyLabel = new QLabel("Y (m):");
    pyLabel->setStyleSheet("color: #aaaacc; font-size: 12px;");
    pos_y_label_ = new QLabel("0.000");
    pos_y_label_->setStyleSheet("color: #00ffcc; font-size: 14px; font-weight: bold;");
    posGrid->addWidget(pyLabel, 1, 0);
    posGrid->addWidget(pos_y_label_, 1, 1);

    auto* ptLabel = new QLabel("θ (rad):");
    ptLabel->setStyleSheet("color: #aaaacc; font-size: 12px;");
    pos_theta_label_ = new QLabel("0.000");
    pos_theta_label_->setStyleSheet("color: #00ffcc; font-size: 14px; font-weight: bold;");
    posGrid->addWidget(ptLabel, 2, 0);
    posGrid->addWidget(pos_theta_label_, 2, 1);

    infoLayout->addWidget(posGroup, 2);

    // 状态组
    auto* statusGroup = new QGroupBox("状态");
    statusGroup->setStyleSheet("QGroupBox { color: #00d4ff; font-weight: bold; font-size: 12px; "
                               "border: 1px solid #00aaff; border-radius: 4px; "
                               "margin-top: 4px; padding-top: 12px; }");
    auto* statusGroupLayout = new QVBoxLayout(statusGroup);
    statusGroupLayout->setContentsMargins(6, 4, 6, 4);
    status_label_ = new QLabel("就绪");
    status_label_->setStyleSheet("color: #ffffff; font-size: 28px; "
                                 "qproperty-alignment: AlignLeft;");
    status_label_->setWordWrap(true);
    statusGroupLayout->addWidget(status_label_);
    infoLayout->addWidget(statusGroup, 4);

    mainLayout->addLayout(infoLayout);

    // 隐藏原生状态栏
    statusBar()->hide();
}

void MainWindow::connectSignals()
{
    // RosManager -> UI 更新
    connect(ros_manager_.get(), &RosManager::speedUpdated,
            this, &MainWindow::onSpeedUpdated);
    connect(ros_manager_.get(), &RosManager::positionUpdated,
            this, &MainWindow::onPositionUpdated);
    connect(ros_manager_.get(), &RosManager::mapReceived,
            this, &MainWindow::onMapReceived);
    connect(ros_manager_.get(), &RosManager::planReceived,
            this, &MainWindow::onPlanReceived);
    connect(ros_manager_.get(), &RosManager::navResultReceived,
            this, &MainWindow::onNavResult);
    // 机器人位姿 → 地图渲染器
    connect(ros_manager_.get(), &RosManager::robotPoseUpdated,
            map_renderer_, &MapRenderer::updateRobotPose);

    // LaunchManager -> UI
    connect(launch_manager_, &LaunchManager::simulationStarted,
            this, &MainWindow::onSimulationStarted);
    connect(launch_manager_, &LaunchManager::simulationStopped,
            this, &MainWindow::onSimulationStopped);
    connect(launch_manager_, &LaunchManager::simulationError,
            this, &MainWindow::onSimulationError);

    // NavController -> UI (通过 lambda 适配信号签名)
    connect(nav_controller_, &NavController::navResult, this,
            [this](int code, const QString&) { onNavResult(code); });

    // LaunchManager 状态变化 -> 更新按钮
    connect(launch_manager_, &LaunchManager::stateChanged, this,
            [this](int state) {
        // STARTING/STOPPING 期间禁用切换地图按钮防止重复点击
        if (state == LaunchManager::STARTING || state == LaunchManager::STOPPING) {
            switch_map_btn_->setEnabled(false);
        }
        if (state == LaunchManager::ERROR) {
            switch_map_btn_->setEnabled(true);  // 出错后允许重试
        }
    });

    // 按钮点击
    connect(switch_map_btn_, &QPushButton::clicked, this, &MainWindow::onSwitchMap);
    connect(apply_planner_btn_, &QPushButton::clicked, this, &MainWindow::onApplyPlanner);
    connect(stop_btn_, &QPushButton::clicked, this, &MainWindow::onStopRobot);
    connect(nav_goal_btn_, &QPushButton::clicked, this, &MainWindow::onToggleNavGoal);
    connect(slam_btn_, &QPushButton::clicked, this, &MainWindow::onStartSlam);
    connect(save_map_btn_, &QPushButton::clicked, this, &MainWindow::onSaveMap);
    connect(planner_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
            this, &MainWindow::onPlannerComboChanged);
}

void MainWindow::setButtonsEnabled(bool enabled)
{
    switch_map_btn_->setEnabled(enabled);
    apply_planner_btn_->setEnabled(enabled);
    slam_btn_->setEnabled(enabled);
    save_map_btn_->setEnabled(enabled);
    nav_goal_btn_->setEnabled(enabled);
}

void MainWindow::onSwitchMap()
{
    QString world = map_combo_->currentText();
    status_label_->setText(QString("正在启动仿真: %1...").arg(world));
    launch_manager_->switchWorld(world);
}

void MainWindow::onApplyPlanner()
{
    QString planner = planner_combo_->currentText();
    status_label_->setText(QString("切换避障算法: %1...").arg(planner));
    nav_controller_->switchPlanner(planner);
    ConfigManager::instance().setCurrentPlannerCombo(planner);
}

void MainWindow::onStopRobot()
{
    nav_controller_->emergencyStop();
    status_label_->setText("已紧急停止");
}

void MainWindow::onToggleNavGoal()
{
    bool active = nav_goal_btn_->isChecked();
    nav_controller_->toggleNavGoalMode(active);
    nav_goal_active_ = active;

    if (active) {
        status_label_->setText("导航目标模式: 点击地图设置目标点");
        map_view_->setCursor(Qt::CrossCursor);
    } else {
        status_label_->setText("导航目标模式已关闭");
        map_view_->setCursor(Qt::ArrowCursor);
    }
}

void MainWindow::onStartSlam()
{
    if (slam_active_) {
        // 停止建图
        slam_active_ = false;
        slam_btn_->setText("开始建图");
        slam_btn_->setStyleSheet("");
        status_label_->setText("建图已停止，请记得保存地图");
        launch_manager_->stopAll();
    } else {
        // 开始建图
        slam_active_ = true;
        slam_btn_->setText("停止建图");
        slam_btn_->setStyleSheet("background: #8a6a1a; color: #ffcc44;");
        QString world = map_combo_->currentText();
        status_label_->setText(QString("SLAM 建图模式: %1").arg(world));
        launch_manager_->startSlam(world);
    }
}

void MainWindow::onSaveMap()
{
    auto& cfg = ConfigManager::instance();
    QString worldName = map_combo_->currentText().replace(".world", "");

    // 保存到源码目录的 maps/ (这样才能被 colcon build 安装)
    QString srcMapsDir = QDir::homePath() + "/ros2_ws2222/src/robot_bringup/maps";
    QString yamlFile = srcMapsDir + "/" + worldName + ".yaml";
    QString pgmFile = srcMapsDir + "/" + worldName + ".pgm";
    QString timestamp = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");

    // 先备份旧地图（如果存在）
    if (QFile::exists(yamlFile)) {
        QString backupYaml = yamlFile + "." + timestamp + ".bak";
        QString backupPgm = pgmFile + "." + timestamp + ".bak";
        QFile::copy(yamlFile, backupYaml);
        QFile::copy(pgmFile, backupPgm);
        qDebug() << "Backed up old map to:" << backupYaml;
    }

    // 基础文件名（不含扩展名）
    QString filepath = srcMapsDir + "/" + worldName;
    nav_controller_->saveMap(filepath);
    status_label_->setText(QString("正在保存地图: %1.yaml").arg(filepath));
}

// ---- ROS 数据更新 ----

void MainWindow::onSpeedUpdated(double linear, double angular)
{
    linear_speed_lcd_->display(QString::number(linear, 'f', 2));
    angular_speed_lcd_->display(QString::number(angular, 'f', 2));
}

void MainWindow::onPositionUpdated(double x, double y, double theta)
{
    pos_x_label_->setText(QString::number(x, 'f', 3));
    pos_y_label_->setText(QString::number(y, 'f', 3));
    pos_theta_label_->setText(QString::number(theta, 'f', 3));
}

void MainWindow::onMapReceived(const QImage& map, double ox, double oy, double res,
                               double w, double h)
{
    map_renderer_->updateMap(map, ox, oy, res, w, h);
    map_view_->fitInView(map_scene_->sceneRect(), Qt::KeepAspectRatio);

    // 首次收到地图时发布初始位姿
    // 机器人 spawn 在 (-2.0, -0.5)，与 AMCL initial_pose 配置一致
    // slam_toolbox 建图时例外：无 AMCL，不需要纠偏
    if (first_map_received_) {
        first_map_received_ = false;
        auto publishPose = [this]() {
            ros_manager_->publishInitialPose(-2.0, -0.5, 0.0);
            qDebug() << "Publishing initial pose at (-2.0, -0.5, 0.0) — matching robot spawn";
        };
        publishPose();
        // 单次延迟重试，避免多次重发覆盖 RViz 手动修正
        QTimer::singleShot(3000, this, publishPose);
        qDebug() << "First map received (origin:" << ox << "," << oy
                 << " res:" << res << "), publishing initial pose at (-2.0, -0.5) with 1 retry";
    }
}

void MainWindow::onPlanReceived(const QVector<QPointF>& points)
{
    qDebug() << "[UI] onPlanReceived:" << points.size() << "points";
    map_renderer_->updatePlan(points);
}

void MainWindow::onNavResult(int code)
{
    // code: 1=SUCCEEDED, 2=CANCELED, 3=ABORTED, 0=UNKNOWN, -1/-2=自定义错误
    if (code == 1) {
        showMessage("导航完成", "机器人已到达目标位置");
        status_label_->setText("导航完成 ✓");
    } else if (code == -1) {
        status_label_->setText("导航错误: 无法连接导航服务 (action server 未就绪)");
    } else if (code == -2) {
        status_label_->setText("导航错误: 目标被服务器拒绝 (可能TF树未就绪，等待AMCL收敛后重试)");
    } else if (code == 3) {
        status_label_->setText("导航中止: 无法抵达目标");
    }
    // code 2 (CANCELED) / 0 (UNKNOWN): 用户取消了或新目标覆盖，不更新状态栏
}

void MainWindow::onSimulationStarted()
{
    setButtonsEnabled(true);
    switch_map_btn_->setEnabled(true);  // 运行后仍可切换地图
    status_label_->setText("仿真运行中 - 可切换地图、选择避障算法、设置导航目标");
}

void MainWindow::onSimulationStopped()
{
    setButtonsEnabled(false);
    switch_map_btn_->setEnabled(true);  // 停止后可以重新启动
    map_renderer_->clear();
    first_map_received_ = true;  // 下次启动重新发初始位姿
    status_label_->setText("仿真已停止");
}

void MainWindow::onSimulationError(const QString& msg)
{
    setButtonsEnabled(false);
    switch_map_btn_->setEnabled(true);  // 出错后可以重试
    first_map_received_ = true;  // 下次启动重新发初始位姿
    status_label_->setText("错误: " + msg);
    showMessage("仿真错误", msg);
}

// ---- 地图交互事件 ----

bool MainWindow::eventFilter(QObject* obj, QEvent* event)
{
    if (obj == map_view_->viewport()) {
        if (event->type() == QEvent::Wheel) {
            wheelEvent(static_cast<QWheelEvent*>(event));
            return true;
        }
        if (event->type() == QEvent::MouseButtonPress) {
            mousePressEvent(static_cast<QMouseEvent*>(event));
            return true;
        }
        if (event->type() == QEvent::MouseMove) {
            mouseMoveEvent(static_cast<QMouseEvent*>(event));
            return true;
        }
        if (event->type() == QEvent::MouseButtonRelease) {
            mouseReleaseEvent(static_cast<QMouseEvent*>(event));
            return true;
        }
    }
    return QMainWindow::eventFilter(obj, event);
}

void MainWindow::wheelEvent(QWheelEvent* event)
{
    double scaleFactor = 1.15;
    if (event->angleDelta().y() > 0) {
        if (current_zoom_ < 5.0) {
            map_view_->scale(scaleFactor, scaleFactor);
            current_zoom_ *= scaleFactor;
        }
    } else {
        if (current_zoom_ > 0.2) {
            map_view_->scale(1.0/scaleFactor, 1.0/scaleFactor);
            current_zoom_ /= scaleFactor;
        }
    }
}

void MainWindow::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton && nav_goal_active_ && map_renderer_->hasMap()) {
        // 地图点击 -> 导航目标
        QPointF scenePt = map_view_->mapToScene(event->pos());
        QPointF worldPt = map_renderer_->pixelToWorld(scenePt.x(), scenePt.y());
        nav_controller_->sendGoalFromMapClick(worldPt.x(), worldPt.y());
        status_label_->setText(QString("导航目标: (%1, %2)")
                               .arg(worldPt.x(), 0, 'f', 2)
                               .arg(worldPt.y(), 0, 'f', 2));
    } else if (event->button() == Qt::RightButton || event->button() == Qt::MiddleButton) {
        // 右键/中键拖拽平移
        is_panning_ = true;
        last_pan_point_ = event->pos();
        map_view_->setCursor(Qt::ClosedHandCursor);
    }
}

void MainWindow::mouseMoveEvent(QMouseEvent* event)
{
    if (is_panning_) {
        QPoint delta = event->pos() - last_pan_point_;
        last_pan_point_ = event->pos();
        map_view_->horizontalScrollBar()->setValue(
            map_view_->horizontalScrollBar()->value() - delta.x());
        map_view_->verticalScrollBar()->setValue(
            map_view_->verticalScrollBar()->value() - delta.y());
    }
}

void MainWindow::mouseReleaseEvent(QMouseEvent* event)
{
    if (is_panning_) {
        is_panning_ = false;
        if (nav_goal_active_) {
            map_view_->setCursor(Qt::CrossCursor);
        } else {
            map_view_->setCursor(Qt::ArrowCursor);
        }
    }
}

void MainWindow::closeEvent(QCloseEvent* event)
{
    qDebug() << "Closing application...";
    launch_manager_->stopAll();
    ros_manager_->stop();
    event->accept();
}

void MainWindow::onPlannerComboChanged(int index)
{
    static const std::map<QString, QString> desc = {
        {"DWB + NavFn (默认)", "经典稳定，速度最快"},
        {"DWB + SMAC 2D",      "路径更平滑，狭窄空间更好"},
    };
    QString name = planner_combo_->itemText(index);
    auto it = desc.find(name);
    if (it != desc.end()) {
        planner_desc_label_->setText(it->second);
    }
}

void MainWindow::showMessage(const QString& title, const QString& msg)
{
    QMessageBox box(this);
    box.setWindowTitle(title);
    box.setText(msg);
    box.setIcon(QMessageBox::Information);
    box.setStyleSheet("QMessageBox { background: #1a1a3a; color: #ddeeff; } "
                      "QPushButton { min-width: 80px; }");
    box.exec();
}
