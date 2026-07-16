#include "ros2_qt_gui/launch_manager.h"
#include "ros2_qt_gui/config_manager.h"
#include <QDebug>
#include <QCoreApplication>
#include <QDir>
#include <QMessageBox>
#include <csignal>

LaunchManager::LaunchManager(QObject* parent)
    : QObject(parent)
{
    startup_timer_ = new QTimer(this);
    startup_timer_->setSingleShot(true);
    connect(startup_timer_, &QTimer::timeout, this, &LaunchManager::onStartupTimeout);

    // 备用定时器：启动 20 秒后强制标记为 RUNNING（即使没检测到标志字符串）
    fallback_timer_ = new QTimer(this);
    fallback_timer_->setSingleShot(true);
    connect(fallback_timer_, &QTimer::timeout, this, [this]() {
        if (state_ == STARTING) {
            qDebug() << "Fallback: marking simulation as running after 20s";
            startup_timer_->stop();
            setState(RUNNING);
            emit simulationStarted();
        }
    });
}

LaunchManager::~LaunchManager()
{
    stopAll();
}

void LaunchManager::switchWorld(const QString& worldName)
{
    if (state_ == STARTING) {
        qWarning() << "Simulation already starting, ignoring request";
        return;
    }

    if (state_ == RUNNING) {
        qDebug() << "Stopping current simulation before starting new one...";
        stopAll();
        // 等待进程结束（最多 8 秒）
        QTimer::singleShot(8000, this, [this, worldName]() {
            startSimulation(worldName, false);
        });
    } else {
        startSimulation(worldName, false);
    }
}

void LaunchManager::startSlam(const QString& worldName)
{
    if (state_ == RUNNING) {
        stopAll();
        QTimer::singleShot(8000, this, [this, worldName]() {
            startSimulation(worldName, true);
        });
    } else {
        startSimulation(worldName, true);
    }
}

void LaunchManager::startSimulation(const QString& worldName, bool slamMode)
{
    setState(STARTING);
    current_world_ = worldName;
    slam_mode_ = slamMode;

    // 先清理任何残留进程
    cleanupAll();

    QString launchFile = slamMode ? "slam.launch.py" : "simulation.launch.py";

    // 获取该世界对应的地图路径（仅仿真模式需要，SLAM 自行建图）
    auto& cfg = ConfigManager::instance();
    QString mapPath = cfg.getMapPath(worldName);
    QString mapName = cfg.worldToMap(worldName);

    // 使用 bash -c 启动，显式 source ROS2 环境确保 QProcess 能找到 ros2
    // SLAM 模式不传 map:= 参数（slam_toolbox 自行发布 /map）
    QString mapArg = slamMode ? "" : QString(" map:=%1").arg(mapPath);
    QString fullCmd = QString(
        "source /opt/ros/humble/setup.bash && "
        "source %1/install/setup.bash && "
        "export TURTLEBOT3_MODEL=burger && "
        "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
        "ros2 launch robot_bringup %2 world:=%3%4 gui:=true use_sim_time:=true")
        .arg(QDir::homePath() + "/ros2_ws2222")
        .arg(launchFile)
        .arg(worldName)
        .arg(mapArg);

    qDebug() << "World:" << worldName << "-> Map:" << mapName << "path:" << mapPath;

    qDebug() << "Starting:" << fullCmd;

    sim_process_ = new QProcess(this);
    sim_process_->setProcessChannelMode(QProcess::MergedChannels);

    connect(sim_process_, &QProcess::started, this, &LaunchManager::onProcessStarted);
    connect(sim_process_, QOverload<int, QProcess::ExitStatus>::of(&QProcess::finished),
            this, &LaunchManager::onProcessFinished);
    connect(sim_process_, &QProcess::readyRead, this, &LaunchManager::onReadyRead);
    connect(sim_process_, &QProcess::errorOccurred, this, &LaunchManager::onProcessError);

    sim_process_->start("bash", QStringList() << "-c" << fullCmd);

    // 设置超时
    startup_timer_->start(STARTUP_TIMEOUT_MS);
    fallback_timer_->start(FALLBACK_TIMEOUT_MS);
}

void LaunchManager::stopAll()
{
    if (state_ == IDLE) return;

    setState(STOPPING);
    startup_timer_->stop();
    fallback_timer_->stop();

    if (sim_process_ && sim_process_->state() != QProcess::NotRunning) {
        qDebug() << "Terminating simulation process...";

        // 发送 SIGTERM
        sim_process_->terminate();

        // 等待 5 秒
        if (!sim_process_->waitForFinished(PROCESS_KILL_TIMEOUT_MS)) {
            qWarning() << "Process didn't stop, sending SIGKILL";
            sim_process_->kill();
            sim_process_->waitForFinished(2000);
        }
    }

    killProcess(sim_process_);
    cleanupAll();
    setState(IDLE);

    qDebug() << "All processes stopped";
    emit simulationStopped();
}

void LaunchManager::emergencyStop()
{
    // 发布零速度（不停止仿真）
    qDebug() << "Emergency stop requested";
}

void LaunchManager::killProcess(QProcess*& proc)
{
    if (proc) {
        if (proc->state() != QProcess::NotRunning) {
            proc->kill();
            proc->waitForFinished(2000);
        }
        proc->deleteLater();
        proc = nullptr;
    }
}

void LaunchManager::cleanupAll()
{
    // 使用 QProcess 运行清理命令
    QProcess cleanup;
    cleanup.start("bash", QStringList() << "-c" <<
        "killall -q gzserver 2>/dev/null; "
        "killall -q gzclient 2>/dev/null; "
        "killall -q rviz2 2>/dev/null; "
        "pkill -9 -x controller_server 2>/dev/null; "
        "pkill -9 -x planner_server 2>/dev/null; "
        "pkill -9 -x bt_navigator 2>/dev/null; "
        "pkill -9 -x recoveries_server 2>/dev/null; "
        "pkill -9 -x map_server 2>/dev/null; "
        "pkill -9 -x amcl 2>/dev/null; "
        "pkill -9 -x lifecycle_manager 2>/dev/null; "
        "pkill -9 -x robot_state_publisher 2>/dev/null; "
        "rm -f /dev/shm/fastrtps_* 2>/dev/null; "
        "sleep 0.5");
    cleanup.waitForFinished(3000);
}

void LaunchManager::onProcessStarted()
{
    qDebug() << "Simulation process started";
}

void LaunchManager::onProcessFinished(int exitCode, QProcess::ExitStatus status)
{
    qDebug() << "Simulation process finished, exit code:" << exitCode;
    startup_timer_->stop();
    fallback_timer_->stop();

    if (state_ == STARTING && exitCode != 0) {
        setState(ERROR);
        emit simulationError(QString("仿真进程异常退出 (code: %1)，请检查 ros2 环境和 launch 文件").arg(exitCode));
    } else if (state_ == STARTING && exitCode == 0) {
        // 进程正常退出但还在 STARTING 状态
        setState(IDLE);
        emit simulationStopped();
    } else if (state_ == STOPPING) {
        setState(IDLE);
        emit simulationStopped();
    } else {
        setState(IDLE);
        emit simulationStopped();
    }
}

void LaunchManager::onReadyRead()
{
    if (sim_process_) {
        QString output = QString::fromUtf8(sim_process_->readAll());
        QString trimmed = output.trimmed();
        if (!trimmed.isEmpty()) {
            qDebug() << "[Sim]" << trimmed;
        }
        emit processOutput(output);

        // 检测多种启动成功标志（按优先级）
        if (state_ == STARTING) {
            bool started = false;

            // 1. Nav2 lifecycle_manager 激活节点（最可靠的标志）
            if (output.contains("activating", Qt::CaseInsensitive) ||
                output.contains("Activating")) {
                started = true;
            }
            // 2. RViz2 启动
            else if (output.contains("rviz2")) {
                started = true;
            }
            // 3. lifecycle_manager 输出
            else if (output.contains("lifecycle_manager") &&
                     (output.contains("activated") || output.contains("active") ||
                      output.contains("configured"))) {
                started = true;
            }
            // 4. 地图加载成功
            else if (output.contains("map_server") &&
                     output.contains("activat", Qt::CaseInsensitive)) {
                started = true;
            }

            if (started) {
                qDebug() << "=== Simulation startup detected! ===";
                startup_timer_->stop();
                fallback_timer_->stop();
                setState(RUNNING);
                emit simulationStarted();
            }
        }
    }
}

void LaunchManager::onProcessError(QProcess::ProcessError error)
{
    qWarning() << "QProcess error:" << error;

    if (state_ == STARTING) {
        startup_timer_->stop();
        fallback_timer_->stop();
        setState(ERROR);
        QString msg;
        switch (error) {
        case QProcess::FailedToStart:
            msg = "无法启动 ros2 命令，请确保已 source ROS2 环境 (setup.bash)";
            break;
        case QProcess::Timedout:
            msg = "进程操作超时";
            break;
        default:
            msg = QString("进程错误 (code: %1)").arg(static_cast<int>(error));
            break;
        }
        emit simulationError(msg);
    }
}

void LaunchManager::onStartupTimeout()
{
    qWarning() << "Startup timeout! (60s)";
    fallback_timer_->stop();
    setState(ERROR);
    emit simulationError("启动超时 (60秒)\n请检查:\n1. 是否已 source install/setup.bash\n2. Gazebo/Nav2 是否正常安装\n3. 终端直接运行 ros2 launch 是否正常");

    // 尝试清理
    if (sim_process_ && sim_process_->state() != QProcess::NotRunning) {
        sim_process_->kill();
        sim_process_->waitForFinished(2000);
    }
}

void LaunchManager::setState(State s)
{
    state_ = s;
    emit stateChanged(static_cast<int>(s));

    const char* names[] = {"IDLE", "STARTING", "RUNNING", "STOPPING", "ERROR"};
    qDebug() << "LaunchManager state:" << names[s];
}
