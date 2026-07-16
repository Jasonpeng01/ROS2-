#ifndef LAUNCH_MANAGER_H
#define LAUNCH_MANAGER_H

#include <QObject>
#include <QProcess>
#include <QString>
#include <QTimer>

/**
 * 仿真生命周期管理器
 * 使用 QProcess 启动/停止 ROS2 launch 文件
 * 优雅关闭: SIGTERM -> wait 5s -> SIGKILL
 */
class LaunchManager : public QObject
{
    Q_OBJECT

public:
    enum State {
        IDLE,
        STARTING,
        RUNNING,
        STOPPING,
        ERROR
    };

    explicit LaunchManager(QObject* parent = nullptr);
    ~LaunchManager();

    State state() const { return state_; }

public slots:
    void switchWorld(const QString& worldName);
    void startSlam(const QString& worldName);
    void stopAll();
    void emergencyStop();

signals:
    void stateChanged(int newState);
    void simulationStarted();
    void simulationStopped();
    void simulationError(const QString& message);
    void processOutput(const QString& text);

private slots:
    void onProcessStarted();
    void onProcessFinished(int exitCode, QProcess::ExitStatus status);
    void onReadyRead();
    void onProcessError(QProcess::ProcessError error);
    void onStartupTimeout();

private:
    void startSimulation(const QString& worldName, bool slamMode);
    void killProcess(QProcess*& proc);
    void cleanupAll();
    void setState(State s);

    QProcess* sim_process_ = nullptr;
    QTimer* startup_timer_;
    QTimer* fallback_timer_;          // 备用定时器: 20s 后强制标记启动成功
    State state_ = IDLE;
    QString current_world_;
    bool slam_mode_ = false;

    static constexpr int STARTUP_TIMEOUT_MS = 60000;
    static constexpr int FALLBACK_TIMEOUT_MS = 20000;    // 备用: 20s
    static constexpr int PROCESS_KILL_TIMEOUT_MS = 5000;
};

#endif // LAUNCH_MANAGER_H
