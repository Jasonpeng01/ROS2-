#include "ros2_qt_gui/ros_manager.h"
#include <QMetaObject>
#include <QDebug>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

RosManager::RosManager(QObject* parent)
    : QObject(parent)
    , Node("ros2_qt_gui_node")
{
    // 设置 QoS
    auto reliable_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
    // 使用 Best Effort + volatile 来避免 transient_local 的 DDS 匹配时机问题
    // 改为使用 reliable + transient_local 并在之后加 fallback 重试机制
    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();

    // 创建订阅（使用 lambda 代替 std::bind，更可靠）
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", reliable_qos,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
            this->odomCallback(msg);
        });

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
            RCLCPP_INFO(this->get_logger(), "!!! mapCallback lambda triggered !!! size=%dx%d",
                        msg->info.width, msg->info.height);
            this->mapCallback(msg);
        });

    auto best_effort_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();

    plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/plan", best_effort_qos,
        [this](const nav_msgs::msg::Path::SharedPtr msg) {
            qDebug() << "[Plan] /plan received:" << msg->poses.size() << "poses"
                     << "frame:" << msg->header.frame_id.c_str();
            this->planCallback(msg);
        });

    local_plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        "/local_plan", best_effort_qos,
        [this](const nav_msgs::msg::Path::SharedPtr msg) {
            qDebug() << "[Plan] /local_plan received:" << msg->poses.size() << "poses";
            this->planCallback(msg);
        });

    // 创建发布
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    // 使用 transient_local 确保 AMCL 即使后订阅也能收到初始位姿
    auto init_pose_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    init_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", init_pose_qos);

    // 创建 Action Client
    nav_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    // 创建参数客户端（用于规划器切换）
    controller_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this, "/controller_server");
    planner_param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
        this, "/planner_server");

    qDebug() << "RosManager created, node:" << this->get_name()
             << ", /map subscription created";
}

RosManager::~RosManager()
{
    stop();
}

void RosManager::start()
{
    if (running_) return;
    running_ = true;

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(shared_from_this());

    // 每5秒输出一次订阅诊断信息
    diag_timer_ = this->create_wall_timer(std::chrono::seconds(5), [this]() {
        size_t map_count = 0, odom_count = 0, plan_count = 0;
        if (map_sub_) map_count = map_sub_->get_publisher_count();
        if (odom_sub_) odom_count = odom_sub_->get_publisher_count();
        if (plan_sub_) plan_count = plan_sub_->get_publisher_count();
        bool nav_ready = nav_client_ ? nav_client_->action_server_is_ready() : false;
        qDebug() << "[Diag] Publishers matched - map:" << map_count
                 << "odom:" << odom_count << "plan:" << plan_count
                 << "| Nav action server:" << (nav_ready ? "READY" : "NOT READY")
                 << "| running:" << running_;
    });

    spin_thread_ = std::make_unique<std::thread>([this]() {
        qDebug() << "RosManager spin thread started";
        executor_->spin();
        qDebug() << "RosManager spin thread exiting";
    });

    qDebug() << "RosManager started, node:" << this->get_fully_qualified_name();
}

void RosManager::stop()
{
    if (!running_) return;
    running_ = false;

    // 取消诊断定时器
    if (diag_timer_) {
        diag_timer_->cancel();
        diag_timer_.reset();
    }

    // 取消 executor（中断 spin_all 的阻塞等待）
    if (executor_) {
        executor_->cancel();
    }

    if (spin_thread_ && spin_thread_->joinable()) {
        spin_thread_->join();
    }
    if (executor_) {
        executor_->remove_node(shared_from_this());
    }

    qDebug() << "RosManager stopped";
}

// ---- 订阅回调 ----

void RosManager::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    linear_speed_ = msg->twist.twist.linear.x;
    angular_speed_ = msg->twist.twist.angular.z;
    pos_x_ = msg->pose.pose.position.x;
    pos_y_ = msg->pose.pose.position.y;

    // 从四元数提取 yaw
    tf2::Quaternion q(
        msg->pose.pose.orientation.x,
        msg->pose.pose.orientation.y,
        msg->pose.pose.orientation.z,
        msg->pose.pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch;
    m.getRPY(roll, pitch, pos_theta_);

    // 直接 emit —— Qt::AutoConnection 自动检测跨线程并排队
    emit speedUpdated(linear_speed_, angular_speed_);
    emit positionUpdated(pos_x_, pos_y_, pos_theta_);
    emit robotPoseUpdated(pos_x_, pos_y_, pos_theta_);
}

void RosManager::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    int w = msg->info.width;
    int h = msg->info.height;

    qDebug() << "RosManager::mapCallback TRIGGERED! size:" << w << "x" << h
             << "resolution:" << msg->info.resolution
             << "origin:" << msg->info.origin.position.x << msg->info.origin.position.y;

    if (w == 0 || h == 0) {
        qWarning() << "RosManager::mapCallback: empty map, ignoring";
        return;
    }

    // 使用 ARGB32 格式（Qt 原生格式，兼容性最好）
    QImage image(w, h, QImage::Format_ARGB32);
    // 默认填充灰色（未知区域）
    image.fill(qRgb(128, 128, 128));

    for (int y = 0; y < h; ++y) {
        QRgb* line = reinterpret_cast<QRgb*>(image.scanLine(y));
        for (int x = 0; x < w; ++x) {
            int idx = x + (h - 1 - y) * w; // 翻转 Y 轴（图像Y=0=顶部 → 网格最后一行=世界顶部）
            int8_t val = msg->data[idx];

            if (val == 0) {
                line[x] = qRgb(255, 255, 255); // 空闲 - 白色
            } else if (val > 0) {
                // 障碍物概率 → 灰度 (100=纯黑, 1=近白)
                int shade = 255 - (val * 255 / 100);
                if (shade < 0) shade = 0;
                line[x] = qRgb(shade, shade, shade);
            }
            // val == -1: 保留灰色填充（未知）
        }
    }

    emit mapReceived(image,
                     msg->info.origin.position.x,
                     msg->info.origin.position.y,
                     msg->info.resolution,
                     msg->info.width * msg->info.resolution,
                     msg->info.height * msg->info.resolution);
}

void RosManager::planCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
    QVector<QPointF> points;
    points.reserve(msg->poses.size());
    for (const auto& pose : msg->poses) {
        points.append(QPointF(pose.pose.position.x, pose.pose.position.y));
    }

    qDebug() << "[Plan] Emitting planReceived with" << points.size() << "points";
    emit planReceived(points);
}

void RosManager::navResultCallback(
    const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult& result)
{
    int code = static_cast<int>(result.code);
    emit navResultReceived(code);
}

// ---- 发布 ----

void RosManager::publishCmdVel(double linear, double angular)
{
    auto msg = geometry_msgs::msg::Twist();
    msg.linear.x = linear;
    msg.angular.z = angular;
    cmd_vel_pub_->publish(msg);
}

void RosManager::publishStop()
{
    publishCmdVel(0.0, 0.0);
}

void RosManager::publishInitialPose(double x, double y, double yaw)
{
    auto msg = geometry_msgs::msg::PoseWithCovarianceStamped();
    msg.header.frame_id = "map";
    msg.header.stamp = this->now();
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.y = y;
    msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    msg.pose.pose.orientation.x = q.x();
    msg.pose.pose.orientation.y = q.y();
    msg.pose.pose.orientation.z = q.z();
    msg.pose.pose.orientation.w = q.w();

    // 中等置信度
    msg.pose.covariance[0] = 0.25;
    msg.pose.covariance[7] = 0.25;
    msg.pose.covariance[35] = 0.0685;

    init_pose_pub_->publish(msg);
}

// ---- 导航 ----

void RosManager::sendNavGoal(double x, double y, double yaw)
{
    // 非阻塞检查：避免 wait_for_action_server() 阻塞 QT 主线程导致 UI 无响应
    if (!nav_client_->action_server_is_ready()) {
        qWarning() << "NavigateToPose action server not available";
        emit navResultReceived(-1);
        return;
    }

    auto goal = NavigateToPose::Goal();
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = this->now();
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;

    tf2::Quaternion q;
    q.setRPY(0, 0, yaw);
    goal.pose.pose.orientation.x = q.x();
    goal.pose.pose.orientation.y = q.y();
    goal.pose.pose.orientation.z = q.z();
    goal.pose.pose.orientation.w = q.w();

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    // 目标响应回调：双重日志确保输出可见
    send_goal_options.goal_response_callback =
        [this](const rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr& goal_handle) {
        qWarning() << "==============================================";
        qWarning() << "!!! ACTION GOAL RESPONSE CALLBACK FIRED !!!";
        qWarning() << "==============================================";
        if (!goal_handle) {
            RCLCPP_WARN(this->get_logger(), "Nav goal REJECTED");
            emit navResultReceived(-2);
        } else {
            RCLCPP_INFO(this->get_logger(), "Nav goal ACCEPTED");
        }
    };

    // 结果回调
    send_goal_options.result_callback =
        [this](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult& result) {
        qWarning() << "!!! ACTION RESULT CALLBACK FIRED !!! code:" << (int)result.code;
        emit navResultReceived(static_cast<int>(result.code));
    };

    // 反馈回调
    send_goal_options.feedback_callback =
        [this](rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr,
               const std::shared_ptr<const NavigateToPose::Feedback> feedback) {
        qWarning() << "!!! FEEDBACK:" << feedback->distance_remaining;
    };

    try {
        last_goal_future_ = nav_client_->async_send_goal(goal, send_goal_options);
        qWarning() << "=== Nav goal SENT to" << x << y << "===";
    } catch (const std::exception& e) {
        qWarning() << "Exception sending nav goal:" << e.what();
    }
}

void RosManager::cancelNavGoal()
{
    nav_client_->async_cancel_all_goals();
    publishStop();
}

// ---- 规划器切换 ----

void RosManager::switchPlanner(const std::string& plugin_name, bool is_local)
{
    auto& client = is_local ? controller_param_client_ : planner_param_client_;

    std::string param_name = is_local ? "FollowPath.plugin" : "GridBased.plugin";

    auto callback = [this](std::shared_future<std::vector<rcl_interfaces::msg::SetParametersResult>> f) {
        try {
            auto results = f.get();
            for (const auto& result : results) {
                if (!result.successful) {
                    qWarning() << "Failed to switch planner:" << result.reason.c_str();
                } else {
                    qDebug() << "Planner switched successfully";
                }
            }
        } catch (const std::exception& e) {
            qWarning() << "Exception switching planner:" << e.what();
        }
    };

    auto future = client->set_parameters(
        {rclcpp::Parameter(param_name, plugin_name)},
        callback);
}
