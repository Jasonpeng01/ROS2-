#ifndef ROS_MANAGER_H
#define ROS_MANAGER_H

#include <QObject>
#include <QImage>
#include <QPointF>
#include <QVector>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/parameter_client.hpp>

/**
 * ROS2 节点封装
 * 在独立线程中运行，通过 Qt 信号与 GUI 线程通信
 */
class RosManager : public QObject, public rclcpp::Node
{
    Q_OBJECT

public:
    explicit RosManager(QObject* parent = nullptr);
    ~RosManager();

    void start();
    void stop();

    // 发布控制
    void publishCmdVel(double linear, double angular);
    void publishStop();
    void publishInitialPose(double x, double y, double yaw);

    // 导航 Action
    void sendNavGoal(double x, double y, double yaw);
    void cancelNavGoal();

    // 规划器切换
    void switchPlanner(const std::string& plugin_name, bool is_local);

    double getLinearSpeed() const { return linear_speed_; }
    double getAngularSpeed() const { return angular_speed_; }

signals:
    void speedUpdated(double linear, double angular);
    void positionUpdated(double x, double y, double theta);
    void robotPoseUpdated(double x, double y, double theta);
    void mapReceived(const QImage& map, double originX, double originY, double resolution,
                     double width, double height);
    void planReceived(const QVector<QPointF>& points);
    void navResultReceived(int result);

private:
    // ROS2 订阅回调 (在线程中执行)
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void planCallback(const nav_msgs::msg::Path::SharedPtr msg);

    // 导航 Action 回调
    void navResultCallback(const rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::WrappedResult& result);

    // 线程
    std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
    std::unique_ptr<std::thread> spin_thread_;
    std::atomic<bool> running_{false};

    // 订阅
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_plan_sub_;
    rclcpp::TimerBase::SharedPtr diag_timer_;  // 诊断定时器

    // 发布
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_pub_;

    // Action Client
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
    // 存储 async_send_goal 的 future，防止过早销毁
    std::shared_future<rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr> last_goal_future_;

    // 参数客户端
    std::shared_ptr<rclcpp::AsyncParametersClient> controller_param_client_;
    std::shared_ptr<rclcpp::AsyncParametersClient> planner_param_client_;

    // 缓存数据
    double linear_speed_ = 0.0;
    double angular_speed_ = 0.0;
    double pos_x_ = 0.0, pos_y_ = 0.0, pos_theta_ = 0.0;

    std::mutex data_mutex_;
};

#endif // ROS_MANAGER_H
