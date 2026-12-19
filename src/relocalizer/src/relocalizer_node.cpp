// relocalizer_node.cpp
// 订阅 /initialpose (geometry_msgs/PoseWithCovarianceStamped)，
// 收到后执行“运行中重定位”：
//   1. 查询当前轨迹状态（GetTrajectoryStates）
//   2. 冻结(finish)当前活动轨迹（释放话题、固定位姿约束）
//   3. 调用 start_trajectory（use_initial_pose=true，
//      relative_to_trajectory_id=刚冻结的旧轨迹）
//   4. 新轨迹以 /initialpose 位姿为初值，在全局地图中重新定位
//
// 这适用于：cartographer 运行中（建图或定位），位姿丢失时
// 收到 /initialpose 原地重新定位。
//
// ROS 2 适配说明 (ROS 1 -> ROS 2 Foxy):
//   - ros::NodeHandle             -> rclcpp::Node
//   - nh_.subscribe               -> create_subscription
//   - nh_.serviceClient + .call() -> create_client + async_send_request + future
//     ROS 2 没有同步阻塞的 service call，这里统一封装 CallService()，
//     用 spin_until_future_complete 等待结果，保持与 ROS 1 相同的"同步调用"语义。
//   - pnh_.param("xxx")           -> declare_parameter + get_parameter
//   - 消息/服务命名              -> cartographer_ros_msgs::srv::Xxx / msg::Xxx

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <future>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <cartographer_ros_msgs/msg/status_code.hpp>
#include <cartographer_ros_msgs/msg/trajectory_states.hpp>
#include <cartographer_ros_msgs/srv/finish_trajectory.hpp>
#include <cartographer_ros_msgs/srv/get_trajectory_states.hpp>
#include <cartographer_ros_msgs/srv/start_trajectory.hpp>

namespace {

class InitialPoseRelocalizer : public ::rclcpp::Node {
 public:
  InitialPoseRelocalizer() : Node("relocalizer_node") {
    // ---- 回调组 (ROS 2 适配关键) ----
    // ROS 1 的 srv.call() 是同步阻塞的, 在订阅回调里直接调用没问题。
    // ROS 2 里我们用 spin_until_future_complete 模拟同步调用, 但如果订阅
    // 回调本身就跑在默认的 MutuallyExclusive 回调组里, 再进 spin 会死锁
    // (同一时刻只允许一个回调, 等待自己的兄弟回调永不返回)。
    //
    // 解决办法: 把订阅和服务客户端放进一个 Reentrant (可重入) 回调组,
    // 允许在等待服务响应的同时执行其他回调。
    callback_group_ =
        create_callback_group(::rclcpp::CallbackGroupType::Reentrant);

    // ---- 参数 ----
    // ROS 2 中原来的私有参数 (~xxx) 直接作为本节点的参数名
    configuration_directory_ =
        declare_parameter<std::string>("configuration_directory", "");
    configuration_basename_ =
        declare_parameter<std::string>("configuration_basename", "");
    // 若 >=0，固定相对该轨迹启动；若 -1，自动用刚冻结的活动轨迹
    relative_to_trajectory_id_ =
        declare_parameter<int>("relative_to_trajectory_id", -1);
    // 收到 /initialpose 时是否先冻结当前活动轨迹
    finish_previous_trajectory_ =
        declare_parameter<bool>("finish_previous_trajectory", true);
    start_trajectory_service_ = declare_parameter<std::string>(
        "start_trajectory_service", "start_trajectory");
    finish_trajectory_service_ = declare_parameter<std::string>(
        "finish_trajectory_service", "finish_trajectory");
    get_trajectory_states_service_ = declare_parameter<std::string>(
        "get_trajectory_states_service", "get_trajectory_states");

    // ---- 订阅 /initialpose ----
    ::rclcpp::SubscriptionOptions sub_options;
    sub_options.callback_group = callback_group_;
    sub_initialpose_ =
        create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 1,
            std::bind(&InitialPoseRelocalizer::InitialPoseCallback, this,
                      std::placeholders::_1),
            sub_options);

    // ---- 服务客户端 ----
    srv_start_ = create_client<cartographer_ros_msgs::srv::StartTrajectory>(
        start_trajectory_service_,
        ::rmw_qos_profile_services_default, callback_group_);
    srv_finish_ = create_client<cartographer_ros_msgs::srv::FinishTrajectory>(
        finish_trajectory_service_,
        ::rmw_qos_profile_services_default, callback_group_);
    srv_states_ =
        create_client<cartographer_ros_msgs::srv::GetTrajectoryStates>(
            get_trajectory_states_service_,
            ::rmw_qos_profile_services_default, callback_group_);

    RCLCPP_INFO(get_logger(),
                "[relocalizer] waiting for cartographer services...");
    // ROS 2 没有 waitForExistence(超时)，用 wait_for_service 等价实现
    WaitForService<cartographer_ros_msgs::srv::StartTrajectory>(
        srv_start_, std::chrono::seconds(30));
    WaitForService<cartographer_ros_msgs::srv::GetTrajectoryStates>(
        srv_states_, std::chrono::seconds(5));
    RCLCPP_INFO(
        get_logger(),
        "[relocalizer] services available. Waiting for /initialpose...");
  }

 private:
  // ROS 2 等价于 ROS 1 的 serviceClient.waitForExistence(timeout)
  template <typename SrvT>
  bool WaitForService(const typename ::rclcpp::Client<SrvT>::SharedPtr& client,
                      std::chrono::nanoseconds timeout) {
    return client->wait_for_service(timeout);
  }

  // ROS 1 的同步 srv.call() 在 ROS 2 中需要 async_send_request + future。
  // 这里封装成同步语义：发送请求并等待完成，返回是否成功。
  //
  // ROS 2 适配 (关键): 这里**不能**用 spin_until_future_complete。
  // 因为本节点已经加入 MultiThreadedExecutor, 而 Foxy 的
  // spin_until_future_complete(node_base, future) 内部会新建一个执行器
  // 并把节点加进去, 于是抛:
  //     std::runtime_error: Node has already been added to an executor.
  // 正确做法是直接等 future —— MultiThreadedExecutor 已在别的线程里
  // 处理服务响应, future 会被正常置位。
  template <typename SrvT>
  bool CallService(
      const typename ::rclcpp::Client<SrvT>::SharedPtr& client,
      const std::shared_ptr<typename SrvT::Request>& request,
      std::shared_ptr<typename SrvT::Response>* response_out,
      std::chrono::nanoseconds timeout = std::chrono::seconds(10)) {
    if (!client->service_is_ready()) {
      return false;
    }
    auto future = client->async_send_request(request);
    if (future.wait_for(timeout) != std::future_status::ready) {
      RCLCPP_WARN(get_logger(), "[relocalizer] service call timed out");
      return false;
    }
    *response_out = future.get();
    return true;
  }

  // 查询当前 ACTIVE 轨迹 id，返回 -1 表示没有
  int GetActiveTrajectoryId() {
    auto request = std::make_shared<
        cartographer_ros_msgs::srv::GetTrajectoryStates::Request>();
    std::shared_ptr<cartographer_ros_msgs::srv::GetTrajectoryStates::Response>
        response;
    if (!CallService<cartographer_ros_msgs::srv::GetTrajectoryStates>(
            srv_states_, request, &response)) {
      RCLCPP_WARN(get_logger(),
                  "[relocalizer] get_trajectory_states call failed");
      return -1;
    }
    const auto& ids = response->trajectory_states.trajectory_id;
    const auto& states = response->trajectory_states.trajectory_state;
    for (size_t i = 0; i < ids.size(); ++i) {
      if (states[i] == cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE) {
        return ids[i];
      }
    }
    return -1;
  }

  void InitialPoseCallback(
      const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
    RCLCPP_INFO(get_logger(),
                "[relocalizer] received /initialpose at (%.3f, %.3f, %.3f)",
                msg->pose.pose.position.x, msg->pose.pose.position.y,
                msg->pose.pose.position.z);

    // ---- 1. 冻结当前活动轨迹 ----
    int relative_id = relative_to_trajectory_id_;
    if (finish_previous_trajectory_) {
      const int active_id = GetActiveTrajectoryId();
      if (active_id < 0) {
        RCLCPP_WARN(get_logger(),
                    "[relocalizer] no active trajectory to finish; "
                    "proceeding with relative_to_trajectory_id=%d",
                    relative_id);
      } else {
        auto fin = std::make_shared<
            cartographer_ros_msgs::srv::FinishTrajectory::Request>();
        fin->trajectory_id = active_id;
        std::shared_ptr<
            cartographer_ros_msgs::srv::FinishTrajectory::Response>
            fin_response;
        if (!CallService<cartographer_ros_msgs::srv::FinishTrajectory>(
                srv_finish_, fin, &fin_response)) {
          RCLCPP_ERROR(get_logger(),
                       "[relocalizer] finish_trajectory(%d) call failed",
                       active_id);
          return;
        }
        RCLCPP_INFO(get_logger(), "[relocalizer] finished trajectory %d",
                    active_id);
        // 若未显式指定相对轨迹，则相对刚冻结的这条
        if (relative_id < 0) relative_id = active_id;
      }
    }

    // ---- 2. 启动新轨迹（带初始位姿） ----
    auto srv = std::make_shared<
        cartographer_ros_msgs::srv::StartTrajectory::Request>();
    srv->configuration_directory = configuration_directory_;
    srv->configuration_basename = configuration_basename_;
    srv->use_initial_pose = true;
    srv->initial_pose = msg->pose.pose;  // geometry_msgs/Pose
    srv->relative_to_trajectory_id = relative_id;

    std::shared_ptr<cartographer_ros_msgs::srv::StartTrajectory::Response>
        response;
    if (!CallService<cartographer_ros_msgs::srv::StartTrajectory>(
            srv_start_, srv, &response)) {
      RCLCPP_ERROR(get_logger(),
                   "[relocalizer] start_trajectory service call failed");
      return;
    }
    if (response->status.code != cartographer_ros_msgs::msg::StatusCode::OK) {
      RCLCPP_ERROR(get_logger(), "[relocalizer] start_trajectory error: %s",
                   response->status.message.c_str());
      return;
    }
    RCLCPP_INFO(get_logger(),
                "[relocalizer] started trajectory id=%d for relocalization "
                "(relative to %d)",
                response->trajectory_id, relative_id);
  }

  rclcpp::Subscription<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      sub_initialpose_;
  ::rclcpp::CallbackGroup::SharedPtr callback_group_;
  rclcpp::Client<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr
      srv_start_;
  rclcpp::Client<cartographer_ros_msgs::srv::FinishTrajectory>::SharedPtr
      srv_finish_;
  rclcpp::Client<cartographer_ros_msgs::srv::GetTrajectoryStates>::SharedPtr
      srv_states_;

  std::string configuration_directory_;
  std::string configuration_basename_;
  int relative_to_trajectory_id_ = -1;
  bool finish_previous_trajectory_ = true;
  std::string start_trajectory_service_ = "start_trajectory";
  std::string finish_trajectory_service_ = "finish_trajectory";
  std::string get_trajectory_states_service_ = "get_trajectory_states";
};

}  // namespace

int main(int argc, char** argv) {
  ::rclcpp::init(argc, argv);
  // ROS 2 适配: 必须用 MultiThreadedExecutor。
  // 节点在 /initialpose 回调里要同步等待服务响应 (future.wait_for),
  // 单线程 spin 下这个等待会阻塞唯一线程 -> 死锁。
  // 多线程执行器 + Reentrant 回调组才能让服务响应在另一个线程被处理。
  auto node = std::make_shared<InitialPoseRelocalizer>();
  ::rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();
  ::rclcpp::shutdown();
  return 0;
}
