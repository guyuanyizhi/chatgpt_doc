/*
 * Copyright 2016 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer_ros/node.h"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <memory>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#include "Eigen/Core"
#include "std_srvs/srv/set_bool.hpp"
#include "absl/memory/memory.h"
#include "absl/strings/str_cat.h"
#include "cartographer/common/configuration_file_resolver.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/localization_guard.h"
#include "cartographer/common/port.h"
#include "cartographer/common/time.h"
#include "cartographer/mapping/pose_graph_interface.h"
#include "cartographer/mapping/proto/submap_visualization.pb.h"
#include "cartographer/metrics/register.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"
#include "cartographer/transform/transform.h"
#include "cartographer_ros/metrics/family_factory.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/sensor_bridge.h"
#include "cartographer_ros/tf_bridge.h"
#include "cartographer_ros/time_conversion.h"
#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "cartographer_ros_msgs/msg/status_response.hpp"
#include "cartographer_ros_msgs/msg/trajectory_states.hpp"
#include "glog/logging.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "cartographer_ros/compat_headers.h"
#include <visualization_msgs/msg/marker_array.hpp>

namespace cartographer_ros {

namespace carto = ::cartographer;

using carto::transform::Rigid3d;
using TrajectoryState =
    ::cartographer::mapping::PoseGraphInterface::TrajectoryState;

namespace {

// Subscribes to the 'topic' for 'trajectory_id' using the 'node_handle' and
// calls 'handler' on the 'node' to handle messages. Returns the subscriber.

/**
 * @brief 在node_handle中订阅topic,并与传入的回调函数进行注册
 *
 * ROS 2 适配说明:
 *   - ROS 1 的 subscribe 会把 boost::function 装箱, ROS 2 直接接受 lambda;
 *   - 回调参数从 ConstPtr 变为 ConstSharedPtr (按值传递 shared_ptr);
 *   - 保留 ROS 1 的 "只处理时间戳更新的消息" 逻辑, 避免 rosbag 回放时的
 *     乱序数据干扰;
 *   - QoS 使用 SensorDataQoS, 与常见传感器发布端匹配, 也避免回放阻塞.
 */
template <typename MessageType>
::rclcpp::SubscriptionBase::SharedPtr SubscribeWithHandler(
    void (Node::*handler)(int, const std::string&,
                          const typename MessageType::ConstSharedPtr),
    const int trajectory_id, const std::string& topic,
    ::rclcpp::Node::SharedPtr node_handle, Node* const node) {
  // ROS 2 中消息的时间戳来自 header.stamp, 这里保存上一条消息的时间戳,
  // 用于丢弃时间戳回退 (乱序) 的消息; 用 shared_ptr 让 lambda 可以修改它.
  auto last_message_time = std::make_shared<carto::common::SensorTimeGuard>();
  return node_handle->create_subscription<MessageType>(
      topic, rclcpp::SensorDataQoS(),
      [node, handler, trajectory_id, topic, last_message_time](
          const typename MessageType::ConstSharedPtr msg) {
        const auto& stamp = msg->header.stamp;
        if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return;
        if (last_message_time->Accept(int64_t{stamp.sec} * 1000000000 + stamp.nanosec)) {
          (node->*handler)(trajectory_id, topic, msg);
        }
      });
}

// 返回轨迹的状态
std::string TrajectoryStateToString(const TrajectoryState trajectory_state) {
  switch (trajectory_state) {
    case TrajectoryState::ACTIVE:
      return "ACTIVE";
    case TrajectoryState::FINISHED:
      return "FINISHED";
    case TrajectoryState::FROZEN:
      return "FROZEN";
    case TrajectoryState::DELETED:
      return "DELETED";
  }
  return "";
}

}  // namespace

/**
 * @brief
 * 声明ROS的一些topic的发布器, 服务的发布器, 以及将时间驱动的函数与定时器进行绑定
 *
 * @param[in] node_options 配置文件的内容
 * @param[in] map_builder SLAM算法的具体实现
 * @param[in] tf_buffer tf
 * @param[in] collect_metrics 是否启用metrics,默认不启用
 */
Node::Node(
    const NodeOptions& node_options,
    std::unique_ptr<cartographer::mapping::MapBuilderInterface> map_builder,
    tf2_ros::Buffer* const tf_buffer, const bool collect_metrics)
    : ::rclcpp::Node(
          "cartographer_node",
          // ROS 2 适配 (关键): rclcpp::NodeOptions 默认
          // automatically_declare_parameters_from_overrides = false,
          // 这样 launch 文件里通过 parameters 传入的 set_inital_pose_*
          // 不会出现在节点上, node_main 的 has_parameter() 会永远为 false,
          // 导致 "开机初始位姿" 这个 AGV 定制静默失效.
          // 这里显式打开自动声明, 复现 ROS 1 的 "全局参数可读" 语义.
          ::rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(
              true)),
      node_options_(node_options),
      // 【本工程补丁 2026-11-12】tf_buffer_ 的构造提到初始化列表，保证它在
      // map_builder_bridge_ 之前完成（成员按声明顺序初始化）：
      //   · 调用方传了 buffer（offline_node）→ 只做别名，不接管所有权
      //   · 调用方传 nullptr（node_main）→ 用**真实节点**的 clock 自建
      // 这样 node_main 不必再为“拿一个 clock”建一个临时 rclcpp::Node。
      // 那个临时节点曾与真实节点同名，导致：
      //   ros2 node list 两个 /cartographer_node、rqt_graph 多一个幽灵方框、
      //   `ros2 param get /cartographer_node` 命中不确定的那个。
      // 用 this->get_clock() 还顺带修正了 use_sim_time 语义：原来临时节点
      // 的 use_sim_time 恒为 false，回放 bag 时 Buffer 走的是墙上时间。
      tf_buffer_(tf_buffer != nullptr
                     ? std::shared_ptr<tf2_ros::Buffer>(
                           tf_buffer, [](tf2_ros::Buffer*) {})
                     : std::make_shared<tf2_ros::Buffer>(
                           this->get_clock(),
                           ::tf2::durationFromSec(10.))),
      // ROS 2: map_builder_bridge_ 在 node.h 中声明为 shared_ptr
      // (ROS 1 里是值成员), 这里显式构造它
      map_builder_bridge_(std::make_shared<MapBuilderBridge>(
          node_options_, std::move(map_builder), tf_buffer_.get())) {
  // ROS 2: 不再有独立的 node_handle_, rclcpp 节点自身就是 NodeHandle.
  // 这里保留一个指向自身的 shared_ptr (不接管所有权), 以复用 ROS 1 的写法.
  node_handle_ = ::rclcpp::Node::SharedPtr(this, [](::rclcpp::Node*) {});

  // tf_buffer_ 已在初始化列表中构造（见上方注释），这里只使用它。
  // ROS 2: broadcaster / listener 用 shared_ptr 成员持有
  tf_broadcaster_.reset(new tf2_ros::TransformBroadcaster(node_handle_));
  tf_listener_.reset(new tf2_ros::TransformListener(*tf_buffer_));

  // 将mutex_上锁, 防止在初始化时数据被更改
  absl::MutexLock lock(&mutex_);

  // 默认不启用
  if (collect_metrics) {
    metrics_registry_ = absl::make_unique<metrics::FamilyFactory>();
    carto::metrics::RegisterAllMetrics(metrics_registry_.get());
  }

  // Step: 1 声明需要发布的topic

  // 发布SubmapList
  submap_list_publisher_ =
      this->create_publisher<::cartographer_ros_msgs::msg::SubmapList>(
          kSubmapListTopic, kLatestOnlyPublisherQueueSize);
  // 发布轨迹
  trajectory_node_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kTrajectoryNodeListTopic, kLatestOnlyPublisherQueueSize);
  // 发布landmark_pose
  landmark_poses_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kLandmarkPosesListTopic, kLatestOnlyPublisherQueueSize);
  // 发布约束
  constraint_list_publisher_ =
      this->create_publisher<::visualization_msgs::msg::MarkerArray>(
          kConstraintListTopic, kLatestOnlyPublisherQueueSize);
  match_scores_publisher_ = this->create_publisher<::std_msgs::msg::String>(
      "localization/match_scores", 1);
  tracking_state_publisher_ = this->create_publisher<::std_msgs::msg::String>(
      "localization/frontend_state", 1);
  // 发布tracked_pose, 默认不发布
  if (node_options_.publish_tracked_pose) {
    tracked_pose_publisher_ =
        this->create_publisher<::geometry_msgs::msg::PoseStamped>(
            kTrackedPoseTopic, kLatestOnlyPublisherQueueSize);
  }
  // Step: 2 声明发布对应名字的ROS服务
  // ROS 2: create_service 回调签名为
  //   (shared_ptr<rmw_request_id_t>, shared_ptr<Request>, shared_ptr<Response>)
  submap_query_server_ =
      this->create_service<::cartographer_ros_msgs::srv::SubmapQuery>(
          kSubmapQueryServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::SubmapQuery::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::SubmapQuery::Response>
                     response) {
            HandleSubmapQuery(request_header, request, response);
          });
  trajectory_query_server_ =
      this->create_service<::cartographer_ros_msgs::srv::TrajectoryQuery>(
          kTrajectoryQueryServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::TrajectoryQuery::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::TrajectoryQuery::Response>
                     response) {
            HandleTrajectoryQuery(request_header, request, response);
          });
  start_trajectory_server_ =
      this->create_service<::cartographer_ros_msgs::srv::StartTrajectory>(
          kStartTrajectoryServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::StartTrajectory::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::StartTrajectory::Response>
                     response) {
            HandleStartTrajectory(request_header, request, response);
          });
  finish_trajectory_server_ =
      this->create_service<::cartographer_ros_msgs::srv::FinishTrajectory>(
          kFinishTrajectoryServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::FinishTrajectory::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::FinishTrajectory::Response>
                     response) {
            HandleFinishTrajectory(request_header, request, response);
          });
  write_state_server_ =
      this->create_service<::cartographer_ros_msgs::srv::WriteState>(
          kWriteStateServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::WriteState::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::WriteState::Response>
                     response) {
            HandleWriteState(request_header, request, response);
          });
  get_trajectory_states_server_ =
      this->create_service<::cartographer_ros_msgs::srv::GetTrajectoryStates>(
          kGetTrajectoryStatesServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<::cartographer_ros_msgs::srv::
                                           GetTrajectoryStates::Request>
                     request,
                 std::shared_ptr<::cartographer_ros_msgs::srv::
                                     GetTrajectoryStates::Response>
                     response) {
            HandleGetTrajectoryStates(request_header, request, response);
          });
  read_metrics_server_ =
      this->create_service<::cartographer_ros_msgs::srv::ReadMetrics>(
          kReadMetricsServiceName,
          [this](const std::shared_ptr<rmw_request_id_t> request_header,
                 const std::shared_ptr<
                     ::cartographer_ros_msgs::srv::ReadMetrics::Request>
                     request,
                 std::shared_ptr<
                     ::cartographer_ros_msgs::srv::ReadMetrics::Response>
                     response) {
            HandleReadMetrics(request_header, request, response);
          });

  // Step: 3 处理之后的点云的发布器
  scan_matched_point_cloud_publisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
          kScanMatchedPointCloudTopic, kLatestOnlyPublisherQueueSize);

  // Step: 4 进行定时器与函数的绑定, 定时发布数据
  // ROS 2 Foxy 的 rclcpp::Node 只提供 create_wall_timer (基于稳态时钟),
  // 没有 ROS 1 的 createTimer(ros::Duration) (基于 ROS 时间),
  // 因此 PublishLocalTrajectoryData 也用 wall timer 驱动.
  wall_timers_.push_back(this->create_wall_timer(
      std::chrono::milliseconds(
          static_cast<int>(node_options_.submap_publish_period_sec * 1000)),
      [this]() { PublishSubmapList(); }));
  if (node_options_.pose_publish_period_sec > 0) {
    publish_local_trajectory_data_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(
            static_cast<int>(node_options_.pose_publish_period_sec * 1000)),
        [this]() { PublishLocalTrajectoryData(); });
  }
  wall_timers_.push_back(this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(
          node_options_.trajectory_publish_period_sec * 1000)),
      [this]() { PublishTrajectoryNodeList(); }));
  wall_timers_.push_back(this->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(
          node_options_.trajectory_publish_period_sec * 1000)),
      [this]() { PublishLandmarkPosesList(); }));
  wall_timers_.push_back(this->create_wall_timer(
      std::chrono::milliseconds(
          static_cast<int>(kConstraintPublishPeriodSec * 1000)),
      [this]() { PublishConstraintList(); }));
  // 纯定位模式: 订阅 /initialpose, 收到后触发重定位
  if (node_options_.pure_location_mode) {
    reset_status_ = this->create_publisher<::std_msgs::msg::String>(
        "localization/relocalization_status", 10);
    wall_timers_.push_back(this->create_wall_timer(
        std::chrono::milliseconds(100), [this]() { PollSoftPose(); }));
    using Mode = ::std_srvs::srv::SetBool;
    service_servers_.push_back(this->create_service<Mode>(
        "set_hard_relocalization",
        [this](const std::shared_ptr<Mode::Request> request,
               std::shared_ptr<Mode::Response> response) {
          if (!global_map_ || !map_trajectory_id_ ||
              !trajectory_options_.trajectory_builder_options
                   .trajectory_builder_2d_options().use_global_localization()) {
            response->success = false;
            response->message = "Requires frozen pbstream and PGM localization";
            return;
          }
          if (request->data && preview_) {
            preview_.reset();
            ReportReset("CANCELLED");
          }
          hard_relocalization_ = request->data;
          response->success = true;
          response->message = request->data ?
              "HARD: next reset starts a local-only trajectory" :
              "SOFT: next reset starts regional map matching";
          LOG(INFO) << response->message;
        }));
    initial_pose_subscriber_ = this->create_subscription<
        geometry_msgs::msg::PoseWithCovarianceStamped>(
        kInitialPoseTopic, kLatestOnlyPublisherQueueSize,
        [this](const geometry_msgs::msg::PoseWithCovarianceStamped::
                   ConstSharedPtr msg) { HandleInitialPose(msg); });
    LOG(INFO) << "Pure location mode: subscribed to /" << kInitialPoseTopic
              << " for relocalization.";
  }

  // 配置了 last_pose_file 就周期性保存当前 map 系位姿 (建图/定位模式均可):
  // 供上层程序读取; 启动时的初始位姿由上层程序从 launch 参数
  // set_inital_pose_* 传入 (见 node_main), 这里只写不读
  if (!node_options_.last_pose_file.empty()) {
    save_last_pose_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(
            node_options_.last_pose_save_period_sec * 1000)),
        [this]() { SaveLastPose(); });
    LOG(INFO) << "Saving last pose every "
              << node_options_.last_pose_save_period_sec << "s to "
              << node_options_.last_pose_file;
  }
}

// 在析构时结束所有轨迹 (触发一次全局优化)
Node::~Node() { FinishAllTrajectories(); }

::rclcpp::Node::SharedPtr Node::node_handle() { return node_handle_; }

/**
 * @brief 获取对应id轨迹的 索引为submap_index 的submap
 *
 * ROS 2 的 service 回调没有 bool 返回值, 结果直接写在 response 上.
 */
void Node::HandleSubmapQuery(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Response>
        response) {
  (void)request_header;
  absl::MutexLock lock(&mutex_);
  map_builder_bridge_->HandleSubmapQuery(request, response);
}

/**
 * @brief 获取对应id的轨迹
 */
void Node::HandleTrajectoryQuery(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<
        ::cartographer_ros_msgs::srv::TrajectoryQuery::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::TrajectoryQuery::Response>
        response) {
  (void)request_header;
  absl::MutexLock lock(&mutex_);

  // 检查对应id的轨迹是否存在, 如果存在判断一下该id轨迹的状态
  response->status = TrajectoryStateToStatus(
      request->trajectory_id,
      {TrajectoryState::ACTIVE, TrajectoryState::FINISHED,
       TrajectoryState::FROZEN} /* valid states */);
  if (response->status.code != ::cartographer_ros_msgs::msg::StatusCode::OK) {
    LOG(ERROR) << "Can't query trajectory from pose graph: "
               << response->status.message;
    return;
  }
  // 获取轨迹
  map_builder_bridge_->HandleTrajectoryQuery(request, response);
}

/**
 * @brief 每0.3s发布一次submap list,
 * 这里的submap只有节点的id与当前submap的节点数, 并没有地图数据
 */
void Node::PublishSubmapList() {
  absl::MutexLock lock(&mutex_);
  submap_list_publisher_->publish(
      map_builder_bridge_->GetSubmapList(this->now()));
}

/**
 * @brief 新增一个位姿估计器
 *
 * @param[in] trajectory_id 轨迹id
 * @param[in] options 参数配置
 */
void Node::AddExtrapolator(const int trajectory_id,
                           const TrajectoryOptions& options) {
  constexpr double kExtrapolationEstimationTimeSec = 0.001;  // 1 ms

  // 新生成的轨迹的id 不应该在extrapolators_中
  CHECK(extrapolators_.count(trajectory_id) == 0);

  const double gravity_time_constant =
      options.trajectory_builder_options.trajectory_builder_2d_options()
          .imu_gravity_time_constant();

  // c++11: map::emplace() 用于通过在容器中插入新元素来扩展map容器
  // 元素是直接构建的（既不复制也不移动）.仅当键不存在时才进行插入
  // c++11: std::piecewise_construct 分次生成tuple的标志常量
  // 以1ms, 以及重力常数10, 作为参数构造PoseExtrapolator
  extrapolators_.emplace(
      std::piecewise_construct, std::forward_as_tuple(trajectory_id),
      std::forward_as_tuple(
          ::cartographer::common::FromSeconds(kExtrapolationEstimationTimeSec),
          gravity_time_constant));
}

/**
 * @brief 新生成一个传感器数据采样器
 *
 * @param[in] trajectory_id 轨迹id
 * @param[in] options 参数配置
 */
void Node::AddSensorSamplers(const int trajectory_id,
                             const TrajectoryOptions& options) {
  CHECK(sensor_samplers_.count(trajectory_id) == 0);
  sensor_samplers_.emplace(
      std::piecewise_construct, std::forward_as_tuple(trajectory_id),
      std::forward_as_tuple(
          options.rangefinder_sampling_ratio, options.odometry_sampling_ratio,
          options.fixed_frame_pose_sampling_ratio, options.imu_sampling_ratio,
          options.landmarks_sampling_ratio));
}

/**
 * @brief 每5e-3s发布一次tf与tracked_pose
 */
void Node::PublishLocalTrajectoryData() {
  absl::MutexLock lock(&mutex_);
  // 获取轨迹状态, 跳过 FROZEN 冻结轨迹 (LoadState 加载的地图轨迹):
  // 冻结轨迹也会发布 map->odom TF, 与活动定位轨迹的 TF 冲突,
  // 导致 tf 中 map->odom 在两个值间跳动, 表现为"重定位后位置飘"
  const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
  for (auto& entry : map_builder_bridge_->GetLocalTrajectoryData()) {
    // entry.first 是轨迹 id, entry.second 是 LocalTrajectoryData

    // 只发布 ACTIVE 轨迹的 TF, 跳过 FROZEN / FINISHED / DELETED:
    // 冻结地图轨迹和已结束轨迹也会发布 map->odom TF,
    // 与活动定位轨迹的 TF 冲突, 导致 tf 中 map->odom 在多个值间跳动,
    // 表现为"重定位后位置飘" (trajectory_query 证明 SLAM 位姿正确)
    const auto state_it = trajectory_states.find(entry.first);
    if (state_it == trajectory_states.end() ||
        state_it->second != TrajectoryState::ACTIVE) {
      continue;
    }

    // 获取对应轨迹id的trajectory_data
    // Change the publication snapshot only. TF, pose and matched cloud use
    // the same transform. Never feed a visual transition into the pose graph.
    if (entry.first == handoff_id_) {
      auto& data = entry.second;
      const auto stamp = data.local_slam_data->time;
      if (!handoff_start_) handoff_start_ = stamp;
      const double t = carto::common::ToSeconds(stamp - *handoff_start_) / .8;
      if (t >= 1.) {
        handoff_id_ = -1;
        if (!preview_) ReportReset("HANDOFF_COMPLETE");
      } else {
        const double u = std::max(0., t);
        const double remaining = 1. - u * u * (3. - 2. * u);
        data.local_to_map = data.local_to_map * carto::transform::Embed3D(
            carto::transform::Rigid2d(remaining * handoff_offset_.translation(),
                remaining * handoff_offset_.rotation().angle()));
      }
    }
    const auto& trajectory_data = entry.second;

    // 获取对应轨迹id的extrapolator
    auto& extrapolator = extrapolators_.at(entry.first);

    // We only publish a point cloud if it has changed. It is not needed at high
    // frequency, and republishing it would be computationally wasteful.
    if (trajectory_data.local_slam_data->time !=
        extrapolator.GetLastPoseTime()) {
      if (global_map_ && trajectory_data.trajectory_options.trajectory_builder_options
                             .trajectory_builder_2d_options().use_global_localization()) {
        ::std_msgs::msg::String state;
        state.data = map_builder_bridge_->sensor_bridge(entry.first)->TrackingState();
        tracking_state_publisher_->publish(state);
        if (match_scores_publisher_->get_subscription_count() > 0) {
          ::std_msgs::msg::String metrics;
          metrics.data = map_builder_bridge_->sensor_bridge(entry.first)->MatchDiagnostics();
          if (!metrics.data.empty()) {
            metrics.data.insert(1, "\"trajectory_id\":" + std::to_string(entry.first) + ",");
            match_scores_publisher_->publish(metrics);
          }
        }
      }
      // 有订阅才发布scan_matched_point_cloud
      // ROS 2: publisher 的订阅计数用 get_subscription_count()
      if (scan_matched_point_cloud_publisher_->get_subscription_count() > 0) {
        // TODO(gaschler): Consider using other message without time
        // information.
        carto::sensor::TimedPointCloud point_cloud;
        point_cloud.reserve(trajectory_data.local_slam_data->range_data_in_local
                                .returns.size());

        // 获取local_slam_data的点云数据, 填入到point_cloud中
        for (const cartographer::sensor::RangefinderPoint& point :
             trajectory_data.local_slam_data->range_data_in_local.returns) {
          // 这里的虽然使用的是带时间戳的点云结构, 但是数据点的时间全是0.f
          point_cloud.push_back(cartographer::sensor::ToTimedRangefinderPoint(
              point, 0.f /* time */));
        }

        // 先将点云转换成ROS的格式,再发布scan_matched_point_cloud点云
        scan_matched_point_cloud_publisher_->publish(ToPointCloud2Message(
            carto::common::ToUniversal(trajectory_data.local_slam_data->time),
            node_options_.map_frame,
            // 将雷达坐标系下的点云转换成地图坐标系下的点云
            carto::sensor::TransformTimedPointCloud(
                point_cloud, trajectory_data.local_to_map.cast<float>())));
      }  // end 发布scan_matched_point_cloud

      // 将当前的pose加入到extrapolator中, 更新extrapolator的时间与状态
      extrapolator.AddPose(trajectory_data.local_slam_data->time,
                           trajectory_data.local_slam_data->local_pose);
    }  // end if

    geometry_msgs::msg::TransformStamped stamped_transform;
    // If we do not publish a new point cloud, we still allow time of the
    // published poses to advance. If we already know a newer pose, we use its
    // time instead. Since tf knows how to interpolate, providing newer
    // information is better.

    // 使用较新的时间戳
    // ROS 2: 用 this->now() 取 ROS 时间 (与 sim time 一致), 再转成
    // cartographer 的 common::Time 做比较
    const ::cartographer::common::Time now =
        std::max(FromRos(this->now()), extrapolator.GetLastExtrapolatedTime());
    stamped_transform.header.stamp =
        node_options_.use_pose_extrapolator
            ? ToRos(now)
            : ToRos(trajectory_data.local_slam_data->time);

    // Suppress publishing if we already published a transform at this time.
    // Due to 2020-07 changes to geometry2, tf buffer will issue warnings for
    // repeated transforms with the same timestamp.
    if (last_published_tf_stamps_.count(entry.first) &&
        last_published_tf_stamps_[entry.first] ==
            stamped_transform.header.stamp)
      continue;

    // 保存当前的时间戳, 以防止对同一时间戳进行重复更新
    last_published_tf_stamps_[entry.first] = stamped_transform.header.stamp;

    const Rigid3d tracking_to_local_3d =
        node_options_.use_pose_extrapolator
            ? extrapolator.ExtrapolatePose(now)
            : trajectory_data.local_slam_data->local_pose;

    // 获取当前位姿在local坐标系下的坐标
    const Rigid3d tracking_to_local = [&] {
      // 是否将变换投影到平面上
      if (trajectory_data.trajectory_options.publish_frame_projected_to_2d) {
        return carto::transform::Embed3D(
            carto::transform::Project2D(tracking_to_local_3d));
      }
      return tracking_to_local_3d;
    }();

    // 求得当前位姿在map下的坐标
    const Rigid3d tracking_to_map =
        trajectory_data.local_to_map * tracking_to_local;

    // 根据lua配置文件发布tf
    if (trajectory_data.published_to_tracking != nullptr) {
      if (node_options_.publish_to_tf) {
        // 如果需要cartographer提供odom坐标系
        // 则发布 map_frame -> odom -> published_frame 的tf
        if (trajectory_data.trajectory_options.provide_odom_frame) {
          std::vector<geometry_msgs::msg::TransformStamped> stamped_transforms;

          // map_frame -> odom
          stamped_transform.header.frame_id = node_options_.map_frame;
          stamped_transform.child_frame_id =
              trajectory_data.trajectory_options.odom_frame;
          // 将local坐标系作为odom坐标系
          stamped_transform.transform =
              ToGeometryMsgTransform(trajectory_data.local_to_map);
          stamped_transforms.push_back(stamped_transform);

          // odom -> published_frame
          stamped_transform.header.frame_id =
              trajectory_data.trajectory_options.odom_frame;
          stamped_transform.child_frame_id =
              trajectory_data.trajectory_options.published_frame;
          // published_to_tracking 是局部坐标系下的位姿
          stamped_transform.transform = ToGeometryMsgTransform(
              tracking_to_local * (*trajectory_data.published_to_tracking));
          stamped_transforms.push_back(stamped_transform);

          // 发布 map_frame -> odom -> published_frame 的tf
          tf_broadcaster_->sendTransform(stamped_transforms);
        }
        // 不需要cartographer提供odom坐标系, 则发布 map_frame ->
        // published_frame 的tf
        else {
          stamped_transform.header.frame_id = node_options_.map_frame;
          stamped_transform.child_frame_id =
              trajectory_data.trajectory_options.published_frame;
          stamped_transform.transform = ToGeometryMsgTransform(
              tracking_to_map * (*trajectory_data.published_to_tracking));
          // 发布 map_frame -> published_frame 的tf
          tf_broadcaster_->sendTransform(stamped_transform);
        }
      }

      // publish_tracked_pose 默认为false, 默认不发布
      // 如果设置为true, 就发布一个在tracking_frame处的pose
      if (node_options_.publish_tracked_pose) {
        ::geometry_msgs::msg::PoseStamped pose_msg;
        pose_msg.header.frame_id = node_options_.map_frame;
        pose_msg.header.stamp = stamped_transform.header.stamp;
        pose_msg.pose = ToGeometryMsgPose(tracking_to_map);
        tracked_pose_publisher_->publish(pose_msg);
      }
    }
  }
}

// 每30e-3s发布一次轨迹路径点数据
void Node::PublishTrajectoryNodeList() {
  // 只有存在订阅者的时候才发布轨迹
  if (trajectory_node_list_publisher_->get_subscription_count() > 0) {
    absl::MutexLock lock(&mutex_);
    trajectory_node_list_publisher_->publish(
        map_builder_bridge_->GetTrajectoryNodeList(this->now()));
  }
}

// 每30e-3s发布一次landmark pose 数据
void Node::PublishLandmarkPosesList() {
  if (landmark_poses_list_publisher_->get_subscription_count() > 0) {
    absl::MutexLock lock(&mutex_);
    landmark_poses_list_publisher_->publish(
        map_builder_bridge_->GetLandmarkPosesList(this->now()));
  }
}

// 每0.5s发布一次约束数据
void Node::PublishConstraintList() {
  if (constraint_list_publisher_->get_subscription_count() > 0) {
    absl::MutexLock lock(&mutex_);
    constraint_list_publisher_->publish(
        map_builder_bridge_->GetConstraintList(this->now()));
  }
}

/**
 * @brief 根据配置文件, 确定所有需要的topic的名字的集合
 *
 * @param[in] options TrajectoryOptions的配置文件
 * @return std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>
 */
std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>
Node::ComputeExpectedSensorIds(const TrajectoryOptions& options) const {
  /*
    enum class SensorType {
      RANGE = 0,
      IMU,
      ODOMETRY,
      FIXED_FRAME_POSE,
      LANDMARK,
      LOCAL_SLAM_RESULT
    };

    struct SensorId {
      SensorType type;  // 传感器的种类
      std::string id;   // topic的名字
    };
  */

  using SensorId = cartographer::mapping::TrajectoryBuilderInterface::SensorId;
  using SensorType = SensorId::SensorType;
  std::set<SensorId> expected_topics;
  // Subscribe to all laser scan, multi echo laser scan, and point cloud topics.

  // 如果只有一个传感器, 那订阅的topic就是topic
  // 如果是多个传感器, 那订阅的topic就是topic_1,topic_2, 依次类推
  for (const std::string& topic :
       ComputeRepeatedTopicNames(kLaserScanTopic, options.num_laser_scans)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  for (const std::string& topic : ComputeRepeatedTopicNames(
           kMultiEchoLaserScanTopic, options.num_multi_echo_laser_scans)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  for (const std::string& topic :
       ComputeRepeatedTopicNames(kPointCloud2Topic, options.num_point_clouds)) {
    expected_topics.insert(SensorId{SensorType::RANGE, topic});
  }
  // 2D SLAM 可选使用 IMU。
  if (options.trajectory_builder_options.trajectory_builder_2d_options()
          .use_imu_data()) {
    expected_topics.insert(SensorId{SensorType::IMU, kImuTopic});
  }
  // Odometry is optional.
  // 里程计可有可无, topic的个数只能有一个
  if (options.use_odometry) {
    expected_topics.insert(SensorId{SensorType::ODOMETRY, kOdometryTopic});
  }
  // NavSatFix is optional.
  // gps可有可无, topic的个数只能有一个
  if (options.use_nav_sat) {
    expected_topics.insert(
        SensorId{SensorType::FIXED_FRAME_POSE, kNavSatFixTopic});
  }
  // Landmark is optional.
  // Landmark可有可无, topic的个数只能有一个
  if (options.use_landmarks) {
    expected_topics.insert(SensorId{SensorType::LANDMARK, kLandmarkTopic});
  }
  // 返回传感器的topic名字
  return expected_topics;
}

/**
 * @brief 添加一个新的轨迹
 *
 * @param[in] options 轨迹的参数配置
 * @return int 新生成的轨迹的id
 */
int Node::AddTrajectory(const TrajectoryOptions& options) {
  const std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>
      expected_sensor_ids = ComputeExpectedSensorIds(options);

  // 调用map_builder_bridge的AddTrajectory, 添加一个轨迹
  const int trajectory_id =
      map_builder_bridge_->AddTrajectory(expected_sensor_ids, options);

  // 新增一个位姿估计器
  AddExtrapolator(trajectory_id, options);

  // 新生成一个传感器数据采样器
  AddSensorSamplers(trajectory_id, options);

  // 订阅话题与注册回调函数
  LaunchSubscribers(options, trajectory_id);

  // 创建了一个3s执行一次的定时器; ROS 1 用 oneshot=true 只执行一次,
  // ROS 2 Foxy 的 create_wall_timer 没有 oneshot 参数.
  // 这里用一个外层 shared_ptr 持有定时器句柄, 回调里先 cancel 自己再执行
  // 检查, 语义与 ROS 1 的 oneshot 完全等价 (每条轨迹只检查一次, 不会周期性
  // 反复刷 "话题不存在" 的警告日志).
  auto topic_mismatch_timer_holder =
      std::make_shared<::rclcpp::TimerBase::SharedPtr>();
  *topic_mismatch_timer_holder = this->create_wall_timer(
      std::chrono::milliseconds(
          static_cast<int>(kTopicMismatchCheckDelaySec * 1000)),
      [this, topic_mismatch_timer_holder]() {
        (*topic_mismatch_timer_holder)->cancel();
        MaybeWarnAboutTopicMismatch();
      });
  topic_mismatch_timers_.push_back(*topic_mismatch_timer_holder);

  // 将topic名字保存下来,用于之后的新建轨迹时检查topic名字是否重复
  for (const auto& sensor_id : expected_sensor_ids) {
    subscribed_topics_.insert(sensor_id.id);
  }

  return trajectory_id;
}

/**
 * @brief 订阅话题与注册回调函数
 *
 * @param[in] options 配置参数
 * @param[in] trajectory_id 轨迹id
 */
void Node::LaunchSubscribers(const TrajectoryOptions& options,
                             const int trajectory_id) {
  // laser_scan 的订阅与注册回调函数, 多个laser_scan 的topic 共用同一个回调函数
  for (const std::string& topic :
       ComputeRepeatedTopicNames(kLaserScanTopic, options.num_laser_scans)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::LaserScan>(
             &Node::HandleLaserScanMessage, trajectory_id, topic, node_handle_,
             this),
         topic});
  }

  // multi_echo_laser_scans的订阅与注册回调函数
  for (const std::string& topic : ComputeRepeatedTopicNames(
           kMultiEchoLaserScanTopic, options.num_multi_echo_laser_scans)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::MultiEchoLaserScan>(
             &Node::HandleMultiEchoLaserScanMessage, trajectory_id, topic,
             node_handle_, this),
         topic});
  }

  // point_clouds 的订阅与注册回调函数
  for (const std::string& topic :
       ComputeRepeatedTopicNames(kPointCloud2Topic, options.num_point_clouds)) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::PointCloud2>(
             &Node::HandlePointCloud2Message, trajectory_id, topic,
             node_handle_, this),
         topic});
  }

  // imu 的订阅与注册回调函数,只有一个imu的topic
  if (options.trajectory_builder_options.trajectory_builder_2d_options()
          .use_imu_data()) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::Imu>(&Node::HandleImuMessage,
                                                     trajectory_id, kImuTopic,
                                                     node_handle_, this),
         kImuTopic});
  }

  // odometry 的订阅与注册回调函数,只有一个odometry的topic
  if (options.use_odometry) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<nav_msgs::msg::Odometry>(
             &Node::HandleOdometryMessage, trajectory_id, kOdometryTopic,
             node_handle_, this),
         kOdometryTopic});
  }

  // gps 的订阅与注册回调函数,只有一个gps的topic
  if (options.use_nav_sat) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<sensor_msgs::msg::NavSatFix>(
             &Node::HandleNavSatFixMessage, trajectory_id, kNavSatFixTopic,
             node_handle_, this),
         kNavSatFixTopic});
  }

  // landmarks 的订阅与注册回调函数,只有一个landmarks的topic
  if (options.use_landmarks) {
    subscribers_[trajectory_id].push_back(
        {SubscribeWithHandler<cartographer_ros_msgs::msg::LandmarkList>(
             &Node::HandleLandmarkMessage, trajectory_id, kLandmarkTopic,
             node_handle_, this),
         kLandmarkTopic});
  }
}

// 检查 TrajectoryOptions 是否包含 2D 轨迹配置。
bool Node::ValidateTrajectoryOptions(const TrajectoryOptions& options) {
  return options.trajectory_builder_options.has_trajectory_builder_2d_options();
}

// 检查topic名字是否被其他轨迹使用
bool Node::ValidateTopicNames(const TrajectoryOptions& options) {
  for (const auto& sensor_id : ComputeExpectedSensorIds(options)) {
    const std::string& topic = sensor_id.id;
    // 如果topic能够在subscribed_topics_中找到, 证明这个topic名字被之前的轨迹使用了
    if (subscribed_topics_.count(topic) > 0) {
      LOG(ERROR) << "Topic name [" << topic << "] is already used.";
      return false;
    }
  }
  return true;
}

/**
 * @brief 检查对应id的轨迹是否存在, 如果存在则判断这个轨迹的状态
 *
 * @param[in] trajectory_id 轨迹的id
 * @param[in] valid_states 状态的列表
 * @return cartographer_ros_msgs::msg::StatusResponse
 */
cartographer_ros_msgs::msg::StatusResponse Node::TrajectoryStateToStatus(
    const int trajectory_id, const std::set<TrajectoryState>& valid_states) {
  const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
  cartographer_ros_msgs::msg::StatusResponse status_response;

  const auto it = trajectory_states.find(trajectory_id);
  // 如果没有找到对应id的轨迹, 返回NOT_FOUND
  if (it == trajectory_states.end()) {
    status_response.message =
        absl::StrCat("Trajectory ", trajectory_id, " doesn't exist.");
    status_response.code = ::cartographer_ros_msgs::msg::StatusCode::NOT_FOUND;
    return status_response;
  }

  status_response.message =
      absl::StrCat("Trajectory ", trajectory_id, " is in '",
                   TrajectoryStateToString(it->second), "' state.");
  // 轨迹的状态如果在列表中, 返回OK, 否则返回 INVALID_ARGUMENT
  status_response.code =
      valid_states.count(it->second)
          ? ::cartographer_ros_msgs::msg::StatusCode::OK
          : ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
  return status_response;
}

/**
 * @brief 结束指定id的轨迹
 *
 * @param[in] trajectory_id 要结束的轨迹的id
 * @return cartographer_ros_msgs::msg::StatusResponse
 */
cartographer_ros_msgs::msg::StatusResponse Node::FinishTrajectoryUnderLock(
    const int trajectory_id) {
  cartographer_ros_msgs::msg::StatusResponse status_response;
  // Step: 1 检查 trajectory_id 是否在 正在结束的轨迹集合中
  if (trajectories_scheduled_for_finish_.count(trajectory_id)) {
    status_response.message = absl::StrCat("Trajectory ", trajectory_id,
                                           " already pending to finish.");
    status_response.code = ::cartographer_ros_msgs::msg::StatusCode::OK;
    LOG(INFO) << status_response.message;
    return status_response;
  }

  // First, check if we can actually finish the trajectory.
  // Step: 2 检查这个轨迹是否存在, 如果存在则检查这个轨迹是否是ACTIVE状态
  status_response = TrajectoryStateToStatus(
      trajectory_id, {TrajectoryState::ACTIVE} /* valid states */);
  // 如果不是OK状态就返回ERROR
  if (status_response.code != ::cartographer_ros_msgs::msg::StatusCode::OK) {
    LOG(ERROR) << "Can't finish trajectory: " << status_response.message;
    return status_response;
  }

  // Shutdown the subscribers of this trajectory.
  // A valid case with no subscribers is e.g. if we just visualize states.
  // Step: 3 如果这个轨迹存在subscribers, 则先关闭subscriber
  // ROS 2: SubscriptionBase 没有 shutdown(), 直接 reset() 释放订阅
  // (shared_ptr 计数归零时 ROS 2 会自动销毁订阅并取消回调)
  if (subscribers_.count(trajectory_id)) {
    for (auto& entry : subscribers_[trajectory_id]) {
      entry.subscriber.reset();
      subscribed_topics_.erase(entry.topic);
      LOG(INFO) << "Shutdown the subscriber of [" << entry.topic << "]";
    }
    // 在subscribers_中将这条轨迹的信息删除
    CHECK_EQ(subscribers_.erase(trajectory_id), 1);
  }

  // Step: 4 调用cartographer中的map_builder的FinishTrajectory()进行轨迹的结束
  map_builder_bridge_->FinishTrajectory(trajectory_id);
  // 将这个轨迹id放进正在结束的轨迹集合中
  trajectories_scheduled_for_finish_.emplace(trajectory_id);
  status_response.message =
      absl::StrCat("Finished trajectory ", trajectory_id, ".");
  status_response.code = ::cartographer_ros_msgs::msg::StatusCode::OK;
  return status_response;
}

/**
 * @brief 通过服务来开始一条新的轨迹
 *
 * @param[in] request
 * 配置文件的目录与名字, 是否使用初始位姿, 初始位姿以及其是相对于哪条轨迹的id
 * @param[out] response 返回轨迹的状态与id
 */
void Node::HandleStartTrajectory(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<
        ::cartographer_ros_msgs::srv::StartTrajectory::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::StartTrajectory::Response>
        response) {
  (void)request_header;
  TrajectoryOptions trajectory_options;
  // 获取配置文件内容
  std::tie(std::ignore, trajectory_options) = LoadOptions(
      request->configuration_directory, request->configuration_basename);

  absl::optional<::cartographer::transform::Rigid3d> global_initial_pose;
  // 如果给定了一个初始位姿
  if (request->use_initial_pose) {
    const auto pose = ToRigid3d(request->initial_pose);
    if (!pose.IsValid() || !pose.translation().allFinite()) {
      response->status.message =
          "Invalid pose argument. Orientation quaternion must be normalized.";
      LOG(ERROR) << response->status.message;
      response->status.code =
          ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
      return;
    }

    // Check if the requested trajectory for the relative initial pose exists.
    // 检查 initial_pose 对应的轨迹id是否存在
    response->status = TrajectoryStateToStatus(
        request->relative_to_trajectory_id,
        {TrajectoryState::ACTIVE, TrajectoryState::FROZEN,
         TrajectoryState::FINISHED} /* valid states */);
    if (response->status.code !=
        ::cartographer_ros_msgs::msg::StatusCode::OK) {
      LOG(ERROR) << "Can't start a trajectory with initial pose: "
                 << response->status.message;
      return;
    }

    // StartTrajectory.initial_pose 是相对于 relative_to_trajectory_id 在
    // ROS time zero 时刻的位姿，而不是 map 系绝对位姿。先解析为绝对 map
    // 位姿供全局定位器使用；proto 中仍保存服务定义要求的相对位姿。
    const auto base_pose_at_zero = map_builder_bridge_->GetInterpolatedGlobalPose(
        request->relative_to_trajectory_id,
        ::cartographer_ros::FromRos(::builtin_interfaces::msg::Time()));
    if (!base_pose_at_zero.has_value()) {
      response->status.message =
          "The relative trajectory has no pose nodes to initialize from.";
      LOG(ERROR) << response->status.message;
      response->status.code =
          ::cartographer_ros_msgs::msg::StatusCode::FAILED_PRECONDITION;
      return;
    }
    global_initial_pose = *base_pose_at_zero * pose;

    ::cartographer::mapping::proto::InitialTrajectoryPose
        initial_trajectory_pose;
    initial_trajectory_pose.set_to_trajectory_id(
        request->relative_to_trajectory_id);
    // 将pose转成proto格式,放进initial_trajectory_pose
    *initial_trajectory_pose.mutable_relative_pose() =
        cartographer::transform::ToProto(pose);
    // ROS 2: 不再有 ros::Time(0), 用默认构造的 builtin_interfaces::msg::Time
    // (全 0) 表达 "时间 0", 语义与 ROS 1 一致
    initial_trajectory_pose.set_timestamp(cartographer::common::ToUniversal(
        ::cartographer_ros::FromRos(::builtin_interfaces::msg::Time())));

    // 将初始位姿信息加入到trajectory_options中
    *trajectory_options.trajectory_builder_options
         .mutable_initial_trajectory_pose() = initial_trajectory_pose;
  }

  // Check the service path too: hard trajectories need a fixed reference.
  if (hard_relocalization_ &&
      (!global_initial_pose || !map_trajectory_id_ ||
       request->relative_to_trajectory_id != *map_trajectory_id_ ||
       !trajectory_options.trajectory_builder_options.trajectory_builder_2d_options()
            .use_global_localization())) {
    response->status.message = "Hard mode requires an initial pose relative to the frozen map and localization options.";
    response->status.code = ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
    return;
  }
  if (!ValidateTrajectoryOptions(trajectory_options)) {
    response->status.message = "Invalid trajectory options.";
    LOG(ERROR) << response->status.message;
    response->status.code =
        ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
  }
  // 检查topic名字是否被其他轨迹使用
  else if (!ValidateTopicNames(trajectory_options)) {
    response->status.message = "Topics are already used by another trajectory.";
    LOG(ERROR) << response->status.message;
    response->status.code =
        ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
  }
  // 检查通过, 添加一个新的轨迹
  else {
    response->status.message = "Success.";
    response->trajectory_id = AddTrajectory(trajectory_options);
    response->status.code = ::cartographer_ros_msgs::msg::StatusCode::OK;

    // 给新轨迹注入全局栅格地图, 启用全局定位
    // (每帧点云在全局地图上匹配打分, 分数高用全局定位, 低用局部定位)
    //
    // 注意 (ROS 2 适配补的一处 ROS 1 遗漏):
    // node_main 启动时调 SetGlobalMapForAllTrajectories 只会注入**当时已存在**
    // 的轨迹, AddTrajectory 本身也不注入; 内置的 /initialpose 重定位路径
    // (HandleInitialPose) 有单独的注入代码, 而这条 start_trajectory **服务**
    // 路径 (独立 relocalizer 节点走的就是这里) ROS 1 原版**漏了**注入。
    // 结果是: launch 传了 -global_map_pgm, 地图加载成功, 但 relocalizer 建出来
    // 的轨迹拿不到它, 全局定位静默失效 (实测 SRC 恒为 LOCAL, global_score=0),
    // 与 node_main 里 "重定位新轨迹也会自动注入" 的注释不符。
    // 这里补上, 使两条重定位路径行为一致。
    if (hard_relocalization_ && global_initial_pose) {
      map_builder_bridge_->sensor_bridge(response->trajectory_id)->EnableLocalOnly();
    } else if (global_map_ != nullptr) {
      map_builder_bridge_->SetGlobalMap(response->trajectory_id, global_map_);
    }
    if (global_initial_pose.has_value()) {
      map_builder_bridge_->SetPose(
          response->trajectory_id,
          ::cartographer::transform::Rigid3d::Identity(),
          *global_initial_pose);
      LOG(INFO) << "Initialized trajectory " << response->trajectory_id
                << " at map pose " << *global_initial_pose;
    }
  }
}

// 使用默认topic名字开始一条轨迹,也就是开始slam
void Node::StartTrajectoryWithDefaultTopics(
    TrajectoryOptions options, absl::optional<Rigid3d> target) {
  absl::MutexLock lock(&mutex_);
  if (target) {
    if (!target->IsValid() || !target->translation().allFinite()) {
      throw std::invalid_argument("Invalid map-frame startup pose");
    }
    if (!map_trajectory_id_) {
      throw std::runtime_error("No usable map trajectory for startup pose");
    }
    const auto time = FromRos(::builtin_interfaces::msg::Time());
    const auto base = map_builder_bridge_->GetInterpolatedGlobalPose(
        *map_trajectory_id_, time);
    if (!base) throw std::runtime_error("Map trajectory has no pose nodes");
    auto* initial = options.trajectory_builder_options.mutable_initial_trajectory_pose();
    initial->set_to_trajectory_id(*map_trajectory_id_);
    initial->set_timestamp(carto::common::ToUniversal(time));
    *initial->mutable_relative_pose() =
        carto::transform::ToProto(carto::common::RelativePose(*base, *target));
  }
  CHECK(ValidateTrajectoryOptions(options));
  const int id = AddTrajectory(options);
  if (global_map_) map_builder_bridge_->SetGlobalMap(id, global_map_);
  if (target) map_builder_bridge_->SetPose(id, Rigid3d::Identity(), *target);
  LOG(INFO) << "Startup active trajectory=" << id
            << " reference=" << map_trajectory_id_.value_or(-1);
}

// 缓存启动时的轨迹配置, 重定位时复用 (避免重新 LoadOptions)
void Node::SetTrajectoryOptions(const TrajectoryOptions& options) {
  trajectory_options_ = options;
}

// 给指定轨迹设置全局栅格地图 (由 PGM 转换加载),
// 转发给 map_builder_bridge -> map_builder -> trajectory builder
void Node::SetGlobalMap(
    const int trajectory_id,
    std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
        global_map) {
  if (global_map == nullptr) {
    LOG(WARNING) << "SetGlobalMap: received a null global map.";
    return;
  }
  map_builder_bridge_->SetGlobalMap(trajectory_id, global_map);
}

// 保存全局栅格地图并注入当前所有活动轨迹
void Node::SetGlobalMapForAllTrajectories(
    std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
        global_map) {
  if (global_map == nullptr) {
    LOG(WARNING) << "SetGlobalMapForAllTrajectories: received a null global "
                    "map.";
    return;
  }
  global_map_ = global_map;
  absl::MutexLock lock(&mutex_);
  const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
  for (const auto& entry : trajectory_states) {
    if (entry.second ==
        ::cartographer::mapping::PoseGraphInterface::TrajectoryState::ACTIVE) {
      map_builder_bridge_->SetGlobalMap(entry.first, global_map_);
    }
  }
}

/**
 * @brief 纯定位模式下, 收到 /initialpose 时进行重定位
 *
 * 先校验 map 系位姿与地图轨迹，再替换活动轨迹。
 * 以同一时刻的地图轨迹插值位姿为基准计算相对变换。
 *
 * @param[in] msg /initialpose 消息 (geometry_msgs/PoseWithCovarianceStamped)
 */
void Node::HandleInitialPose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg) {
  const auto pose = ToRigid3d(msg->pose.pose);
  if (msg->header.frame_id != node_options_.map_frame ||
      !pose.IsValid() || !pose.translation().allFinite()) {
    LOG(ERROR) << "Ignoring invalid /initialpose; expected finite pose in "
               << node_options_.map_frame << ", got frame " << msg->header.frame_id;
    return;
  }
  LOG(INFO) << "Received /initialpose at (" << msg->pose.pose.position.x << ", "
            << msg->pose.pose.position.y << ", " << msg->pose.pose.position.z
            << ")";

  preview_.reset();
  if (hard_relocalization_) {
    CommitReset(pose, pose);
    return;
  }
  const auto& options = trajectory_options_.trajectory_builder_options
                            .trajectory_builder_2d_options();
  if (!global_map_ || !options.use_global_localization() || !map_trajectory_id_) {
    ReportReset("NO_REFERENCE");
    return;
  }
  preview_id_ = -1;
  preview_stamp_.reset();
  preview_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  preview_ = std::make_shared<Preview>(options, global_map_,
      carto::transform::Embed3D(carto::transform::Project2D(pose)));
  ReportReset("SEARCHING");
}

void Node::ReportReset(const std::string& status) {
  ::std_msgs::msg::String msg;
  msg.data = status;
  reset_status_->publish(msg);
  LOG(INFO) << "Relocalization: " << status;
}

void Node::PollSoftPose() {
  // Default mutually exclusive ROS callbacks own request state. The worker
  // captures only an isolated matcher and a read-only scan snapshot.
  if (preview_ && std::chrono::steady_clock::now() >= preview_deadline_) {
    preview_.reset();
    ReportReset("TIMEOUT");
  }
  PoseResult result;
  if (preview_result_.valid()) {
    if (preview_result_.wait_for(std::chrono::seconds(0)) !=
        std::future_status::ready) return;
    auto owner = std::move(running_preview_);
    try {
      auto value = preview_result_.get();
      if (owner == preview_) result = value;
    } catch (const std::exception& error) {
      LOG(ERROR) << error.what();
      if (owner == preview_) {
        preview_.reset();
        ReportReset("SEARCH_FAILED");
      }
    }
  }
  if (!preview_) return;
  std::shared_ptr<const MapBuilderBridge::LocalTrajectoryData::LocalSlamData> scan;
  Rigid3d old_pose = Rigid3d::Identity();
  {
    absl::MutexLock lock(&mutex_);
    const auto states = map_builder_bridge_->GetTrajectoryStates();
    for (const auto& entry : map_builder_bridge_->GetLocalTrajectoryData()) {
      const auto state = states.find(entry.first);
      if (state == states.end() || state->second != TrajectoryState::ACTIVE) continue;
      if (scan || (preview_id_ >= 0 && preview_id_ != entry.first)) {
        preview_.reset();
        ReportReset("TRAJECTORY_CHANGED");
        return;
      }
      preview_id_ = entry.first;
      scan = entry.second.local_slam_data;
      old_pose = entry.second.local_to_map * scan->local_pose;
    }
  }
  if (!scan) return;
  const double age = carto::common::ToSeconds(FromRos(this->now()) - scan->time);
  if (age < -.1 || age > .5 || (preview_stamp_ &&
      carto::common::ToSeconds(scan->time - *preview_stamp_) > .5)) {
    if (result || preview_stamp_) {
      preview_.reset();
      ReportReset("STALE_SCAN");
    }
    return;
  }
  if (preview_stamp_ && scan->time < *preview_stamp_) {
    preview_.reset();
    ReportReset("STALE_SCAN");
    return;
  }
  if (result) {
    preview_.reset();
    const auto target = *result * carto::transform::Embed3D(
        carto::transform::Project2D(scan->local_pose));
    if (target.IsValid() && target.translation().allFinite())
      CommitReset(target, old_pose);
    else ReportReset("INVALID_TARGET");
    return;
  }
  if (preview_stamp_ && scan->time <= *preview_stamp_) return;
  preview_stamp_ = scan->time;
  running_preview_ = preview_;
  try {
    preview_result_ = std::async(std::launch::async, [search = preview_, scan]() {
      return search->Observe(scan->time, scan->local_pose, scan->range_data_in_local);
    });
  } catch (const std::exception& error) {
    LOG(ERROR) << error.what();
    running_preview_.reset();
    preview_.reset();
    ReportReset("SEARCH_FAILED");
  }
}

void Node::CommitReset(const Rigid3d& pose, const Rigid3d& old_pose) {
  if (!ValidateTrajectoryOptions(trajectory_options_)) {
    ReportReset("INVALID_OPTIONS");
    return;
  }
  // Step: 0 删除所有已结束的轨迹 (上一轮残留 + 本轮即将 Finish 的),
  // 只保留 FROZEN 基准轨迹 (全局地图) 和本轮新建的活动轨迹.
  // 时序 (防崩溃, 实测快速多次重定位零崩溃):
  //   1. RunFinalOptimization: 同步等旧轨迹所有后台计算完成 (排空 work item)
  //   2. DeleteTrajectory: 标记 SCHEDULED -> 后台置 WAIT -> HandleWorkQueue
  //      里 TrimSubmap 清理 (不在删除后立即优化, 删除中途优化会遍历被删
  //      数据 -> map::at 崩溃)
  //   3. ComputeConstraint 已加保护: 跳过已删/删除中轨迹的约束计算,
  //      新轨迹 AddNode 不会引用已删 submap
  {
    std::vector<int> finished_trajectory_ids;
    {
      absl::MutexLock lock(&mutex_);
      const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
      for (const auto& entry : trajectory_states) {
        if (entry.second == TrajectoryState::FINISHED &&
            (!map_trajectory_id_.has_value() ||
             entry.first != *map_trajectory_id_)) {
          finished_trajectory_ids.push_back(entry.first);
        }
      }
    }
    if (!finished_trajectory_ids.empty()) {
      map_builder_bridge_->RunFinalOptimization();
      for (const int trajectory_id : finished_trajectory_ids) {
        map_builder_bridge_->DeleteTrajectory(trajectory_id);
        LOG(INFO) << "Deleted previous trajectory " << trajectory_id;
      }
    }
  }

  // Step: 1 短锁获取轨迹状态, 找到 FROZEN 的全局地图轨迹作为基准
  int relative_to_trajectory_id = -1;
  {
    absl::MutexLock lock(&mutex_);
    const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
    // LoadState 已经记录了 pbstream 原始轨迹 0 的重映射结果，优先使用它。
    if (map_trajectory_id_.has_value()) {
      const auto map_trajectory = trajectory_states.find(*map_trajectory_id_);
      if (map_trajectory != trajectory_states.end() &&
          map_trajectory->second != TrajectoryState::DELETED) {
        relative_to_trajectory_id = map_trajectory->first;
      }
    }
    if (relative_to_trajectory_id < 0) {
      for (const auto& entry : trajectory_states) {
        if (entry.second == TrajectoryState::FROZEN) {
          relative_to_trajectory_id = entry.first;
          break;
        }
      }
    }
    // No active trajectory fallback: the reference must survive the reset.
  }  // 释放 mutex_, 避免与后台线程(持 pose_graph 锁)互相等待造成死锁

  if (relative_to_trajectory_id < 0) {
    LOG(ERROR) << "No trajectory to relocalize relative to.";
    ReportReset("RESET_FAILED");
    return;
  }
  LOG(INFO) << "Relocalizing relative to trajectory "
            << relative_to_trajectory_id;

  // 在冻结现有轨迹之前完成位姿校验和基准轨迹节点检查。若基准轨迹没有
  // 位姿节点, 不能把 Identity 当 map pose；此时直接拒绝本次重定位, 保持
  // 现有活动轨迹继续运行。
  const ::cartographer::common::Time initial_pose_time =
      ::cartographer_ros::FromRos(this->now());
  const auto base_pose_at_time =
      map_builder_bridge_->GetInterpolatedGlobalPose(relative_to_trajectory_id,
                                                     initial_pose_time);
  if (!base_pose_at_time.has_value()) {
    LOG(ERROR) << "Trajectory " << relative_to_trajectory_id
               << " has no pose nodes; refusing unsafe relocalization.";
    ReportReset("RESET_FAILED");
    return;
  }

  if (hard_relocalization_) {
    ::std_msgs::msg::String state;
    state.data = "HARD_INITIALIZING";
    tracking_state_publisher_->publish(state);
  }
  // Step: 2 结束当前活动轨迹 (停止它接收传感器数据, 释放话题),
  // 并立即删除 (本轮 Finish 的旧轨迹不留).
  {
    std::vector<int> finished_now;
    {
      absl::MutexLock lock(&mutex_);
      const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
      for (const auto& entry : trajectory_states) {
        if (entry.second == TrajectoryState::ACTIVE &&
            entry.first != relative_to_trajectory_id) {
          const auto status = FinishTrajectoryUnderLock(entry.first);
          if (status.code != ::cartographer_ros_msgs::msg::StatusCode::OK) {
            LOG(ERROR) << "Failed to finish trajectory " << entry.first << ": "
                       << status.message;
            ReportReset("FINISH_FAILED");
            return;
          }
          LOG(INFO) << "Finished previous trajectory " << entry.first;
          finished_now.push_back(entry.first);
        }
      }
    }  // 释放 mutex_ (RunFinalOptimization 等后台计算, 持锁会死锁)
    if (!finished_now.empty()) {
      // 排空本轮 Finish 轨迹的后台计算后删除 (与 Step 0 同机制)
      map_builder_bridge_->RunFinalOptimization();
      for (const int trajectory_id : finished_now) {
        map_builder_bridge_->DeleteTrajectory(trajectory_id);
        LOG(INFO) << "Deleted previous trajectory " << trajectory_id;
      }
    }
  }

  // Step: 3 构造新轨迹的配置: 复用启动时缓存的配置 (不重新 LoadOptions,
  // 避免持锁期间读取配置文件), 并设置初始位姿
  TrajectoryOptions trajectory_options = trajectory_options_;

  // 关键修正: 把 map 系 /initialpose 转换为基准轨迹 local frame 的 relative_pose
  // 新轨迹初始 global pose = 基准轨迹在time的插值global pose * relative_pose
  // 所以 relative_pose = 基准在time的global pose.inverse() * map_pose
  // (不能用 GetLocalToGlobalTransform: 那是最后一个子图的变换, 不是time时刻的;
  //  用了会导致起点叠加双重偏移, 实测位置飘到错误处)
  // 时间戳必须用 sim 时间 (this->now()):
  // /initialpose 的 msg->header.stamp 可能不是 sim 时间 (rostopic pub 的
  // now 是墙钟), 导致插值取到轨迹0最后一个节点, relative_pose 错误
  const auto relative_pose = carto::common::RelativePose(*base_pose_at_time, pose);
  LOG(INFO) << "base_pose_at_time: " << *base_pose_at_time
            << ", relative_pose: " << relative_pose;

  cartographer::mapping::proto::InitialTrajectoryPose initial_trajectory_pose;
  initial_trajectory_pose.set_to_trajectory_id(relative_to_trajectory_id);
  *initial_trajectory_pose.mutable_relative_pose() =
      cartographer::transform::ToProto(relative_pose);
  initial_trajectory_pose.set_timestamp(
      cartographer::common::ToUniversal(initial_pose_time));
  *trajectory_options.trajectory_builder_options
       .mutable_initial_trajectory_pose() = initial_trajectory_pose;

  // Step: 4 校验并添加新轨迹
  if (!ValidateTrajectoryOptions(trajectory_options)) {
    LOG(ERROR) << "Invalid trajectory options for relocalization.";
    ReportReset("RESET_FAILED");
    return;
  }
  if (!ValidateTopicNames(trajectory_options)) {
    LOG(ERROR) << "Topics are already used by another trajectory.";
    ReportReset("RESET_FAILED");
    return;
  }
  const int new_trajectory_id = AddTrajectory(trajectory_options);
  // SetPose: 新轨迹的 local frame 起点就是第一个 submap 原点,
  // initial_trajectory_pose 已把 submap global pose 放在用户指定位置,
  // 所以 SetPose 传 Identity (local 原点), 让第一帧匹配从 submap 原点起步,
  // 防止 extrapolator 预测漂移把第一帧带偏.
  // relocation_global_target: 用户点击位置的 map 系绝对位姿,
  // 搜索中心从此处按局部预测的运动量更新
  // 给新轨迹注入全局栅格地图, 启用全局定位
  // (每帧点云在全局地图上匹配打分, 分数高用全局定位, 低用局部定位)
  if (hard_relocalization_) {
    map_builder_bridge_->sensor_bridge(new_trajectory_id)->EnableLocalOnly();
  } else if (global_map_ != nullptr) {
    map_builder_bridge_->SetGlobalMap(new_trajectory_id, global_map_);
  }
  // SetGlobalMap 必须先于 SetPose: SetGlobalMap 会重置全局定位状态，若顺序
  // 反过来会清掉刚写入的初始搜索中心。
  map_builder_bridge_->SetPose(
      new_trajectory_id, ::cartographer::transform::Rigid3d::Identity(), pose);
  // PublishLocalTrajectoryData initializes the TF extrapolator from the
  // first SLAM result. A delayed scan may predate the reset callback.
  handoff_id_ = -1;
  handoff_start_.reset();
  handoff_offset_ = carto::transform::Project2D(pose).inverse() *
                    carto::transform::Project2D(old_pose);
  // Do not interpolate through walls on a deliberate cross-map reset.
  if (!hard_relocalization_ && handoff_offset_.translation().norm() <= .35 &&
      std::abs(handoff_offset_.rotation().angle()) <= .52) {
    handoff_id_ = new_trajectory_id;
    ReportReset("BLENDING");
  } else {
    ReportReset(hard_relocalization_ ? "HARD_RESET" : "DIRECT_RESET");
  }
  LOG(INFO) << "reference=" << relative_to_trajectory_id
            << " active=" << new_trajectory_id << " map pose " << pose;
}

// 周期性保存当前 map 系位姿到 last_pose_file, 供下次开机恢复位置.
// 位姿取"活动轨迹当前 local_to_map * tracking_to_local" (与 tracked_pose
// 发布同源), 只保存最近一次成功的活动轨迹位姿
void Node::SaveLastPose() {
  // 遍历活动轨迹, 取最新位姿
  for (const auto& entry : map_builder_bridge_->GetLocalTrajectoryData()) {
    const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
    const auto state_it = trajectory_states.find(entry.first);
    if (state_it == trajectory_states.end() ||
        state_it->second != TrajectoryState::ACTIVE) {
      continue;
    }
    const auto& trajectory_data = entry.second;
    const auto& slam = *trajectory_data.local_slam_data;
    Rigid3d tracking_to_local = slam.local_pose;
    if (global_map_ && trajectory_data.trajectory_options.trajectory_builder_options
                           .trajectory_builder_2d_options().use_global_localization()) {
      // Never turn an unverified prediction into the next startup seed.
      if (!slam.last_inserted_pose) continue;
      const double age = carto::common::ToSeconds(
          FromRos(this->now()) - slam.last_insertion_time);
      if (age < 0. || age > 3.) continue;
      tracking_to_local = *slam.last_inserted_pose;
    }
    if (trajectory_data.trajectory_options.publish_frame_projected_to_2d) {
      tracking_to_local = carto::transform::Embed3D(
          carto::transform::Project2D(tracking_to_local));
    }
    const Rigid3d tracking_to_map =
        trajectory_data.local_to_map * tracking_to_local;

    // 写文件: x y z qx qy qz qw
    const auto temporary = node_options_.last_pose_file + ".tmp";
    std::ofstream ofs(temporary, std::ios::trunc);
    if (!ofs.is_open()) {
      LOG(WARNING) << "SaveLastPose: cannot open "
                   << node_options_.last_pose_file;
      return;
    }
    const Eigen::Quaterniond q(tracking_to_map.rotation());
    ofs << std::setprecision(9) << tracking_to_map.translation().x() << " "
        << tracking_to_map.translation().y() << " "
        << tracking_to_map.translation().z() << " " << q.x() << " " << q.y()
        << " " << q.z() << " " << q.w();
    ofs.close();
    if (!ofs || std::rename(temporary.c_str(), node_options_.last_pose_file.c_str()) != 0) {
      LOG(ERROR) << "Failed to save pose to " << node_options_.last_pose_file;
      std::remove(temporary.c_str());
    }
    return;  // 只保存第一条活动轨迹
  }
}

// 获取指定轨迹在指定时间的插值 global pose (map 系), 转发给 bridge
absl::optional<::cartographer::transform::Rigid3d>
Node::GetInterpolatedGlobalPose(const int trajectory_id,
                                const ::cartographer::common::Time time) {
  return map_builder_bridge_->GetInterpolatedGlobalPose(trajectory_id, time);
}

std::vector<
    std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>>
Node::ComputeDefaultSensorIdsForMultipleBags(
    const std::vector<TrajectoryOptions>& bags_options) const {
  using SensorId = cartographer::mapping::TrajectoryBuilderInterface::SensorId;
  std::vector<std::set<SensorId>> bags_sensor_ids;
  for (size_t i = 0; i < bags_options.size(); ++i) {
    std::string prefix;
    if (bags_options.size() > 1) {
      prefix = "bag_" + std::to_string(i + 1) + "_";
    }
    std::set<SensorId> unique_sensor_ids;
    for (const auto& sensor_id : ComputeExpectedSensorIds(bags_options.at(i))) {
      unique_sensor_ids.insert(SensorId{sensor_id.type, prefix + sensor_id.id});
    }
    bags_sensor_ids.push_back(unique_sensor_ids);
  }
  return bags_sensor_ids;
}

int Node::AddOfflineTrajectory(
    const std::set<cartographer::mapping::TrajectoryBuilderInterface::SensorId>&
        expected_sensor_ids,
    const TrajectoryOptions& options) {
  absl::MutexLock lock(&mutex_);
  const int trajectory_id =
      map_builder_bridge_->AddTrajectory(expected_sensor_ids, options);
  AddExtrapolator(trajectory_id, options);
  AddSensorSamplers(trajectory_id, options);
  return trajectory_id;
}

/**
 * @brief 获取所有轨迹的状态
 */
void Node::HandleGetTrajectoryStates(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<
        ::cartographer_ros_msgs::srv::GetTrajectoryStates::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::GetTrajectoryStates::Response>
        response) {
  (void)request_header;
  (void)request;
  // enum class TrajectoryState { ACTIVE, FINISHED, FROZEN, DELETED };
  using TrajectoryState =
      ::cartographer::mapping::PoseGraphInterface::TrajectoryState;

  absl::MutexLock lock(&mutex_);
  response->status.code = ::cartographer_ros_msgs::msg::StatusCode::OK;
  response->trajectory_states.header.stamp = this->now();
  for (const auto& entry : map_builder_bridge_->GetTrajectoryStates()) {
    // 轨迹的id
    response->trajectory_states.trajectory_id.push_back(entry.first);
    // 每个轨迹对应一个TrajectoryStates
    switch (entry.second) {
      case TrajectoryState::ACTIVE:
        response->trajectory_states.trajectory_state.push_back(
            ::cartographer_ros_msgs::msg::TrajectoryStates::ACTIVE);
        break;
      case TrajectoryState::FINISHED:
        response->trajectory_states.trajectory_state.push_back(
            ::cartographer_ros_msgs::msg::TrajectoryStates::FINISHED);
        break;
      case TrajectoryState::FROZEN:
        response->trajectory_states.trajectory_state.push_back(
            ::cartographer_ros_msgs::msg::TrajectoryStates::FROZEN);
        break;
      case TrajectoryState::DELETED:
        response->trajectory_states.trajectory_state.push_back(
            ::cartographer_ros_msgs::msg::TrajectoryStates::DELETED);
        break;
    }
  }
}

/**
 * @brief 结束一条轨迹
 */
void Node::HandleFinishTrajectory(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<
        ::cartographer_ros_msgs::srv::FinishTrajectory::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::FinishTrajectory::Response>
        response) {
  (void)request_header;
  absl::MutexLock lock(&mutex_);
  response->status = FinishTrajectoryUnderLock(request->trajectory_id);
}

/**
 * @brief
 * 当前状态序列化为proto流文件.如果将'include_unfinished_submaps'设置为true,
 * 则未完成的子图（即尚未接收到所有测距仪数据插入的子图）将包含在序列化状态中.
 */
void Node::HandleWriteState(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Response>
        response) {
  (void)request_header;
  {
    absl::MutexLock lock(&mutex_);
    // 直接调用cartographer的map_builder_的SerializeStateToFile()函数进行文件的保存
    if (map_builder_bridge_->SerializeState(
            request->filename, request->include_unfinished_submaps)) {
      response->status.code = ::cartographer_ros_msgs::msg::StatusCode::OK;
      response->status.message =
          absl::StrCat("State written to '", request->filename, "'.");
    } else {
      response->status.code =
          ::cartographer_ros_msgs::msg::StatusCode::INVALID_ARGUMENT;
      response->status.message =
          absl::StrCat("Failed to write '", request->filename, "'.");
    }
  }
}

/**
 * @brief 读取metrics
 */
void Node::HandleReadMetrics(
    const std::shared_ptr<rmw_request_id_t> request_header,
    const std::shared_ptr<::cartographer_ros_msgs::srv::ReadMetrics::Request>
        request,
    std::shared_ptr<::cartographer_ros_msgs::srv::ReadMetrics::Response>
        response) {
  (void)request_header;
  (void)request;
  absl::MutexLock lock(&mutex_);
  response->timestamp = this->now();
  if (!metrics_registry_) {
    response->status.code =
        ::cartographer_ros_msgs::msg::StatusCode::UNAVAILABLE;
    response->status.message =
        "Collection of runtime metrics is not activated.";
    return;
  }
  metrics_registry_->ReadMetrics(response.get());
  response->status.code = ::cartographer_ros_msgs::msg::StatusCode::OK;
  response->status.message = "Successfully read metrics.";
}

// 结束所有处于活动状态的轨迹
void Node::FinishAllTrajectories() {
  absl::MutexLock lock(&mutex_);
  for (const auto& entry : map_builder_bridge_->GetTrajectoryStates()) {
    if (entry.second == TrajectoryState::ACTIVE) {
      const int trajectory_id = entry.first;
      CHECK_EQ(FinishTrajectoryUnderLock(trajectory_id).code,
               ::cartographer_ros_msgs::msg::StatusCode::OK);
    }
  }
}

// 结束指定id的轨迹
bool Node::FinishTrajectory(const int trajectory_id) {
  absl::MutexLock lock(&mutex_);
  return FinishTrajectoryUnderLock(trajectory_id).code ==
         ::cartographer_ros_msgs::msg::StatusCode::OK;
}

// 当所有的轨迹结束时, 执行一次全局优化
void Node::RunFinalOptimization() {
  {
    for (const auto& entry : map_builder_bridge_->GetTrajectoryStates()) {
      const int trajectory_id = entry.first;
      if (entry.second == TrajectoryState::ACTIVE) {
        LOG(WARNING)
            << "Can't run final optimization if there are one or more active "
               "trajectories. Trying to finish trajectory with ID "
            << std::to_string(trajectory_id) << " now.";
        CHECK(FinishTrajectory(trajectory_id))
            << "Failed to finish trajectory with ID "
            << std::to_string(trajectory_id) << ".";
      }
    }
  }
  // Assuming we are not adding new data anymore, the final optimization
  // can be performed without holding the mutex.
  map_builder_bridge_->RunFinalOptimization();
}

/**
 * @brief 处理里程计数据,里程计的数据走向有2个
 * 第1个是传入PoseExtrapolator,用于位姿预测
 * 第2个是传入SensorBridge,使用其传感器处理函数进行里程计数据处理
 *
 * ROS 2: 回调消息类型为 ConstSharedPtr, SensorBridge 已同步改为该签名
 */
void Node::HandleOdometryMessage(const int trajectory_id,
                                 const std::string& sensor_id,
                                 const nav_msgs::msg::Odometry::ConstSharedPtr
                                     msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).odometry_sampler.Pulse()) {
    return;
  }
  auto sensor_bridge_ptr = map_builder_bridge_->sensor_bridge(trajectory_id);
  auto odometry_data_ptr = sensor_bridge_ptr->ToOdometryData(msg);
  // extrapolators_使用里程计数据进行位姿预测
  if (odometry_data_ptr != nullptr) {
    extrapolators_.at(trajectory_id).AddOdometryData(*odometry_data_ptr);
  }
  sensor_bridge_ptr->HandleOdometryMessage(sensor_id, msg);
}

// 调用SensorBridge的传感器处理函数进行数据处理
void Node::HandleNavSatFixMessage(
    const int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).fixed_frame_pose_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleNavSatFixMessage(sensor_id, msg);
}

// 调用SensorBridge的传感器处理函数进行数据处理
void Node::HandleLandmarkMessage(
    const int trajectory_id, const std::string& sensor_id,
    const cartographer_ros_msgs::msg::LandmarkList::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).landmark_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleLandmarkMessage(sensor_id, msg);
}

/**
 * @brief 处理imu数据,imu的数据走向有2个
 * 第1个是传入PoseExtrapolator,用于位姿预测与重力方向的确定
 * 第2个是传入SensorBridge,使用其传感器处理函数进行imu数据处理
 */
void Node::HandleImuMessage(const int trajectory_id,
                            const std::string& sensor_id,
                            const sensor_msgs::msg::Imu::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).imu_sampler.Pulse()) {
    return;
  }
  auto sensor_bridge_ptr = map_builder_bridge_->sensor_bridge(trajectory_id);
  auto imu_data_ptr = sensor_bridge_ptr->ToImuData(msg);
  // extrapolators_使用imu数据进行位姿预测
  if (imu_data_ptr != nullptr) {
    extrapolators_.at(trajectory_id).AddImuData(*imu_data_ptr);
  }
  sensor_bridge_ptr->HandleImuMessage(sensor_id, msg);
}

// 调用SensorBridge的传感器处理函数进行数据处理
void Node::HandleLaserScanMessage(
    const int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  // 根据配置,是否将传感器数据跳过
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleLaserScanMessage(sensor_id, msg);
}

// 调用SensorBridge的传感器处理函数进行数据处理
void Node::HandleMultiEchoLaserScanMessage(
    const int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::MultiEchoLaserScan::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandleMultiEchoLaserScanMessage(sensor_id, msg);
}

// 调用SensorBridge的传感器处理函数进行数据处理
void Node::HandlePointCloud2Message(
    const int trajectory_id, const std::string& sensor_id,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  absl::MutexLock lock(&mutex_);
  if (!sensor_samplers_.at(trajectory_id).rangefinder_sampler.Pulse()) {
    return;
  }
  map_builder_bridge_->sensor_bridge(trajectory_id)
      ->HandlePointCloud2Message(sensor_id, msg);
}

void Node::SerializeState(const std::string& filename,
                          const bool include_unfinished_submaps) {
  absl::MutexLock lock(&mutex_);
  CHECK(map_builder_bridge_->SerializeState(filename, include_unfinished_submaps))
      << "Could not write state.";
}

// 加载pbstream文件
void Node::LoadState(const std::string& state_filename,
                     const bool load_frozen_state) {
  absl::MutexLock lock(&mutex_);
  const std::map<int, int> trajectory_remapping =
      map_builder_bridge_->LoadState(state_filename, load_frozen_state);

  // pbstream 序列化时的轨迹 ID 在加载时会重新分配。候选轨迹必须同时满足:
  // 1) 仍在 pose graph 中且未删除; 2) 至少有一个带时间戳的位姿节点。
  // 否则 /initialpose 无法计算 map 系基准, 更不能静默使用 Identity。
  map_trajectory_id_ = absl::nullopt;
  const auto trajectory_states = map_builder_bridge_->GetTrajectoryStates();
  const auto has_pose_nodes = [this](const int trajectory_id) {
    return map_builder_bridge_
        ->GetInterpolatedGlobalPose(
            trajectory_id,
            ::cartographer_ros::FromRos(::builtin_interfaces::msg::Time()))
        .has_value();
  };
  const auto is_usable = [&trajectory_states, &has_pose_nodes](
                             const int trajectory_id) {
    const auto state = trajectory_states.find(trajectory_id);
    return state != trajectory_states.end() &&
           state->second != TrajectoryState::DELETED &&
           has_pose_nodes(trajectory_id);
  };

  const auto remapped_zero = trajectory_remapping.find(0);
  if (remapped_zero != trajectory_remapping.end() &&
      is_usable(remapped_zero->second)) {
    map_trajectory_id_ = remapped_zero->second;
  }

  // 优先保留已冻结的地图轨迹; 部分 pbstream 在 load_frozen_state=false 时
  // 会把地图轨迹恢复成 FINISHED, 因此 FINISHED 也是有效候选。
  if (!map_trajectory_id_.has_value()) {
    for (const auto& entry : trajectory_states) {
      if (entry.second == TrajectoryState::FROZEN && is_usable(entry.first)) {
        map_trajectory_id_ = entry.first;
        break;
      }
    }
  }
  if (!map_trajectory_id_.has_value()) {
    for (const auto& entry : trajectory_states) {
      if (entry.second == TrajectoryState::FINISHED && is_usable(entry.first)) {
        map_trajectory_id_ = entry.first;
        break;
      }
    }
  }
  if (!map_trajectory_id_.has_value() && is_usable(0)) {
    map_trajectory_id_ = 0;
  }
  if (!map_trajectory_id_.has_value()) {
    for (const auto& entry : trajectory_states) {
      if (entry.second == TrajectoryState::ACTIVE && is_usable(entry.first)) {
        map_trajectory_id_ = entry.first;
        break;
      }
    }
  }

  if (map_trajectory_id_.has_value()) {
    LOG(INFO) << "Loaded " << state_filename << " frozen=" << load_frozen_state
              << " trajectories=" << trajectory_remapping.size()
              << " using trajectory " << *map_trajectory_id_
              << " as the map frame trajectory.";
  } else {
    LOG(WARNING) << "Loaded state has no trajectory with usable pose nodes.";
  }
}

// 检查设置的topic名字是否在ros中存在, 不存在则报错
void Node::MaybeWarnAboutTopicMismatch() {
  // ROS 2: 没有 ros::master, 直接向本节点查询当前所有已发布的话题.
  // 与 ROS 1 的 getTopics 语义一致: 只列出存在发布者的话题.
  const auto topic_names_and_types = this->get_topic_names_and_types();

  std::set<std::string> published_topics;
  std::stringstream published_topics_string;
  for (const auto& it : topic_names_and_types) {
    // ROS 2 的 get_topic_names_and_types 返回的已经是全名 (含命名空间),
    // 不需要再 resolve
    const std::string& resolved_topic = it.first;
    published_topics.insert(resolved_topic);
    published_topics_string << resolved_topic << ",";
  }

  bool print_topics = false;
  for (const auto& entry : subscribers_) {
    int trajectory_id = entry.first;
    for (const auto& subscriber : entry.second) {
      // ROS 2: 订阅的名字在创建时就已展开, 与发布者的全名一致.
      // 这里直接用订阅时保存的名字; 未做 remap 时二者相同.
      const std::string& resolved_topic = subscriber.topic;

      // 如果设置的topic名字,在ros中不存在,则报错
      if (published_topics.count(resolved_topic) == 0) {
        LOG(WARNING) << "Expected topic \"" << subscriber.topic
                     << "\" (trajectory " << trajectory_id << ")"
                     << " (resolved topic \"" << resolved_topic << "\")"
                     << " but no publisher is currently active.";
        print_topics = true;
      }
    }
  }
  // 告诉使用者哪些topic可用
  if (print_topics) {
    LOG(WARNING) << "Currently available topics are: "
                 << published_topics_string.str();
  }
}

}  // namespace cartographer_ros
