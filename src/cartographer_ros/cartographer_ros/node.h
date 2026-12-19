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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_H
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_H

#include <map>
#include <memory>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "absl/synchronization/mutex.h"
#include "absl/types/optional.h"
#include "cartographer/common/fixed_ratio_sampler.h"
#include <future>
#include <chrono>
#include "cartographer/mapping/soft_pose_search.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/mapping/pose_extrapolator.h"
#include "cartographer_ros/map_builder_bridge.h"
#include "cartographer_ros/metrics/family_factory.h"
#include "cartographer_ros/node_constants.h"
#include "cartographer_ros/node_options.h"
#include "cartographer_ros/trajectory_options.h"
#include "cartographer_ros_msgs/msg/landmark_list.hpp"
#include "cartographer_ros_msgs/msg/status_response.hpp"
#include "cartographer_ros_msgs/msg/submap_entry.hpp"
#include "cartographer_ros_msgs/msg/submap_list.hpp"
#include "cartographer_ros_msgs/srv/finish_trajectory.hpp"
#include "cartographer_ros_msgs/srv/get_trajectory_states.hpp"
#include "cartographer_ros_msgs/srv/read_metrics.hpp"
#include "cartographer_ros_msgs/srv/start_trajectory.hpp"
#include "cartographer_ros_msgs/srv/submap_query.hpp"
#include "cartographer_ros_msgs/srv/trajectory_query.hpp"
#include "cartographer_ros_msgs/srv/write_state.hpp"
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/multi_echo_laser_scan.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace cartographer_ros {

// Wires up ROS topics to SLAM.
// 将ROS的话题传入SLAM
class Node : public ::rclcpp::Node {
 public:
  // ROS 2 适配:
  //   - 增加 tf_buffer 参数 (由调用方 node_main 创建并传入), 与 ROS 1 一致;
  //   - 不采用 ROS 2 Foxy 原版那种 "Node 内部自建 tf_buffer 并转移所有权"
  //     的写法, 因为本地工程沿用 ROS 1 的 "持有 tf_buffer 指针" 语义.
  Node(const NodeOptions& node_options,
       std::unique_ptr<cartographer::mapping::MapBuilderInterface> map_builder,
       tf2_ros::Buffer* tf_buffer, bool collect_metrics);
  ~Node();

  // c++11: =delete: 禁止编译器自动生成默认函数; =default: 要求编译器生成一个默认函数

  // 禁止编译器自动生成 默认拷贝构造函数(复制构造函数)
  Node(const Node&) = delete;
  // 禁止编译器自动生成 默认赋值函数
  Node& operator=(const Node&) = delete;

  // Finishes all yet active trajectories.
  void FinishAllTrajectories();
  // Finishes a single given trajectory. Returns false if the trajectory did not
  // exist or was already finished.
  bool FinishTrajectory(int trajectory_id);

  // Runs final optimization. All trajectories have to be finished when calling.
  void RunFinalOptimization();

  // Starts the first trajectory with the default topics.
  void StartTrajectoryWithDefaultTopics(
      TrajectoryOptions options,
      absl::optional<::cartographer::transform::Rigid3d> target = absl::nullopt);

  // 缓存启动时的轨迹配置, 重定位时复用 (避免重新LoadOptions)
  void SetTrajectoryOptions(const TrajectoryOptions& options);

  // 给指定轨迹设置全局栅格地图 (由 PGM 转换加载),
  // 用于全局定位: 每帧点云在全局地图上暴力搜索匹配并打分,
  // 分数 >= 阈值时采用全局定位, 否则退回局部定位
  void SetGlobalMap(
      int trajectory_id,
      std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
          global_map);

  // 保存全局栅格地图并注入当前所有活动轨迹,
  // 后续重定位 (HandleInitialPose) 的新轨迹也会自动注入
  void SetGlobalMapForAllTrajectories(
      std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
          global_map);

  // Returns unique SensorIds for multiple input bag files based on
  // their TrajectoryOptions.
  // 'SensorId::id' is the expected ROS topic name.
  std::vector<
      std::set<::cartographer::mapping::TrajectoryBuilderInterface::SensorId>>
  ComputeDefaultSensorIdsForMultipleBags(
      const std::vector<TrajectoryOptions>& bags_options) const;

  // Adds a trajectory for offline processing, i.e. not listening to topics.
  int AddOfflineTrajectory(
      const std::set<
          cartographer::mapping::TrajectoryBuilderInterface::SensorId>&
          expected_sensor_ids,
      const TrajectoryOptions& options);

  // The following functions handle adding sensor data to a trajectory.
  void HandleOdometryMessage(int trajectory_id, const std::string& sensor_id,
                             const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void HandleNavSatFixMessage(
      int trajectory_id, const std::string& sensor_id,
      const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  void HandleLandmarkMessage(
      int trajectory_id, const std::string& sensor_id,
      const cartographer_ros_msgs::msg::LandmarkList::ConstSharedPtr msg);
  void HandleImuMessage(int trajectory_id, const std::string& sensor_id,
                        const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void HandleLaserScanMessage(
      int trajectory_id, const std::string& sensor_id,
      const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);
  void HandleMultiEchoLaserScanMessage(
      int trajectory_id, const std::string& sensor_id,
      const sensor_msgs::msg::MultiEchoLaserScan::ConstSharedPtr msg);
  void HandlePointCloud2Message(
      int trajectory_id, const std::string& sensor_id,
      const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  // Serializes the complete Node state.
  void SerializeState(const std::string& filename,
                      const bool include_unfinished_submaps);

  // Loads a serialized SLAM state from a .pbstream file.
  void LoadState(const std::string& state_filename, bool load_frozen_state);

  ::rclcpp::Node::SharedPtr node_handle();

 private:
  struct Subscriber {
    ::rclcpp::SubscriptionBase::SharedPtr subscriber;

    // ::rclcpp::SubscriptionBase::get_topic_name() 返回的是 remap 之后的
    // 全局名, 与订阅时给的名字不一定相同. 我们把订阅时用的名字自己存下来,
    // 因为这个名字是订阅者的唯一标识.
    std::string topic;
  };

  void HandleSubmapQuery(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Response>
          response);
  void HandleTrajectoryQuery(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<
          ::cartographer_ros_msgs::srv::TrajectoryQuery::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::TrajectoryQuery::Response>
          response);
  void HandleStartTrajectory(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<
          ::cartographer_ros_msgs::srv::StartTrajectory::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::StartTrajectory::Response>
          response);
  void HandleFinishTrajectory(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<
          ::cartographer_ros_msgs::srv::FinishTrajectory::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::FinishTrajectory::Response>
          response);
  void HandleWriteState(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::WriteState::Response>
          response);
  void HandleGetTrajectoryStates(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<
          ::cartographer_ros_msgs::srv::GetTrajectoryStates::Request>
          request,
      std::shared_ptr<
          ::cartographer_ros_msgs::srv::GetTrajectoryStates::Response>
          response);
  void HandleReadMetrics(
      const std::shared_ptr<rmw_request_id_t> request_header,
      const std::shared_ptr<::cartographer_ros_msgs::srv::ReadMetrics::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::ReadMetrics::Response>
          response);

  // 纯定位模式下, 收到 /initialpose 时的重定位回调:
  // 冻结当前活动轨迹, 并以该位姿为初值启动一条新的定位轨迹
  void HandleInitialPose(
      const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);

  // 上次位置保存 (纯定位模式): 周期性把当前 map 系位姿写入 last_pose_file,
  // 供上层程序读取; 启动时的初始位姿由上层程序从 launch 参数传入
  // (见 node_main), 此处不再读取该文件
  void SaveLastPose();

  // 获取指定轨迹在指定时间的插值 global pose (map 系), 转发给 bridge
  absl::optional<::cartographer::transform::Rigid3d>
  GetInterpolatedGlobalPose(int trajectory_id,
                            const ::cartographer::common::Time time);

  // Returns the set of SensorIds expected for a trajectory.
  // 'SensorId::id' is the expected ROS topic name.
  std::set<::cartographer::mapping::TrajectoryBuilderInterface::SensorId>
  ComputeExpectedSensorIds(const TrajectoryOptions& options) const;
  int AddTrajectory(const TrajectoryOptions& options);
  void LaunchSubscribers(const TrajectoryOptions& options, int trajectory_id);
  void PublishSubmapList();
  void AddExtrapolator(int trajectory_id, const TrajectoryOptions& options);
  void AddSensorSamplers(int trajectory_id, const TrajectoryOptions& options);
  void PublishLocalTrajectoryData();
  void PublishTrajectoryNodeList();
  void PublishLandmarkPosesList();
  void PublishConstraintList();
  bool ValidateTrajectoryOptions(const TrajectoryOptions& options);
  bool ValidateTopicNames(const TrajectoryOptions& options);
  cartographer_ros_msgs::msg::StatusResponse FinishTrajectoryUnderLock(
      int trajectory_id) EXCLUSIVE_LOCKS_REQUIRED(mutex_);
  void MaybeWarnAboutTopicMismatch();

  // Helper function for service handlers that need to check trajectory states.
  cartographer_ros_msgs::msg::StatusResponse TrajectoryStateToStatus(
      int trajectory_id,
      const std::set<
          cartographer::mapping::PoseGraphInterface::TrajectoryState>&
          valid_states);
  const NodeOptions node_options_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;

  absl::Mutex mutex_;
  std::unique_ptr<cartographer_ros::metrics::FamilyFactory> metrics_registry_;

  // c++11: GUARDED_BY 是在Clang Thread Safety Analysis（线程安全分析）中定义的属性
  // GUARDED_BY是数据成员的属性, 该属性声明数据成员受给定功能保护.
  // 对数据的读操作需要共享访问, 而写操作则需要互斥访问.
  // 官方介绍文档: https://clang.llvm.org/docs/ThreadSafetyAnalysis.html
  std::shared_ptr<MapBuilderBridge> map_builder_bridge_ GUARDED_BY(mutex_);

  // 指向自身的共享指针 (rclcpp::Node 已经是 shared_from_this 的基类,
  // 这里保留该成员是为了与 ROS1 的 node_handle_ 用法保持一致)
  ::rclcpp::Node::SharedPtr node_handle_;
  ::rclcpp::Publisher<::cartographer_ros_msgs::msg::SubmapList>::SharedPtr
      submap_list_publisher_;
  ::rclcpp::Publisher<::visualization_msgs::msg::MarkerArray>::SharedPtr
      trajectory_node_list_publisher_;
  ::rclcpp::Publisher<::visualization_msgs::msg::MarkerArray>::SharedPtr
      landmark_poses_list_publisher_;
  ::rclcpp::Publisher<::visualization_msgs::msg::MarkerArray>::SharedPtr
      constraint_list_publisher_;
  ::rclcpp::Publisher<::geometry_msgs::msg::PoseStamped>::SharedPtr
      tracked_pose_publisher_;
  ::rclcpp::Publisher<::std_msgs::msg::String>::SharedPtr match_scores_publisher_;
  ::rclcpp::Publisher<::std_msgs::msg::String>::SharedPtr tracking_state_publisher_;
  ::rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      scan_matched_point_cloud_publisher_;

  // These rclcpp::Service instances need to live for the lifetime of the node.
  // Default mutually exclusive callback group serializes mode and reset callbacks.
  bool hard_relocalization_ = false;
  void PollSoftPose();
  void ReportReset(const std::string& status);
  void CommitReset(const ::cartographer::transform::Rigid3d& pose,
                   const ::cartographer::transform::Rigid3d& old_pose);
  using Preview = ::cartographer::mapping::SoftPoseSearch;
  using PoseResult = absl::optional<::cartographer::transform::Rigid3d>;
  std::shared_ptr<Preview> preview_, running_preview_;
  std::future<PoseResult> preview_result_;
  std::chrono::steady_clock::time_point preview_deadline_;
  absl::optional<::cartographer::common::Time> preview_stamp_;
  int preview_id_ = -1, handoff_id_ = -1;
  absl::optional<::cartographer::common::Time> handoff_start_;
  ::cartographer::transform::Rigid2d handoff_offset_ =
      ::cartographer::transform::Rigid2d::Identity();
  ::rclcpp::Publisher<::std_msgs::msg::String>::SharedPtr reset_status_;

  std::vector<::rclcpp::ServiceBase::SharedPtr> service_servers_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::SubmapQuery>::SharedPtr
      submap_query_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::TrajectoryQuery>::SharedPtr
      trajectory_query_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::StartTrajectory>::SharedPtr
      start_trajectory_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::FinishTrajectory>::SharedPtr
      finish_trajectory_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::WriteState>::SharedPtr
      write_state_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::GetTrajectoryStates>::SharedPtr
      get_trajectory_states_server_;
  ::rclcpp::Service<cartographer_ros_msgs::srv::ReadMetrics>::SharedPtr
      read_metrics_server_;

  // 控制各个传感器数据的采样频率
  struct TrajectorySensorSamplers {
    TrajectorySensorSamplers(const double rangefinder_sampling_ratio,
                             const double odometry_sampling_ratio,
                             const double fixed_frame_pose_sampling_ratio,
                             const double imu_sampling_ratio,
                             const double landmark_sampling_ratio)
        : rangefinder_sampler(rangefinder_sampling_ratio),
          odometry_sampler(odometry_sampling_ratio),
          fixed_frame_pose_sampler(fixed_frame_pose_sampling_ratio),
          imu_sampler(imu_sampling_ratio),
          landmark_sampler(landmark_sampling_ratio) {}

    ::cartographer::common::FixedRatioSampler rangefinder_sampler;
    ::cartographer::common::FixedRatioSampler odometry_sampler;
    ::cartographer::common::FixedRatioSampler fixed_frame_pose_sampler;
    ::cartographer::common::FixedRatioSampler imu_sampler;
    ::cartographer::common::FixedRatioSampler landmark_sampler;
  };

  // c++11: std::unordered_map 是采用哈希数据结构实现的, 内部数据保存是无序的
  // 相对于std::map, unordered_map的查找和插入的效率高, 时间复杂度为常数级别O(1),而额外空间复杂度则要高出许多
  // 对于需要高效率查询的情况, 使用unordered_map容器, 但是unordered_map对于迭代器遍历效率并不高

  // These are keyed with 'trajectory_id'.
  std::map<int, ::cartographer::mapping::PoseExtrapolator> extrapolators_;
  std::map<int, ::rclcpp::Time> last_published_tf_stamps_;
  std::unordered_map<int, TrajectorySensorSamplers> sensor_samplers_;
  std::unordered_map<int, std::vector<Subscriber>> subscribers_;
  std::unordered_set<std::string> subscribed_topics_;
  std::unordered_set<int> trajectories_scheduled_for_finish_;

  // We have to keep the timer handles of rclcpp::TimerBase around, otherwise
  // they do not fire.
  std::vector<::rclcpp::TimerBase::SharedPtr> wall_timers_;

  // ROS 2 的 create_wall_timer 没有 ROS 1 的 oneshot 参数.
  // "话题名检查" 定时器在首次触发后自我 cancel, 以复现 ROS 1 的 oneshot 语义
  // (每条轨迹只检查一次, 不周期性地刷警告日志).
  std::vector<::rclcpp::TimerBase::SharedPtr> topic_mismatch_timers_;

  // The timer for publishing local trajectory data (i.e. pose transforms and
  // range data point clouds) is a regular timer which is not triggered when
  // simulation time is standing still. This prevents overflowing the transform
  // listener buffer by publishing the same transforms over and over again.
  ::rclcpp::TimerBase::SharedPtr publish_local_trajectory_data_timer_;

  // 上次关机位置保存定时器 (纯定位模式, 周期写 last_pose_file)
  ::rclcpp::TimerBase::SharedPtr save_last_pose_timer_;

  // 纯定位模式下, /initialpose 订阅器 (仅 pure_location_mode 时创建)
  ::rclcpp::Subscription<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_subscriber_;
  // 启动时的轨迹配置缓存, 重定位时复用 (避免重新 LoadOptions)
  TrajectoryOptions trajectory_options_;
  // LoadState 后用于提供 map 坐标系的轨迹。pbstream 中的原始轨迹 ID 会由
  // MapBuilder 重映射，不能假设地图轨迹一定是 0。
  absl::optional<int> map_trajectory_id_;
  // 全局栅格地图 (由 PGM 转换加载),
  // 启动轨迹和重定位轨迹都注入该地图, 用于全局定位匹配打分
  std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid> global_map_ =
      nullptr;
};

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_H
