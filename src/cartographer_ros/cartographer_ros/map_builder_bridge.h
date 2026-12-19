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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_MAP_BUILDER_BRIDGE_H
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_MAP_BUILDER_BRIDGE_H

#include <memory>
#include <set>
#include <string>
#include <unordered_map>

#include "absl/synchronization/mutex.h"
#include "absl/types/optional.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/id.h"
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer/mapping/proto/trajectory_builder_options.pb.h"
#include "cartographer/mapping/trajectory_builder_interface.h"
#include "cartographer/mapping/trajectory_node.h"
#include "cartographer_ros/node_options.h"
#include "cartographer_ros/sensor_bridge.h"
#include "cartographer_ros/tf_bridge.h"
#include "cartographer_ros/trajectory_options.h"
#include "cartographer_ros_msgs/msg/submap_entry.hpp"
#include "cartographer_ros_msgs/msg/submap_list.hpp"
#include "cartographer_ros_msgs/srv/submap_query.hpp"
#include "cartographer_ros_msgs/srv/trajectory_query.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

// Abseil unfortunately pulls in winnt.h, which #defines DELETE.
// Clean up to unbreak visualization_msgs::msg::Marker::DELETE.
#ifdef DELETE
#undef DELETE
#endif
#include "visualization_msgs/msg/marker_array.hpp"

namespace cartographer_ros {

// lx add
using ::cartographer::mapping::MapById;
using ::cartographer::mapping::NodeId;
using ::cartographer::mapping::TrajectoryNode;

class MapBuilderBridge {
 public:
  struct LocalTrajectoryData {
    // Contains the trajectory data received from local SLAM, after
    // it had processed accumulated 'range_data_in_local' and estimated
    // current 'local_pose' at 'time'.
    struct LocalSlamData {
      ::cartographer::common::Time time;
      ::cartographer::transform::Rigid3d local_pose;
      ::cartographer::sensor::RangeData range_data_in_local;
      // A pose that actually produced a pose graph node, never extrapolation.
      absl::optional<::cartographer::transform::Rigid3d> last_inserted_pose;
      ::cartographer::common::Time last_insertion_time;
    };
    std::shared_ptr<const LocalSlamData> local_slam_data;
    // local frame 到 global frame 间的坐标变换
    cartographer::transform::Rigid3d local_to_map;
    // published_frame 到 tracking_frame 间的坐标变换
    std::unique_ptr<cartographer::transform::Rigid3d> published_to_tracking;
    TrajectoryOptions trajectory_options;
  };

  MapBuilderBridge(
      const NodeOptions& node_options,
      std::unique_ptr<cartographer::mapping::MapBuilderInterface> map_builder,
      tf2_ros::Buffer* tf_buffer);

  MapBuilderBridge(const MapBuilderBridge&) = delete;
  MapBuilderBridge& operator=(const MapBuilderBridge&) = delete;

  std::map<int, int> LoadState(const std::string& state_filename,
                               bool load_frozen_state);
  int AddTrajectory(
      const std::set<
          ::cartographer::mapping::TrajectoryBuilderInterface::SensorId>&
          expected_sensor_ids,
      const TrajectoryOptions& trajectory_options);
  void FinishTrajectory(int trajectory_id);
  // 真正删除已结束的轨迹 (释放 pose graph 中 submap/节点/约束)
  void DeleteTrajectory(int trajectory_id);
  void RunFinalOptimization();
  bool SerializeState(const std::string& filename,
                      const bool include_unfinished_submaps);

  void HandleSubmapQuery(
      const std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Request>
          request,
      std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Response>
          response);
  void HandleTrajectoryQuery(
      const std::shared_ptr<
          ::cartographer_ros_msgs::srv::TrajectoryQuery::Request> request,
      std::shared_ptr<::cartographer_ros_msgs::srv::TrajectoryQuery::Response>
          response);

  // 获取所有轨迹的状态
  std::map<int /* trajectory_id */,
           ::cartographer::mapping::PoseGraphInterface::TrajectoryState>
  GetTrajectoryStates();
  // 获取轨迹的 local frame 到 global frame 的坐标变换
  // (重定位时用于把 map 系 /initialpose 转换为 relative_pose)
  ::cartographer::transform::Rigid3d GetLocalToGlobalTransform(
      int trajectory_id);
  // 获取指定轨迹在指定时间的插值 global pose (map 系),
  // 重定位时用于计算 relative_pose:
  // 新轨迹起点 global = 基准轨迹在time的global pose * relative_pose
  // 所以 relative_pose = 基准在time的global pose.inverse() * map_pose
  absl::optional<::cartographer::transform::Rigid3d>
  GetInterpolatedGlobalPose(int trajectory_id,
                            ::cartographer::common::Time time);
  // 给指定轨迹设置绝对位姿 (local 系),
  // 下一次扫描匹配直接使用该位姿, 防止新轨迹从错误预测起步漂移
  // relocation_global_target: 用户点击位置的 map 系绝对位姿
  void SetPose(int trajectory_id, const ::cartographer::transform::Rigid3d& pose,
               const ::cartographer::transform::Rigid3d&
                   relocation_global_target);
  // 给指定轨迹设置全局栅格地图 (由 PGM 转换加载),
  // 用于全局定位: 每帧点云在全局地图上暴力搜索匹配并打分,
  // 分数 >= 阈值时采用全局定位, 否则退回局部定位
  void SetGlobalMap(
      int trajectory_id,
      std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
          global_map);

  cartographer_ros_msgs::msg::SubmapList GetSubmapList(::rclcpp::Time node_time);
  std::unordered_map<int, LocalTrajectoryData> GetLocalTrajectoryData()
      LOCKS_EXCLUDED(mutex_);
  visualization_msgs::msg::MarkerArray GetTrajectoryNodeList(
      ::rclcpp::Time node_time);
  visualization_msgs::msg::MarkerArray GetLandmarkPosesList(
      ::rclcpp::Time node_time);
  visualization_msgs::msg::MarkerArray GetConstraintList(
      ::rclcpp::Time node_time);

  // lx add
  std::shared_ptr<MapById<NodeId, TrajectoryNode>> GetTrajectoryNodes();

  SensorBridge* sensor_bridge(int trajectory_id);

 private:
  void OnLocalSlamResult(const int trajectory_id,
                         const ::cartographer::common::Time time,
                         const ::cartographer::transform::Rigid3d local_pose,
                         ::cartographer::sensor::RangeData range_data_in_local,
                         bool inserted)
      LOCKS_EXCLUDED(mutex_);

  absl::Mutex mutex_;
  const NodeOptions node_options_;
  std::unordered_map<int,
                     std::shared_ptr<const LocalTrajectoryData::LocalSlamData>>
      local_slam_data_ GUARDED_BY(mutex_);
  std::unique_ptr<cartographer::mapping::MapBuilderInterface> map_builder_;
  tf2_ros::Buffer* const tf_buffer_;

  std::unordered_map<std::string /* landmark ID */, int> landmark_to_index_;

  // These are keyed with 'trajectory_id'.
  std::unordered_map<int, TrajectoryOptions> trajectory_options_;
  std::unordered_map<int, std::unique_ptr<SensorBridge>> sensor_bridges_;
  std::unordered_map<int, size_t> trajectory_to_highest_marker_id_;
};

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_MAP_BUILDER_BRIDGE_H
