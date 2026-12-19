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

#ifndef CARTOGRAPHER_RVIZ_SRC_SUBMAPS_DISPLAY_H_
#define CARTOGRAPHER_RVIZ_SRC_SUBMAPS_DISPLAY_H_

#include <mutex>

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "absl/synchronization/mutex.h"
#include "cartographer/common/port.h"
#include "cartographer_ros_msgs/msg/submap_list.hpp"
#include "cartographer_rviz/drawable_submap.h"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/message_filter_display.hpp"
#include "rviz_common/properties/bool_property.hpp"
#include "rviz_common/properties/float_property.hpp"
#include "rviz_common/properties/string_property.hpp"

namespace cartographer_rviz {

// TODO(gaschler): This should be a private class in SubmapsDisplay,
// unfortunately, QT does not allow for this. Move the logic out of the struct
// and use just one slot for all changes.
struct Trajectory : public QObject {
  Q_OBJECT

 public:
  Trajectory(std::unique_ptr<::rviz_common::properties::BoolProperty> property,
             bool pose_markers_enabled);

  std::unique_ptr<::rviz_common::properties::BoolProperty> visibility;
  std::unique_ptr<::rviz_common::properties::BoolProperty>
      pose_markers_visibility;
  std::map<int, std::unique_ptr<DrawableSubmap>> submaps;

 private Q_SLOTS:
  void AllEnabledToggled();
  void PoseMarkersEnabledToggled();
};

// RViz plugin used for displaying maps which are represented by a collection of
// submaps.
//
// We show an X-ray view of the map which is achieved by shipping textures for
// every submap containing pre-multiplied alpha and grayscale values, these are
// then alpha blended together.
class SubmapsDisplay
    : public ::rviz_common::MessageFilterDisplay<
          ::cartographer_ros_msgs::msg::SubmapList> {
  Q_OBJECT

 public:
  SubmapsDisplay();
  ~SubmapsDisplay() override;

  SubmapsDisplay(const SubmapsDisplay&) = delete;
  SubmapsDisplay& operator=(const SubmapsDisplay&) = delete;

 private Q_SLOTS:
  void Reset();
  void AllEnabledToggled();
  void PoseMarkersEnabledToggled();
  void ResolutionToggled();

 private:
  // ROS 2 适配: ROS 1 用 update_nh_.serviceClient<>() 建客户端, 且 reset() 里
  // 先 shutdown() 再重建. ROS 2 的 Client 没有 shutdown(), 客户端生命期就跟着
  // 节点走, 所以这里只是在服务名改变时重新 create_client.
  void CreateClient();

  // These are called by RViz and therefore do not adhere to the style guide.
  void onInitialize() override;
  void reset() override;
  void processMessage(
      ::cartographer_ros_msgs::msg::SubmapList::ConstSharedPtr msg) override;
  void update(float wall_dt, float ros_dt) override;

  // ROS 2 适配: rviz2 的 DisplayContext 不再提供 getDefaultNodeHandle(),
  // 改为通过 getRosNodeAbstraction() 拿到节点再 create_client.
  ::rclcpp::Node::SharedPtr node_;
  // ROS 2 适配 (关键差异): ROS 1 版这里自己持有
  //     ::tf2_ros::Buffer tf_buffer_;
  //     ::tf2_ros::TransformListener tf_listener_;
  // 但 rviz2 的 VisualizationManager 里已经有一份由它自己
  // spin 的 tf 数据 (context_->getFrameManager()->getTransformer(),
  // 底层就是 rviz 的 Buffer). 如果我们再自建一份 Buffer + Listener,
  // 就得自己保证它被 spin, 否则 lookupTransform 永远拿不到数据;
  // 而且 TransformListener 的赋值运算符是 deleted (含 const 引用成员),
  // 没法在 onInitialize() 里"重建". 所以这里直接复用 rviz 的那一份.
  ::rclcpp::Client<::cartographer_ros_msgs::srv::SubmapQuery>::SharedPtr
      client_;
  // 专用于 SubmapQuery 的私有节点：rviz 的执行器不 spin 它，
  // 由 FetchSubmapTextures() 里的 spin_until_future_complete 自己推进。
  ::rclcpp::Node::SharedPtr query_node_;
  // 多个子图可以并发查询，但同一个 rclcpp 节点不能同时加入多个执行器。
  std::shared_ptr<std::mutex> query_spin_mutex_;
  ::rviz_common::properties::StringProperty* submap_query_service_property_;
  std::unique_ptr<std::string> map_frame_;
  ::rviz_common::properties::StringProperty* tracking_frame_property_;
  Ogre::SceneNode* map_node_ = nullptr;  // Represents the map frame.
  std::map<int, std::unique_ptr<Trajectory>> trajectories_ GUARDED_BY(mutex_);
  absl::Mutex mutex_;
  ::rviz_common::properties::BoolProperty* slice_high_resolution_enabled_;
  ::rviz_common::properties::BoolProperty* slice_low_resolution_enabled_;
  ::rviz_common::properties::Property* trajectories_category_;
  ::rviz_common::properties::BoolProperty* visibility_all_enabled_;
  ::rviz_common::properties::BoolProperty* pose_markers_all_enabled_;
  ::rviz_common::properties::FloatProperty*
      fade_out_start_distance_in_meters_;
};

}  // namespace cartographer_rviz

#endif  // CARTOGRAPHER_RVIZ_SRC_SUBMAPS_DISPLAY_H_
