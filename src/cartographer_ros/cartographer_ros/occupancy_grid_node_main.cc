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

#include <cmath>
#include <string>
#include <vector>

#include "Eigen/Core"
#include "Eigen/Geometry"
#include "cairo/cairo.h"
#include "absl/synchronization/mutex.h"
#include "cartographer/common/port.h"
#include "cartographer/io/image.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/mapping/id.h"
#include "cartographer/transform/rigid_transform.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/node_constants.h"
#include "cartographer_ros/ros_log_sink.h"
#include "cartographer_ros/submap.h"
#include "cartographer_ros_msgs/msg/submap_list.hpp"
#include "cartographer_ros_msgs/srv/submap_query.hpp"
#include "gflags/gflags.h"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

DEFINE_double(resolution, 0.05,
              "Resolution of a grid cell in the published occupancy grid.");
DEFINE_double(publish_period_sec, 1.0, "OccupancyGrid publishing period.");

namespace cartographer_ros {
namespace {

using ::cartographer::io::PaintSubmapSlicesResult;
using ::cartographer::io::SubmapSlice;
using ::cartographer::mapping::SubmapId;

class OccupancyGridNode : public rclcpp::Node {
 public:
  explicit OccupancyGridNode(const double resolution,
                             const double publish_period_sec)
      : Node("cartographer_occupancy_grid_node"), resolution_(resolution) {
    // ROS 2 适配 (Foxy 限制): 这里不再照搬官方 ros2 分支的
    //   create_callback_group(type, false) + executor->add_callback_group(...)
    // 那套写法, 因为 Foxy 的 rclcpp 2.4.3 两个 API 都没有:
    //   - rclcpp::Executor 只能 add_node, 没有 add_callback_group;
    //   - rclcpp::Node::create_callback_group 只有 1 参重载 (无
    //     automatically_add_to_executor 参数).
    // Foxy 的回调组是 add_node 时"按节点"整体收集的, 无法单独把某个组挂到
    // 某个执行器上. 所以改用 Foxy 可行的方案:
    //   - 子图查询 client 放进独立回调组;
    //   - main() 用 MultiThreadedExecutor 且 add_node(this): 该执行器会为
    //     每个回调组起一个线程, 于是服务响应能在另一个线程被处理, 而
    //     HandleSubmapList 里 FetchSubmapTextures() 的 future.wait_for() 只是
    //     阻塞它自己那个线程, 不会死锁.
    callback_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    client_ = this->create_client<cartographer_ros_msgs::srv::SubmapQuery>(
        kSubmapQueryServiceName, rmw_qos_profile_services_default,
        callback_group_);

    occupancy_grid_publisher_ =
        this->create_publisher<::nav_msgs::msg::OccupancyGrid>(
            kOccupancyGridTopic, rclcpp::QoS(10).transient_local());

    occupancy_grid_publisher_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(int(publish_period_sec * 1000)),
        [this]() { DrawAndPublish(); });

    auto handle_submap_list = [this, publish_period_sec](
                                  const cartographer_ros_msgs::msg::SubmapList::
                                      SharedPtr msg) -> void {
      absl::MutexLock locker(&mutex_);

      // We do not do any work if nobody listens.
      if (this->count_publishers(kSubmapListTopic) == 0) {
        return;
      }

      // Keep track of submap IDs that don't appear in the message anymore.
      std::set<SubmapId> submap_ids_to_delete;
      for (const auto& pair : submap_slices_) {
        submap_ids_to_delete.insert(pair.first);
      }

      for (const auto& submap_msg : msg->submap) {
        const SubmapId id{submap_msg.trajectory_id, submap_msg.submap_index};
        submap_ids_to_delete.erase(id);
        SubmapSlice& submap_slice = submap_slices_[id];
        submap_slice.pose = ToRigid3d(submap_msg.pose);
        submap_slice.metadata_version = submap_msg.submap_version;
        if (submap_slice.surface != nullptr &&
            submap_slice.version == submap_msg.submap_version) {
          continue;
        }

        if (!client_->service_is_ready()) {
          if (!client_->wait_for_service(std::chrono::seconds(1))) {
            if (!rclcpp::ok()) {
              RCLCPP_ERROR(this->get_logger(),
                           "Interrupted while waiting for the service. "
                           "Exiting.");
              return;
            }
            RCLCPP_INFO(this->get_logger(),
                        "service not available, waiting again...");
            continue;
          }
        }

        // ROS 2 适配: 超时取一个发布周期. 本函数内部 future.wait_for() 等待,
        // 依赖 MultiThreadedExecutor 在另一线程处理服务响应 (见构造函数注释).
        auto fetched_textures = cartographer_ros::FetchSubmapTextures(
            id, client_, nullptr, nullptr,
            std::chrono::milliseconds(int(publish_period_sec * 1000)));
        if (fetched_textures == nullptr) {
          continue;
        }
        CHECK(!fetched_textures->textures.empty());
        submap_slice.version = fetched_textures->version;

        // We use the first texture only. By convention this is the highest
        // resolution texture and that is the one we want to use to construct
        // the map for ROS.
        const auto fetched_texture = fetched_textures->textures.begin();
        submap_slice.width = fetched_texture->width;
        submap_slice.height = fetched_texture->height;
        submap_slice.slice_pose = fetched_texture->slice_pose;
        submap_slice.resolution = fetched_texture->resolution;
        submap_slice.cairo_data.clear();
        submap_slice.surface = ::cartographer::io::DrawTexture(
            fetched_texture->pixels.intensity, fetched_texture->pixels.alpha,
            fetched_texture->width, fetched_texture->height,
            &submap_slice.cairo_data);
      }

      // Delete all submaps that didn't appear in the message.
      for (const auto& id : submap_ids_to_delete) {
        submap_slices_.erase(id);
      }

      last_timestamp_ = msg->header.stamp;
      last_frame_id_ = msg->header.frame_id;
    };

    submap_list_subscriber_ =
        create_subscription<cartographer_ros_msgs::msg::SubmapList>(
            kSubmapListTopic, rclcpp::QoS(10), handle_submap_list);
  }

  void DrawAndPublish() {
    absl::MutexLock locker(&mutex_);
    if (submap_slices_.empty() || last_frame_id_.empty()) {
      return;
    }
    auto painted_slices = PaintSubmapSlices(submap_slices_, resolution_);
    std::unique_ptr<nav_msgs::msg::OccupancyGrid> msg_ptr =
        CreateOccupancyGridMsg(painted_slices, resolution_, last_frame_id_,
                               last_timestamp_);
    occupancy_grid_publisher_->publish(*msg_ptr);
  }

 private:
  const double resolution_;

  absl::Mutex mutex_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  ::rclcpp::Client<cartographer_ros_msgs::srv::SubmapQuery>::SharedPtr client_
      GUARDED_BY(mutex_);
  ::rclcpp::Subscription<cartographer_ros_msgs::msg::SubmapList>::SharedPtr
      submap_list_subscriber_ GUARDED_BY(mutex_);
  ::rclcpp::Publisher<::nav_msgs::msg::OccupancyGrid>::SharedPtr
      occupancy_grid_publisher_ GUARDED_BY(mutex_);
  std::map<SubmapId, SubmapSlice> submap_slices_ GUARDED_BY(mutex_);
  rclcpp::TimerBase::SharedPtr occupancy_grid_publisher_timer_;
  std::string last_frame_id_;
  rclcpp::Time last_timestamp_;
};

}  // namespace
}  // namespace cartographer_ros

int main(int argc, char** argv) {
  // Init rclcpp first because gflags reorders command line flags in argv
  ::rclcpp::init(argc, argv);

  google::AllowCommandLineReparsing();
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, false);

  cartographer_ros::ScopedRosLogSink ros_log_sink;
  auto node = std::make_shared<cartographer_ros::OccupancyGridNode>(
      FLAGS_resolution, FLAGS_publish_period_sec);

  // ROS 2 适配 (Foxy): 必须用 MultiThreadedExecutor.
  // HandleSubmapList 里会同步等子图查询服务返回; 若用单线程 spin, 服务响应
  // 回调永远排不到, 等待必然超时 -> 永远拼不出地图.
  ::rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(node);
  executor.spin();

  ::rclcpp::shutdown();
  return 0;
}
