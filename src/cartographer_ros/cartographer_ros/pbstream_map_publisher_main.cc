/*
 * Copyright 2018 The Cartographer Authors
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

// Publishes a frozen nav_msgs/OccupancyGrid map from serialized submaps.
//
// ROS 2 适配说明:
//   AGV 的纯定位/重定位流程里, cartographer_node 只负责定位, 不会输出整张
//   静态底图; rviz 上要看到 /map 底图就得靠这个节点把 pbstream 里已经建好的
//   子图拼成一张 OccupancyGrid 一次性发布出去 (latched, 后加入的订阅者也能
//   收到)。ROS 1 版本一直在用, ROS 2 移植时必须补上, 否则定位模式 rviz 没有底图。
//
//   主要改动:
//     ros::NodeHandle/advertise -> rclcpp::Node/create_publisher
//     ros::Time::now()          -> FromRos(this->now())  (支持 use_sim_time)
//     nav_msgs/OccupancyGrid.h  -> nav_msgs/msg/occupancy_grid.hpp
//     latched (queue=1,true)    -> rclcpp::QoS(1).transient_local()

#include <map>
#include <memory>
#include <string>

#include "cartographer/io/proto_stream.h"
#include "cartographer/io/proto_stream_deserializer.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/node_constants.h"
#include "cartographer_ros/ros_log_sink.h"
#include "cartographer_ros/ros_map.h"
#include "cartographer_ros/time_conversion.h"
#include "gflags/gflags.h"
#include "glog/logging.h"

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

DEFINE_string(pbstream_filename, "",
              "Filename of a pbstream to draw a map from.");
DEFINE_string(map_topic, "map", "Name of the published map topic.");
DEFINE_string(map_frame_id, "map", "Frame ID of the published map.");
DEFINE_double(resolution, 0.05, "Resolution of a grid cell in the drawn map.");

namespace cartographer_ros {
namespace {

class PbstreamMapPublisher : public ::rclcpp::Node {
 public:
  PbstreamMapPublisher(const std::string& pbstream_filename,
                       const std::string& map_topic,
                       const std::string& map_frame_id, const double resolution)
      : Node("cartographer_pbstream_map_publisher") {
    // latched 语义: ROS 1 对应 queue_size=1 + latch=true.
    // 必须 transient_local, 否则晚于本节点启动的 rviz 收不到这一张图
    publisher_ = this->create_publisher<::nav_msgs::msg::OccupancyGrid>(
        map_topic, ::rclcpp::QoS(::cartographer_ros::kLatestOnlyPublisherQueueSize)
                       .transient_local());

    std::unique_ptr<::nav_msgs::msg::OccupancyGrid> msg_ptr =
        LoadOccupancyGridMsg(pbstream_filename, map_frame_id, resolution);

    LOG(INFO) << "Publishing occupancy grid topic " << map_topic
              << " (frame_id: " << map_frame_id
              << ", resolution:" << std::to_string(resolution) << ").";
    publisher_->publish(*msg_ptr);
  }

 private:
  std::unique_ptr<::nav_msgs::msg::OccupancyGrid> LoadOccupancyGridMsg(
      const std::string& pbstream_filename, const std::string& map_frame_id,
      const double resolution) {
    ::cartographer::io::ProtoStreamReader reader(pbstream_filename);
    ::cartographer::io::ProtoStreamDeserializer deserializer(&reader);

    LOG(INFO) << "Loading submap slices from serialized data.";
    std::map<::cartographer::mapping::SubmapId, ::cartographer::io::SubmapSlice>
        submap_slices;
    ::cartographer::mapping::ValueConversionTables conversion_tables;
    ::cartographer::io::DeserializeAndFillSubmapSlices(
        &deserializer, &submap_slices, &conversion_tables);
    CHECK(reader.eof());

    LOG(INFO) << "Generating combined map image from submap slices.";
    const auto painted_slices =
        ::cartographer::io::PaintSubmapSlices(submap_slices, resolution);
    // ROS 2 适配: ros::Time::now() -> this->now().
    // Foxy 的 rclcpp::Time 有到 builtin_interfaces::msg::Time 的隐式转换
    // (time.hpp:84 operator builtin_interfaces::msg::Time()), CreateOccupancyGridMsg
    // 第 4 参正好要这个类型, 所以直接传即可 —— 不要再套 FromRos(), 那个是
    // "ROS 消息时间 -> cartographer::common::Time" 的反方向, 传进去会编不过。
    // 用节点时钟而非系统时钟, 这样 use_sim_time:=true 时时间戳与仿真一致。
    return ::cartographer_ros::CreateOccupancyGridMsg(painted_slices,
                                                      resolution, map_frame_id,
                                                      this->now());
  }

  ::rclcpp::Publisher<::nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
};

}  // namespace
}  // namespace cartographer_ros

int main(int argc, char** argv) {
  // 先 rclcpp::init: gflags 会重排 argv, 必须先让 rclcpp 取走自己的参数
  ::rclcpp::init(argc, argv);

  // 遇到未知参数不要直接退出 (要与 --ros-args 共存)
  // https://github.com/gflags/gflags/issues/148#issuecomment-318826625
  google::AllowCommandLineReparsing();
  google::InitGoogleLogging(argv[0]);
  google::ParseCommandLineFlags(&argc, &argv, false);

  CHECK(!FLAGS_pbstream_filename.empty()) << "-pbstream_filename is missing.";

  cartographer_ros::ScopedRosLogSink ros_log_sink;

  auto node = std::make_shared<cartographer_ros::PbstreamMapPublisher>(
      FLAGS_pbstream_filename, FLAGS_map_topic, FLAGS_map_frame_id,
      FLAGS_resolution);

  ::rclcpp::spin(node);
  ::rclcpp::shutdown();
  return 0;
}
