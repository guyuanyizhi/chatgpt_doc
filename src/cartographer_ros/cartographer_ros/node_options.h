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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_OPTIONS_H
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_OPTIONS_H

#include <string>
#include <tuple>

#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/port.h"
#include "cartographer/mapping/proto/map_builder_options.pb.h"
#include "cartographer_ros/trajectory_options.h"

#include <rclcpp/time.hpp>

namespace cartographer_ros {

// Top-level options of Cartographer's ROS integration.
struct NodeOptions {
  ::cartographer::mapping::proto::MapBuilderOptions map_builder_options;
  std::string map_frame;
  double lookup_transform_timeout_sec;
  double submap_publish_period_sec;
  double pose_publish_period_sec;
  double trajectory_publish_period_sec;
  // ===== AGV 定制新增 (ROS 2 适配时保留) =====
  // 是否把 local->map 变换发布到 /tf (关闭时仅靠话题输出位姿)
  bool publish_to_tf = true;
  // 是否发布 tracked_pose 话题
  bool publish_tracked_pose = false;
  // 是否启用位姿外推器 (关闭后位姿完全由 SLAM 结果驱动)
  bool use_pose_extrapolator = true;
  // 纯定位模式: 订阅 /initialpose, 收到后在已加载的冻结地图上重定位
  bool pure_location_mode = false;
  // 断电续跑: 退出时保存 last_pose 的文件路径 (空=不保存)
  std::string last_pose_file;
  // last_pose 定时保存周期 (秒)
  double last_pose_save_period_sec = 5.0;
  // 配置目录/文件名, 供热重定位服务端复用
  std::string configuration_directory;
  std::string configuration_basename;
};

NodeOptions CreateNodeOptions(
    ::cartographer::common::LuaParameterDictionary* lua_parameter_dictionary);

std::tuple<NodeOptions, TrajectoryOptions> LoadOptions(
    const std::string& configuration_directory,
    const std::string& configuration_basename);

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_NODE_OPTIONS_H
