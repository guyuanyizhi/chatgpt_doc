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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_OFFLINE_NODE_H
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_OFFLINE_NODE_H

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include "cartographer/mapping/map_builder_interface.h"
#include "cartographer_ros/node_options.h"

namespace cartographer_ros {

using MapBuilderFactory =
    std::function<std::unique_ptr<::cartographer::mapping::MapBuilderInterface>(
        const ::cartographer::mapping::proto::MapBuilderOptions&)>;

// ROS 2 适配说明: 官方 ros2 分支的 Node 不继承 rclcpp::Node, 所以
// RunOfflineNode 需要外部再传一个 node handle 进去; 本地 AGV 的
// cartographer_ros::Node 本身就继承 rclcpp::Node, 但 offline_node 在构造
// Node 之前还要用这个 handle 建 tf_buffer / 发 /clock, 因此保留第二参数,
// 由 offline_node_main 创建后传入 (该 handle 的节点名即 cartographer_offline_node)。
void RunOfflineNode(const MapBuilderFactory& map_builder_factory,
                    rclcpp::Node::SharedPtr offline_handle);

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_OFFLINE_NODE_H
