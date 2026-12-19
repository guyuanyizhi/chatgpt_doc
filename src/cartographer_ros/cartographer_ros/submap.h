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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_SUBMAP_H
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_SUBMAP_H

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "cartographer/io/image.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/mapping/id.h"
#include "cartographer/transform/rigid_transform.h"
#include "cartographer_ros_msgs/srv/submap_query.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cartographer_ros {

// Fetch 'submap_id' using the 'client' and returning the response or 'nullptr'
// on error.
//
// ROS 2 适配 (Foxy 专用形态):
//   ROS 1 版本是 FetchSubmapTextures(submap_id, ros::ServiceClient*), 由本函数
//   自己发请求并同步等结果. 本工作区照搬官方 ros2 分支
//   (ros2/cartographer_ros) 的版本时踩到一个硬限制: 官方签名要
//   rclcpp::executors::SingleThreadedExecutor::SharedPtr, 内部用
//   callback_group_executor->spin_until_future_complete(...) 驱动, 而那个写法
//   依赖两个 Foxy 还没有的 API:
//     - rclcpp::Node::create_callback_group(type, bool)
//     - rclcpp::Executor::add_callback_group(...)
//   Foxy 的 rclcpp 是 2.4.3, 这两者都不存在 (executor 只能 add_node,
//   回调组是 add_node 时按节点整体收集的).
//
//   所以这里保留官方语义 (自己发请求 + 自己等响应 + 解析), 但把"谁来推进
//   future"改成显式的调用约定: 本函数内部用 future.wait_for(timeout) 等待, 要求
//   **调用方保证该 client 所属节点正被某个执行器 spin**. 不使用私有节点时:
//     - occupancy_grid_node: main() 用 MultiThreadedExecutor, 且该 client 挂在
//       独立回调组上, 于是响应回调可在另一个线程执行, 本线程阻塞等待不死锁;
//     - cartographer_rviz: 使用专用于 SubmapQuery 的私有节点.
// node != nullptr 时，本函数用 spin_until_future_complete 推进响应派发。
// 同一个私有节点可能被多个子图查询共享，而一个节点不能同时加入多个执行器，
// 因此调用方还必须提供 spin_mutex 串行化 spin。node == nullptr 时退回
// "调用方保证该节点已被别的执行器 spin"的老语义。
std::unique_ptr<::cartographer::io::SubmapTextures> FetchSubmapTextures(
    const ::cartographer::mapping::SubmapId& submap_id,
    ::rclcpp::Client<::cartographer_ros_msgs::srv::SubmapQuery>::SharedPtr
        client,
    ::rclcpp::Node::SharedPtr node,
    const std::shared_ptr<std::mutex>& spin_mutex,
    const std::chrono::milliseconds timeout);

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_SUBMAP_H
