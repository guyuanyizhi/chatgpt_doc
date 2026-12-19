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

#include "cartographer_ros/submap.h"

#include "absl/memory/memory.h"
#include "cartographer/common/port.h"
#include "cartographer/transform/transform.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros_msgs/msg/status_code.hpp"
#include "cartographer_ros_msgs/srv/submap_query.hpp"
#include <future>
#include <rclcpp/executors.hpp>

namespace cartographer_ros {

std::unique_ptr<::cartographer::io::SubmapTextures> FetchSubmapTextures(
    const ::cartographer::mapping::SubmapId& submap_id,
    ::rclcpp::Client<::cartographer_ros_msgs::srv::SubmapQuery>::SharedPtr
        client,
    ::rclcpp::Node::SharedPtr node,
    const std::shared_ptr<std::mutex>& spin_mutex,
    const std::chrono::milliseconds timeout) {
  if (client == nullptr) {
    return nullptr;
  }
  // ROS 2 适配: 函数内部自己构造请求并发送, 调用方只给 id / client / node / 超时.
  auto request = std::make_shared<
      ::cartographer_ros_msgs::srv::SubmapQuery::Request>();
  request->trajectory_id = submap_id.trajectory_id;
  request->submap_index = submap_id.submap_index;

  // 【2026-11-20 修复】rviz2 的 Submaps display 每张子图等都等 10 s 超时
  //   ("SubmapQuery 服务在 10000 ms 内未响应 ... 跳过该子图"), 但手动
  //   `ros2 service call /submap_query` 0.98 s 就返回 —— 服务端没问题, 是
  //   **回包没有被派发**。
  //   旧写法 async_send_request() + future.wait_for() 依赖"client 所属节点正被
  //   某个执行器 spin"; 插件借的是 rviz 自己的节点, 它的执行器在渲染线程里
  //   spin, 这里等的时候拿不到回包, 必然超时。
  //   现在改成: 回调里 set_value, 本线程用 spin_until_future_complete(node, ...)
  //   自己推进 —— 插件为此专门建了一个私有节点 (见 submaps_display.cc).
  //   同一显示插件最多并发查询 6 张子图，它们共享这个节点；一个节点不能同时
  //   加入多个执行器，因此必须用 spin_mutex 串行化对节点的 spin.
  auto future_result = client->async_send_request(request);

  if (node != nullptr) {
    if (spin_mutex == nullptr) {
      client->remove_pending_request(future_result);
      RCLCPP_ERROR(rclcpp::get_logger("cartographer_ros"),
                   "SubmapQuery spin mutex 为空 (trajectory %d, submap %d).",
                   submap_id.trajectory_id, submap_id.submap_index);
      return nullptr;
    }
    // 自己推进响应: node 是插件为 SubmapQuery 单独建的私有节点,
    // 没被 rviz 的执行器占用. spin_mutex 保证同一时刻只有一个执行器持有它.
    ::rclcpp::FutureReturnCode rc;
    try {
      const std::lock_guard<std::mutex> lock(*spin_mutex);
      rc = ::rclcpp::spin_until_future_complete(node, future_result.future,
                                                timeout);
    } catch (...) {
      // add_node/spin 抛异常时 future 不会完成，必须主动移除内部 pending 项.
      client->remove_pending_request(future_result);
      throw;
    }
    if (rc != ::rclcpp::FutureReturnCode::SUCCESS) {
      // rclcpp 要求超时或中断后删除 pending request，否则每次超时都会在
      // Client 内部永久保留一条请求记录，长时间运行会持续增长内存.
      client->remove_pending_request(future_result);
      RCLCPP_WARN(rclcpp::get_logger("cartographer_ros"),
                  "SubmapQuery 服务在 %lld ms 内未响应 (trajectory %d, submap %d), "
                  "跳过该子图.",
                  static_cast<long long>(timeout.count()),
                  submap_id.trajectory_id, submap_id.submap_index);
      return nullptr;
    }
  } else if (future_result.wait_for(timeout) != std::future_status::ready) {
    client->remove_pending_request(future_result);
    // 老语义: 调用方保证该 client 所属节点正被别的执行器 spin
    // (occupancy_grid_node 的 MultiThreadedExecutor).
    RCLCPP_WARN(rclcpp::get_logger("cartographer_ros"),
                "SubmapQuery 服务在 %lld ms 内未响应 (trajectory %d, submap %d), "
                "跳过该子图.",
                static_cast<long long>(timeout.count()),
                submap_id.trajectory_id, submap_id.submap_index);
    return nullptr;
  }

  std::shared_ptr<::cartographer_ros_msgs::srv::SubmapQuery::Response> result;
  try {
    result = future_result.get();
  } catch (...) {
    client->remove_pending_request(future_result);
    throw;
  }

  // 服务端返回非 OK 或没有任何贴图时, 返回 nullptr 让调用方跳过该子图,
  // 不要继续往下构造 (避免空 textures 造成后续绘制越界).
  if (result == nullptr ||
      result->status.code != ::cartographer_ros_msgs::msg::StatusCode::OK ||
      result->textures.empty()) {
    return nullptr;
  }

  auto response = absl::make_unique<::cartographer::io::SubmapTextures>();
  response->version = result->submap_version;
  for (const auto& texture : result->textures) {
    const std::string compressed_cells(texture.cells.begin(),
                                       texture.cells.end());
    response->textures.emplace_back(::cartographer::io::SubmapTexture{
        ::cartographer::io::UnpackTextureData(compressed_cells, texture.width,
                                              texture.height),
        texture.width, texture.height, texture.resolution,
        ToRigid3d(texture.slice_pose)});
  }
  return response;
}

}  // namespace cartographer_ros
