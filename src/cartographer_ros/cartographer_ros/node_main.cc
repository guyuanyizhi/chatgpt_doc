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

#include <exception>
#include <memory>
#include <stdexcept>

#include "absl/memory/memory.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/map_builder.h"
#include "cartographer/transform/transform.h"
#include "cartographer_ros/global_map_loader.h"
#include "cartographer_ros/localization_startup.h"
#include "cartographer_ros/msg_conversion.h"
#include "cartographer_ros/node.h"
#include "cartographer_ros/node_options.h"
#include "cartographer_ros/ros_log_sink.h"
#include "gflags/gflags.h"
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>

/**
 * note: gflags是一套命令行参数解析工具
 * DEFINE_bool在gflags.h中定义
 * gflags主要支持的参数类型包括bool, int32, int64, uint64, double, string等
 * 定义参数通过DEFINE_type宏实现, 该宏的三个参数含义分别为命令行参数名, 参数默认值, 以及参数的帮助信息
 * 当参数被定义后, 通过FLAGS_name就可访问到对应的参数
 */
// collect_metrics ：激活运行时度量的集合.如果激活, 可以通过ROS服务访问度量
DEFINE_bool(collect_metrics, false,
            "Activates the collection of runtime metrics. If activated, the "
            "metrics can be accessed via a ROS service.");
DEFINE_string(configuration_directory, "",
              "First directory in which configuration files are searched, "
              "second is always the Cartographer installation to allow "
              "including files from there.");
DEFINE_string(configuration_basename, "",
              "Basename, i.e. not containing any directory prefix, of the "
              "configuration file.");
DEFINE_string(load_state_filename, "",
              "If non-empty, filename of a .pbstream file to load, containing "
              "a saved SLAM state.");
DEFINE_bool(load_frozen_state, true,
            "Load the saved state as frozen (non-optimized) trajectories.");
DEFINE_bool(
    start_trajectory_with_default_topics, true,
    "Enable to immediately start the first trajectory with default topics.");
DEFINE_string(
    save_state_filename, "",
    "If non-empty, serialize state and write it to disk before shutting down.");
// 全局栅格地图 PGM 文件 (含同名 .yaml), 非空时加载为
// ProbabilityGrid 注入轨迹, 启用全局定位 (每帧点云在全局地图上匹配打分,
// 分数高用全局定位, 低用局部定位)
DEFINE_string(global_map_pgm, "",
              "If non-empty, filename (without extension) of a PGM map to "
              "load for global localization, e.g. /path/to/map (map.pgm and "
              "map.yaml).");

namespace cartographer_ros {
namespace {

// 开机初始位姿: 读取参数 set_inital_pose_x/y/z/ox/oy/oz/ow.
// 上层程序把上次保存的位置作为 launch 参数传入 (set_inital_pose_x:=... 等),
// 参数使用 map 坐标，由 Node 根据加载后的轨迹 ID 和基准位姿转换。
absl::optional<::cartographer::transform::Rigid3d> LoadInitialPoseFromParams(
    ::rclcpp::Node* node) {
  if (!node->has_parameter("set_inital_pose_x") &&
      !node->has_parameter("set_inital_pose_y") &&
      !node->has_parameter("set_inital_pose_z") &&
      !node->has_parameter("set_inital_pose_ox") &&
      !node->has_parameter("set_inital_pose_oy") &&
      !node->has_parameter("set_inital_pose_oz") &&
      !node->has_parameter("set_inital_pose_ow")) return absl::nullopt;
  double x = 0., y = 0., z = 0.;
  double ox = 0., oy = 0., oz = 0., ow = 1.;
  node->get_parameter_or("set_inital_pose_x", x, x);
  node->get_parameter_or("set_inital_pose_y", y, y);
  node->get_parameter_or("set_inital_pose_z", z, z);
  node->get_parameter_or("set_inital_pose_ox", ox, ox);
  node->get_parameter_or("set_inital_pose_oy", oy, oy);
  node->get_parameter_or("set_inital_pose_oz", oz, oz);
  node->get_parameter_or("set_inital_pose_ow", ow, ow);

  geometry_msgs::msg::Pose init_pose;
  init_pose.position.x = x;
  init_pose.position.y = y;
  init_pose.position.z = z;
  init_pose.orientation.x = ox;
  init_pose.orientation.y = oy;
  init_pose.orientation.z = oz;
  init_pose.orientation.w = ow;

  LOG(INFO) << "Initial pose from set_inital_pose_* params: (" << x << ", " << y
            << ", " << z << ")";
  return ToRigid3d(init_pose);
}

void Run() {
  // 【本工程补丁 2026-11-12】这里不再自建 tf2_ros::Buffer。
  // 原写法为了拿一个 clock 建了个临时 rclcpp::Node（先是同名
  // "cartographer_node"，后来改名 "cartographer_tf_buffer"）：
  // 无论叫什么名字，它都会作为一个多余节点出现在 ros2 node list / rqt_graph 里，
  // 且 use_sim_time 恒为 false（回放 bag 时 Buffer 用错时间基准）。
  // 现在改由 cartographer_ros::Node 在构造时用真实节点的 clock 创建
  // （见 node.cc 中 tf_buffer_ 成员），下面传 nullptr 即可。

  NodeOptions node_options;
  TrajectoryOptions trajectory_options;

  // c++11: std::tie()函数可以将变量连接到一个给定的tuple上,生成一个元素类型全是引用的tuple

  // 根据Lua配置文件中的内容, 为node_options, trajectory_options 赋值
  std::tie(node_options, trajectory_options) =
      LoadOptions(FLAGS_configuration_directory, FLAGS_configuration_basename);
  ValidateLocalizationStartup(
      trajectory_options.trajectory_builder_options.trajectory_builder_2d_options()
          .use_global_localization(),
      !FLAGS_global_map_pgm.empty(), node_options.pure_location_mode,
      !FLAGS_load_state_filename.empty(), FLAGS_load_frozen_state);

  // 保存配置文件路径, 供纯定位模式下 /initialpose 重定位时重新加载配置
  node_options.configuration_directory = FLAGS_configuration_directory;
  node_options.configuration_basename = FLAGS_configuration_basename;

  // MapBuilder类是完整的SLAM算法类
  // 包含前端(TrajectoryBuilders,scan to submap) 与 后端(用于查找回环的PoseGraph)
  auto map_builder =
      cartographer::mapping::CreateMapBuilder(node_options.map_builder_options);

  // Node类的初始化, 将ROS的topic传入SLAM, 也就是MapBuilder
  auto node = std::make_shared<Node>(
      node_options, std::move(map_builder), nullptr,  // buffer 由 Node 内部创建
      FLAGS_collect_metrics);

  // 如果加载了pbstream文件, 就执行这个函数
  if (!FLAGS_load_state_filename.empty()) {
    node->LoadState(FLAGS_load_state_filename, FLAGS_load_frozen_state);
  }

  // 加载全局栅格地图 (PGM), 用于全局定位
  // (每帧点云在全局地图上匹配打分, 分数高用全局定位, 低用局部定位)
  std::shared_ptr<const ::cartographer::mapping::ProbabilityGrid>
      global_map = nullptr;
  if (!FLAGS_global_map_pgm.empty()) {
    global_map = LoadGlobalMapFromPgm(FLAGS_global_map_pgm);
    if (global_map == nullptr) {
      throw std::runtime_error("Cannot load requested global map: " +
                               FLAGS_global_map_pgm);
    }
  }

  // Cache the grid before starting, including for service-only startup.
  if (global_map) node->SetGlobalMapForAllTrajectories(global_map);
  node->SetTrajectoryOptions(trajectory_options);
  if (FLAGS_start_trajectory_with_default_topics) {
    absl::optional<::cartographer::transform::Rigid3d> target;
    if (!FLAGS_load_state_filename.empty()) {
      target = LoadInitialPoseFromParams(node.get());
    }
    node->StartTrajectoryWithDefaultTopics(trajectory_options, target);
  }

  ::rclcpp::spin(node);

  // 结束所有处于活动状态的轨迹
  node->FinishAllTrajectories();

  // 当所有的轨迹结束时, 再执行一次全局优化
  node->RunFinalOptimization();

  // 如果save_state_filename非空, 就保存pbstream文件
  if (!FLAGS_save_state_filename.empty()) {
    node->SerializeState(FLAGS_save_state_filename,
                         true /* include_unfinished_submaps */);
  }
}

}  // namespace
}  // namespace cartographer_ros

int main(int argc, char** argv) {
  // Init rclcpp first because gflags reorders command line flags in argv
  ::rclcpp::init(argc, argv);

  // note: 初始化glog库
  google::InitGoogleLogging(argv[0]);

  // 使用gflags进行参数的初始化
  // Keep going if an unknown flag is encountered
  // https://github.com/gflags/gflags/issues/148#issuecomment-318826625
  google::AllowCommandLineReparsing();
  google::ParseCommandLineFlags(&argc, &argv, false);

  /**
   * @brief glog里提供的CHECK系列的宏, 检测某个表达式是否为真
   * 检测expression如果不为真, 则打印后面的description和栈上的信息
   * 然后退出程序, 出错后的处理过程和FATAL比较像.
   */
  CHECK(!FLAGS_configuration_directory.empty())
      << "-configuration_directory is missing.";
  CHECK(!FLAGS_configuration_basename.empty())
      << "-configuration_basename is missing.";

  // 使用ROS_INFO进行glog消息的输出
  cartographer_ros::ScopedRosLogSink ros_log_sink;

  // 开始运行cartographer_ros
  try {
    cartographer_ros::Run();
  } catch (const std::exception& error) {
    LOG(ERROR) << "Cartographer stopped: " << error.what();
    ::rclcpp::shutdown();
    return 1;
  }

  // 结束ROS相关的线程, 网络等
  ::rclcpp::shutdown();
}
