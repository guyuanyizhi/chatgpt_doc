/*
 * Copyright 2024 The Cartographer Authors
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

#ifndef CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_GLOBAL_MAP_LOADER_H_
#define CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_GLOBAL_MAP_LOADER_H_

#include <memory>
#include <string>

#include "cartographer/mapping/2d/probability_grid.h"

namespace cartographer_ros {

// 读取 ROS map_server 格式的 PGM 栅格地图 (含同名 .yaml),
// 转换为 cartographer ProbabilityGrid, 用于全局定位 (每帧点云在全局地图上
// 匹配打分, 分数高用全局定位, 低用局部定位).
// map_path 可以是 .yaml/.yml 文件、.pgm 文件, 或不带扩展名的地图 stem.
// 例如 "/path/to/map" 和 "/path/to/map.yaml" 都会读取同一组地图文件.
// 返回 nullptr 表示加载失败.
std::shared_ptr<::cartographer::mapping::ProbabilityGrid>
LoadGlobalMapFromPgm(const std::string& map_path);

}  // namespace cartographer_ros

#endif  // CARTOGRAPHER_ROS_CARTOGRAPHER_ROS_GLOBAL_MAP_LOADER_H_
