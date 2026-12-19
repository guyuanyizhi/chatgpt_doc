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

#include "cartographer/mapping/internal/2d/local_trajectory_builder_options_2d.h"

#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"
#include "cartographer/mapping/internal/motion_filter.h"
#include "cartographer/mapping/internal/scan_matching/real_time_correlative_scan_matcher.h"
#include "cartographer/mapping/pose_extrapolator_interface.h"
#include "cartographer/sensor/internal/voxel_filter.h"

namespace cartographer {
namespace mapping {

proto::LocalTrajectoryBuilderOptions2D CreateLocalTrajectoryBuilderOptions2D(
    common::LuaParameterDictionary* const parameter_dictionary) {
  proto::LocalTrajectoryBuilderOptions2D options;
  options.set_min_range(parameter_dictionary->GetDouble("min_range"));
  options.set_max_range(parameter_dictionary->GetDouble("max_range"));
  options.set_min_z(parameter_dictionary->GetDouble("min_z"));
  options.set_max_z(parameter_dictionary->GetDouble("max_z"));
  options.set_missing_data_ray_length(
      parameter_dictionary->GetDouble("missing_data_ray_length"));
  options.set_num_accumulated_range_data(
      parameter_dictionary->GetInt("num_accumulated_range_data"));
  options.set_voxel_filter_size(
      parameter_dictionary->GetDouble("voxel_filter_size"));
  options.set_use_online_correlative_scan_matching(
      parameter_dictionary->GetBool("use_online_correlative_scan_matching"));
  *options.mutable_adaptive_voxel_filter_options() =
      sensor::CreateAdaptiveVoxelFilterOptions(
          parameter_dictionary->GetDictionary("adaptive_voxel_filter").get());
  *options.mutable_loop_closure_adaptive_voxel_filter_options() =
      sensor::CreateAdaptiveVoxelFilterOptions(
          parameter_dictionary
              ->GetDictionary("loop_closure_adaptive_voxel_filter")
              .get());
  *options.mutable_real_time_correlative_scan_matcher_options() =
      mapping::scan_matching::CreateRealTimeCorrelativeScanMatcherOptions(
          parameter_dictionary
              ->GetDictionary("real_time_correlative_scan_matcher")
              .get());
  *options.mutable_ceres_scan_matcher_options() =
      mapping::scan_matching::CreateCeresScanMatcherOptions2D(
          parameter_dictionary->GetDictionary("ceres_scan_matcher").get());
  *options.mutable_motion_filter_options() = mapping::CreateMotionFilterOptions(
      parameter_dictionary->GetDictionary("motion_filter").get());
  *options.mutable_pose_extrapolator_options() = CreatePoseExtrapolatorOptions(
      parameter_dictionary->GetDictionary("pose_extrapolator").get());
  options.set_imu_gravity_time_constant(
      parameter_dictionary->GetDouble("imu_gravity_time_constant"));
  *options.mutable_submaps_options() = CreateSubmapsOptions2D(
      parameter_dictionary->GetDictionary("submaps").get());
  options.set_use_imu_data(parameter_dictionary->GetBool("use_imu_data"));

  // ==================== 新增功能开关 (兼容旧 lua: 未配置时用默认值) ====================
  options.set_use_global_localization(
      parameter_dictionary->HasKey("use_global_localization")
          ? parameter_dictionary->GetBool("use_global_localization")
          : false);
  options.set_global_max_score(
      parameter_dictionary->HasKey("global_max_score")
          ? parameter_dictionary->GetDouble("global_max_score")
          : 0.5);
  options.set_use_dynamic_object_removal(
      parameter_dictionary->HasKey("use_dynamic_object_removal")
          ? parameter_dictionary->GetBool("use_dynamic_object_removal")
          : false);
  options.set_dynamic_object_removal_threshold(
      parameter_dictionary->HasKey("dynamic_object_removal_threshold")
          ? static_cast<float>(parameter_dictionary->GetDouble(
                "dynamic_object_removal_threshold"))
          : 0.5f);
  options.set_use_long_corridor_handling(
      parameter_dictionary->HasKey("use_long_corridor_handling")
          ? parameter_dictionary->GetBool("use_long_corridor_handling")
          : false);
  options.set_long_corridor_condition_number_threshold(
      parameter_dictionary->HasKey("long_corridor_condition_number_threshold")
          ? parameter_dictionary->GetDouble(
                "long_corridor_condition_number_threshold")
          : 1000.);
  // 局部匹配打分: Ceres 局部匹配结果在局部 submap 上 OneShotMatch 打分,
  // 分数 >= local_score_threshold 采用局部匹配位姿, 否则保留位姿外推
  options.set_use_local_match_scoring(
      parameter_dictionary->HasKey("use_local_match_scoring")
          ? parameter_dictionary->GetBool("use_local_match_scoring")
          : false);
  options.set_local_score_threshold(
      parameter_dictionary->HasKey("local_score_threshold")
          ? parameter_dictionary->GetDouble("local_score_threshold")
          : 0.5);
  // 匹配诊断打印开关: 逐帧匹配来源 (SRC=...) 与周期性打分打印,
  // 默认开; 关闭后仅日志安静, 定位行为不变
  options.set_log_match_source(
      parameter_dictionary->HasKey("log_match_source")
          ? parameter_dictionary->GetBool("log_match_source")
          : true);
  return options;
}

}  // namespace mapping
}  // namespace cartographer
