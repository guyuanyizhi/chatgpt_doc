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

#include "cartographer/mapping/internal/2d/local_trajectory_builder_2d.h"
#include "cartographer/mapping/internal/2d/relocation_field.h"
#include <sstream>
#include <locale>

#include <limits>
#include <memory>

#include "absl/memory/memory.h"
#include "cartographer/common/localization_guard.h"
#include "cartographer/common/math.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/metrics/family_factory.h"
#include "cartographer/sensor/range_data.h"

namespace cartographer {
namespace mapping {

static auto* kLocalSlamLatencyMetric = metrics::Gauge::Null();
static auto* kLocalSlamRealTimeRatio = metrics::Gauge::Null();
static auto* kLocalSlamCpuRealTimeRatio = metrics::Gauge::Null();
static auto* kRealTimeCorrelativeScanMatcherScoreMetric =
    metrics::Histogram::Null();
static auto* kCeresScanMatcherCostMetric = metrics::Histogram::Null();
static auto* kScanMatcherResidualDistanceMetric = metrics::Histogram::Null();
static auto* kScanMatcherResidualAngleMetric = metrics::Histogram::Null();

/**
 * @brief 构造函数
 * 
 * @param[in] options 
 * @param[in] expected_range_sensor_ids 所有range类型的话题
 */
LocalTrajectoryBuilder2D::LocalTrajectoryBuilder2D(
    const proto::LocalTrajectoryBuilderOptions2D& options,
    const std::vector<std::string>& expected_range_sensor_ids)
    : options_(options),
      active_submaps_(options.submaps_options()),
      motion_filter_(options_.motion_filter_options()),
      real_time_correlative_scan_matcher_(
          options_.real_time_correlative_scan_matcher_options()),
      ceres_scan_matcher_(options_.ceres_scan_matcher_options()),
      global_max_score_(options_.global_max_score()),
      range_data_collator_(expected_range_sensor_ids) {}

LocalTrajectoryBuilder2D::~LocalTrajectoryBuilder2D() {}

/**
 * @brief 先进行点云的旋转与z方向的滤波, 然后再进行体素滤波减少数据量
 * 
 * @param[in] transform_to_gravity_aligned_frame 将点云变换到原点处, 且姿态为0的坐标变换
 * @param[in] range_data 传入的点云
 * @return sensor::RangeData 处理后的点云 拷贝
 */
sensor::RangeData
LocalTrajectoryBuilder2D::TransformToGravityAlignedFrameAndFilter(
    const transform::Rigid3f& transform_to_gravity_aligned_frame,
    const sensor::RangeData& range_data) const {
  // Step: 5 将原点位于机器人当前位姿处的点云 转成 原点位于local坐标系原点处的点云, 再进行z轴上的过滤
  const sensor::RangeData cropped =
      sensor::CropRangeData(sensor::TransformRangeData(
                                range_data, transform_to_gravity_aligned_frame),
                            options_.min_z(), options_.max_z()); // param: min_z max_z
  // Step: 6 对点云进行体素滤波
  return sensor::RangeData{
      cropped.origin,
      sensor::VoxelFilter(cropped.returns, options_.voxel_filter_size()), // param: voxel_filter_size
      sensor::VoxelFilter(cropped.misses, options_.voxel_filter_size())};
}

/**
 * @brief 进行扫描匹配
 *
 * @param[in] time 点云的时间
 * @param[in] pose_prediction 先验位姿
 * @param[in] locale_in_global local frame 到 global frame 的变换
 * @param[in] filtered_gravity_aligned_point_cloud 匹配用的点云
 * @return std::unique_ptr<transform::Rigid2d> 匹配后的二维位姿
 */
std::unique_ptr<transform::Rigid2d> LocalTrajectoryBuilder2D::ScanMatch(
    const common::Time time, const transform::Rigid2d& pose_prediction,
    const transform::Rigid3d& locale_in_global,
    const sensor::PointCloud& filtered_gravity_aligned_point_cloud) {
  const bool guarded = local_only_ || (options_.use_global_localization() && global_map_);
  // One local solve per scan. No PGM evidence is used for this estimate.
  auto& maps = guarded ? *rolling_ : active_submaps_;
  const auto submaps = maps.submaps();
  if (submaps.empty()) {
    last_pose_source_ = PoseSource::kLocal;
    return absl::make_unique<transform::Rigid2d>(pose_prediction);
  }
  const auto matching_submap = submaps.front();
  const sensor::PointCloud match_point_cloud =
      (!guarded && options_.use_dynamic_object_removal() && global_map_ != nullptr)
          ? RemoveDynamicPoints(filtered_gravity_aligned_point_cloud,
                                locale_in_global, pose_prediction,
                                matching_submap->grid())
          : filtered_gravity_aligned_point_cloud;

  // ==================== 局部子图匹配流程 (官方原有逻辑) ====================
  // 局部 RTCSM 和 Ceres 始终从当前运动预测起步. 全局候选与局部 submap
  // 坐标系没有直接可比性, 不能拿来初始化局部匹配.
  transform::Rigid2d initial_ceres_pose = pose_prediction;
  // 根据参数决定是否使用 correlative scan matching 对先验位姿进行校准
  if (options_.use_online_correlative_scan_matching() && (!guarded || rejected_local_ > 0)) {
    const double score = real_time_correlative_scan_matcher_.Match(
        pose_prediction, match_point_cloud, *matching_submap->grid(),
        &initial_ceres_pose);
    kRealTimeCorrelativeScanMatcherScoreMetric->Observe(score);
  }

  auto pose_observation = absl::make_unique<transform::Rigid2d>();
  ceres::Solver::Summary summary;

  // 退化 (长走廊) 判断: 开关开启时计算平移 2×2 块的退化信息
  scan_matching::CeresScanMatcher2D::DegeneracyInfo degeneracy;
  // 使用ceres进行扫描匹配
  ceres_scan_matcher_.Match(
      pose_prediction.translation(), initial_ceres_pose, match_point_cloud,
      *matching_submap->grid(), pose_observation.get(), &summary,
      options_.use_long_corridor_handling() ? &degeneracy : nullptr);

  if (!summary.IsSolutionUsable() || !pose_observation->translation().allFinite() ||
      !std::isfinite(pose_observation->rotation().angle())) {
    last_pose_source_ = PoseSource::kExtrapolation;
    return absl::make_unique<transform::Rigid2d>(pose_prediction);
  }

  // ==================== 长走廊退化处理 (方案2) ====================
  // 条件数大 (约束矩阵病态) -> 处于长走廊/空旷等退化环境, 沿某个方向的
  // 约束很弱, 单纯依赖激光匹配会在该方向漂移. 策略:
  //   1. 记录退化状态 (供上层决策)
  //   2. 退化时减少对匹配结果的信任 (位置由运动模型外推主导),
  //      避免漂移被当作真实位移
  is_long_corridor_ = false;
  if (options_.use_long_corridor_handling() && degeneracy.valid) {
    const double threshold = options_.long_corridor_condition_number_threshold();
    // 无论是否退化都记录，便于标定阈值（之前只判不报，无法标定）
    LOG_EVERY_N(INFO, 50) << "degeneracy: translation_cond="
                          << degeneracy.translation_condition
                          << " lambda_min=" << degeneracy.lambda_min
                          << " angular_info=" << degeneracy.angular_information;

    if (degeneracy.translation_condition > threshold) {
      is_long_corridor_ = true;

      const Eigen::Vector2d v = degeneracy.degenerate_direction;
      const double along = (pose_observation->translation() -
                            pose_prediction.translation()).dot(v);
      if (guarded && (!extrapolator_->HasFreshOdometry(time) ||
                      std::abs(along) > .5)) {
        last_pose_source_ = PoseSource::kExtrapolation;
        return absl::make_unique<transform::Rigid2d>(pose_prediction);
      }
      *pose_observation = localization_checks::ConstrainWeakAxis(
          pose_prediction, *pose_observation, v);

      // ===== 兜底 B: 连续退化告警 =====
      // 压掉匹配本质是把该方向退化成纯预测。不能无限期持续：
      // 连续 300 帧（约 10 s）说明可能不是走廊，而是开阔地/白墙/定位丢失。
      ++consecutive_degenerate_frames_;
      if (consecutive_degenerate_frames_ == 300) {
        LOG(ERROR) << "连续退化 300 帧（约 10 s）：位姿在该方向已退化为纯外推，"
                      "建议降速/停车并触发重定位";
      }

      LOG_EVERY_N(INFO, 20)
          << "Degenerate environment: translation_cond="
          << degeneracy.translation_condition << " (threshold " << threshold
          << "), suppressed " << std::abs(along)
          << " m of match along degenerate direction " << v.transpose();
    } else {
      // 回到端房间或有足够特征的区域后，重新允许连续退化计数从零开始。
      consecutive_degenerate_frames_ = 0;
    }
  } else {
    consecutive_degenerate_frames_ = 0;
  }
  // 一些度量
  if (pose_observation) {
    kCeresScanMatcherCostMetric->Observe(summary.final_cost);
    const double residual_distance =
        (pose_observation->translation() - pose_prediction.translation())
            .norm();
    kScanMatcherResidualDistanceMetric->Observe(residual_distance);
    const double residual_angle =
        std::abs(pose_observation->rotation().angle() -
                 pose_prediction.rotation().angle());
    kScanMatcherResidualAngleMetric->Observe(residual_angle);
  }

  // ==================== 局部匹配打分判定 ====================
  // 流程最后一步: "局部匹配, 打分分高就走局部匹配, 分低就保留位姿
  // 外推的". Ceres 匹配后, 用 OneShotMatch 在局部 submap 上打分,
  // 分数 >= 局部阈值 (local_score_threshold_) 采用局部匹配位姿,
  // 否则返回位推 (pose_prediction), 防止匹配漂移被当成真实位移.
  //
  // Private rolling maps must pass their own check even when the PGM disagrees.
  if (guarded || options_.use_local_match_scoring()) {
    const auto local_match =
        real_time_correlative_scan_matcher_.OneShotMatchScore(
            *pose_observation, match_point_cloud, *matching_submap->grid());
    const double local_score = local_match.score;
    if (options_.log_match_source()) {
      LOG_EVERY_N(INFO, 50)
          << "Local match score: " << local_score << " (threshold "
          << options_.local_score_threshold() << "), ceres-pred="
          << (pose_observation->translation() - pose_prediction.translation())
                 .norm()
          << "m";
    }
    if (!local_match.valid || !std::isfinite(local_score) ||
        local_score < options_.local_score_threshold()) {
      // 局部打分低 -> 保留位推 (位姿外推结果), 不采用可能漂移的匹配位姿
      // 参照 ODOM_ESTIMATE: 直接返回位推 (pose_prediction).
      // 位推由 extrapolator 无条件 AddPose 持续更新,
      // 配合全局搜索中心锚定 last_accepted_pose_ + Ceres 从位推起步
      // 在全局地图收敛, 位推即使与全局有偏差也会被拉回.
      last_pose_source_ = PoseSource::kExtrapolation;
      const transform::Rigid2d fallback_pose = pose_prediction;
      if (options_.log_match_source()) {
        LOG(INFO) << "SRC=EXTRAPOLATION pose=" << fallback_pose
                  << " (local_score " << local_score << " < "
                  << options_.local_score_threshold() << ", global_score "
                  << global_match_score_ << ")";
      }
      return absl::make_unique<transform::Rigid2d>(fallback_pose);
    }
  }

  if (guarded && !common::ConsistentCandidate(
          pose_prediction, *pose_observation, .15, .10)) {
    last_pose_source_ = PoseSource::kExtrapolation;
    return absl::make_unique<transform::Rigid2d>(pose_prediction);
  }
  if (guarded && degeneracy.valid && !is_long_corridor_) {
    extrapolator_->CheckWheelAgreement(
        time, transform::Embed3D(*pose_observation).translation());
  }
  last_pose_source_ = PoseSource::kLocal;
  if (options_.log_match_source()) {
    LOG_EVERY_N(INFO, 30) << "SRC=LOCAL pose=" << *pose_observation
              << " (global_score " << global_match_score_ << ")";
  }
  return pose_observation;
}

// 动态障碍物剔除: 点云转到 global 系, 与全局地图比对。只有局部地图和
// 全局地图都明确为已知空闲时才判为动态；unknown/outside 不能作为动态
// 障碍物证据。占用邻域容差用于吸收单格量化误差。
sensor::PointCloud LocalTrajectoryBuilder2D::RemoveDynamicPoints(
    const sensor::PointCloud& filtered_gravity_aligned_point_cloud,
    const transform::Rigid3d& locale_in_global,
    const transform::Rigid2d& pose_prediction,
    const Grid2D* local_grid) const {
  CHECK(global_map_ != nullptr);

  // 1. 把 local 系预测位姿转到 global 系, 将点云变换到 global 系
  const transform::Rigid3d global_pose = locale_in_global * transform::Embed3D(pose_prediction);
  const transform::Rigid3f local_pose =
      transform::Embed3D(pose_prediction).cast<float>();
  const sensor::PointCloud point_cloud_in_global =
      sensor::TransformPointCloud(filtered_gravity_aligned_point_cloud,
                                  global_pose.cast<float>());

  // 2. 占用概率阈值: 低于该值视为不在静态地图上 (动态障碍物).
  //    全局阈值由 lua 参数 dynamic_object_removal_threshold 控制;
  //    局部阈值固定 0.6 (局部地图是当前实时构建的, 位姿准)
  const float kGlobalOccupiedThreshold =
      options_.dynamic_object_removal_threshold();
  const float kLocalOccupiedThreshold = 0.6f;
  const auto& limits = global_map_->limits();
  // 局部地图判占用用 correspondence cost (0=占用, 1=空闲):
  // 占用概率 >= 0.6 等价于 correspondence cost <= 0.4
  const bool use_local_check =
      local_grid != nullptr &&
      local_grid->limits().cell_limits().num_x_cells > 0 &&
      local_grid->limits().cell_limits().num_y_cells > 0;

  const auto has_occupied_neighbour =
      [](const Grid2D& grid, const Eigen::Array2i& center,
         const float occupied_threshold) {
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            const Eigen::Array2i neighbour(center.x() + dx, center.y() + dy);
            if (grid.limits().Contains(neighbour) && grid.IsKnown(neighbour) &&
                1.f - grid.GetCorrespondenceCost(neighbour) >=
                    occupied_threshold) {
              return true;
            }
          }
        }
        return false;
      };

  // 3. 逐点判断: 局部地图与全局地图都明确空闲 -> 动态, 剔除。
  //    任一侧 unknown/outside 或邻域有占用格时保留。
  sensor::PointCloud filtered_point_cloud;
  int num_dynamic_points = 0;
  for (size_t i = 0; i < point_cloud_in_global.size(); ++i) {
    const Eigen::Vector2f point_xy = point_cloud_in_global[i].position.head<2>();
    const Eigen::Array2i cell_index = limits.GetCellIndex(point_xy);
    if (!limits.Contains(cell_index) || !global_map_->IsKnown(cell_index)) {
      filtered_point_cloud.push_back(filtered_gravity_aligned_point_cloud[i]);
      continue;
    }
    const float global_occupancy = global_map_->GetProbability(cell_index);
    if (global_occupancy < kGlobalOccupiedThreshold &&
        !has_occupied_neighbour(*global_map_, cell_index,
                                kGlobalOccupiedThreshold)) {
      if (use_local_check) {
        // 局部地图双判断: 局部也空闲才判动态 (双空闲 = 动态障碍物)
        // 点云仍是 tracking frame 坐标，必须先用预测位姿变换到 local 系，
        // 不能直接用原始坐标查询 submap。
        const Eigen::Vector2f point_xy_local =
            (local_pose * filtered_gravity_aligned_point_cloud[i].position)
                .head<2>();
        const Eigen::Array2i local_cell_index =
            local_grid->limits().GetCellIndex(point_xy_local);
        if (!local_grid->limits().Contains(local_cell_index) ||
            !local_grid->IsKnown(local_cell_index)) {
          filtered_point_cloud.push_back(
              filtered_gravity_aligned_point_cloud[i]);
          continue;
        }
        const float local_cost = local_grid->GetCorrespondenceCost(local_cell_index);
        const float local_occupancy = 1.0f - local_cost;
        if (local_occupancy < kLocalOccupiedThreshold &&
            !has_occupied_neighbour(*local_grid, local_cell_index,
                                    kLocalOccupiedThreshold)) {
          ++num_dynamic_points;
          continue;
        }
      } else {
        // 无局部图时退回单判断 (仅全局空闲判动态)
        ++num_dynamic_points;
        continue;
      }
    }
    filtered_point_cloud.push_back(filtered_gravity_aligned_point_cloud[i]);
  }

  // 4. 兜底: 若剔除过多 (动态点占一半以上), 说明位姿估计可能不对
  //    (点云整体没对到地图上), 此时保留原有点云, 避免匹配失去参考
  if (filtered_point_cloud.size() <
      filtered_gravity_aligned_point_cloud.size() / 2) {
    LOG_EVERY_N(WARNING, 100)
        << "Dynamic point removal too aggressive (" << num_dynamic_points
        << "/" << filtered_gravity_aligned_point_cloud.size()
        << " removed), keep original point cloud";
    return filtered_gravity_aligned_point_cloud;
  }
  return filtered_point_cloud;
}

// 全局定位匹配
// 流程: RTCSM 暴力搜索 -> Ceres 精匹配 -> 结构化 MatchScore 打分.
// 单帧有效结果只建立候选; 连续 kGlobalLockStableFrames 个搜索帧在全球系
// 保持一致后才锁定. 已锁定时允许偶发失败, 连续失败达到阈值才解锁.
void LocalTrajectoryBuilder2D::ResetRolling() {
  last_coarse_score_ = -1.;
  conflict_anchor_.reset();
  blend_duration_ = 0.;
  rival_score_ = -1.;
  field_seed_ = false;
  last_used_map_seed_ = false;
  scene_ = SceneWindow();
  transient_ = TransientReturns();
  std::atomic_store(&diagnostics_, std::shared_ptr<const std::string>());
  if (local_only_ || (global_map_ && options_.use_global_localization())) {
    rolling_.reset(new ActiveSubmaps2D(options_.submaps_options()));
    rolling_filter_.reset(new MotionFilter(options_.motion_filter_options()));
  }
  graph_from_rolling_ = transform::Rigid2d::Identity();
  last_matching_time_.reset();
  last_search_.reset();
  last_fix_.reset();
  alignment_progress_ = 0.;
  target_transform_.reset();
  rejected_local_ = 0;
  previous_local_.reset();
  distance_without_fix_ = 0.;
  ambiguous_ = false;
  tracking_state_ = "INITIALIZING";
}

transform::Rigid2d LocalTrajectoryBuilder2D::FuseGlobal(
    common::Time time, const transform::Rigid2d& local,
    const transform::Rigid3d& local_to_map, const sensor::PointCloud& cloud,
    bool* verified) {
  *verified = false;
  const bool matched = last_pose_source_ == PoseSource::kLocal;
  const double dt = last_matching_time_ ? std::max(0., std::min(.1,
      common::ToSeconds(time - *last_matching_time_))) : .05;
  last_matching_time_ = time;
  if (previous_local_) {
    distance_without_fix_ += (local.translation() - previous_local_->translation()).norm();
  }
  previous_local_ = local;
  const bool still = common::ConsistentCandidate(last_search_pose_, local, .015, .01);
  double interval = still ? 1. : .5;
  if (is_long_corridor_ || !matched || global_search_fail_streak_ > 0)
    interval = .2;
  if (!is_global_match_) {
    interval = (stable_global_candidate_frames_ > 0 ||
                (relocation_active_ && global_search_fail_streak_ < kRelocationBurstFrames))
                   ? .1 : .4;
  }
  // A stable local solution in a changed area doesn't need repeated bursts.
  if (matched && last_fix_ && !is_global_match_ &&
      stable_global_candidate_frames_ == 0 && extrapolator_->HasFreshOdometry(time))
    interval = 1.;
  if (target_transform_) interval = .15;
  auto output = graph_from_rolling_ * local;
  std::unique_ptr<transform::Rigid2d> fix;
  if (!last_search_ || common::ToSeconds(time - *last_search_) + 1e-6 >= interval) {
    last_search_ = time;
    last_search_pose_ = local;
    // During initial alignment, search around the confirmed map solution.
    // The partially corrected output may still lie outside the tracking window.
    const bool aligning = !last_fix_ && target_transform_;
    fix = TryGlobalMatch(aligning ? *target_transform_ * local : output,
                         local_to_map, cloud);
    if (fix) {
      target_transform_ = *fix * local.inverse();
      ambiguous_ = false;
    } else {
      if (aligning) {
        is_global_match_ = false;
        alignment_progress_ = 0.;
      }
      target_transform_.reset();
    }
  }

  // Apply correction at the robot, not at the map origin. Never insert
  // intermediate blends. Ease the correction independently of local motion.
  if (target_transform_) {
    const auto desired = *target_transform_ * local;
    const auto delta = output.inverse() * desired;
    const double angle = common::NormalizeAngleDifference(delta.rotation().angle());
    double ratio = 1.;
    if (last_fix_) {
      ratio = std::min({1., .20 * dt / std::max(1e-9, delta.translation().norm()),
                        .15 * dt / std::max(1e-9, std::abs(angle))});
    } else if (alignment_progress_ > 0. || delta.translation().norm() > .02 ||
               std::abs(angle) > .01) {
      // Smoothstep peaks at 1.5 times the mean rate. Choose the duration
      // once per blend, keeping a gentle ramp for small heading changes.
      if (alignment_progress_ == 0.) {
        blend_duration_ = std::max({.25, 1.5 * delta.translation().norm() / .65,
                                    std::min(.8, 4. * std::abs(angle))});
      }
      // Bound changes if a new scan
      // shifts the target. A fresh match is required to finish alignment.
      const auto ease = [](double x) { return x * x * (3. - 2. * x); };
      const double previous = ease(alignment_progress_);
      alignment_progress_ = std::min(1., alignment_progress_ + dt / blend_duration_);
      const double fraction = alignment_progress_ >= 1. ? 1. :
          (ease(alignment_progress_) - previous) / std::max(1e-12, 1. - previous);
      ratio = std::min({fraction, .65 * dt / std::max(1e-9, delta.translation().norm()),
                        1. * dt / std::max(1e-9, std::abs(angle))});
    }
    output = output * transform::Rigid2d(ratio * delta.translation(), ratio * angle);
    graph_from_rolling_ = output * local.inverse();
    if (ratio >= 1. && (last_fix_ || fix)) {
      target_transform_.reset();
      if (fix) {
        *verified = true;
        last_fix_ = time;
        distance_without_fix_ = 0.;
      }
    }
  }
  if (matched || *verified) {
    last_accepted_pose_ = output;
    has_accepted_pose_ = true;
  }
  const double age = last_fix_ ? common::ToSeconds(time - *last_fix_) : 0.;
  if (ambiguous_) tracking_state_ = "AMBIGUOUS";
  else if (target_transform_) tracking_state_ = "VERIFYING";
  else if (!last_fix_) tracking_state_ = global_search_fail_streak_ >= 6 ?
      "LOST" : "INITIALIZING";
  else if (*verified || (matched && is_global_match_ &&
           global_search_fail_streak_ == 0 && age <= 1.2))
    tracking_state_ = "TRACKING";
  else if (matched && extrapolator_->HasFreshOdometry(time) && age <= 10. &&
           distance_without_fix_ <= 5.)
    tracking_state_ = "LOCAL_TRACKING";
  else tracking_state_ = "LOST";
  return output;
}

void LocalTrajectoryBuilder2D::RegisterGlobalMatchFailure() {
  stable_global_candidate_.reset();
  stable_global_candidate_frames_ = 0;
  ++global_search_fail_streak_;
  if (is_global_match_ &&
      global_search_fail_streak_ >= kGlobalSearchFailuresToUnlock) {
    is_global_match_ = false;
    global_search_fail_streak_ = 0;
    LOG(WARNING) << "Global localization unlocked after "
                 << kGlobalSearchFailuresToUnlock
                 << " consecutive validation failures";
  }
}

std::unique_ptr<transform::Rigid2d>
LocalTrajectoryBuilder2D::TryGlobalMatch(
    const transform::Rigid2d& pose_prediction,
    const transform::Rigid3d& locale_in_global,
    const sensor::PointCloud& filtered_gravity_aligned_point_cloud) {
  const transform::Rigid2d global_pose_from_prediction = transform::Project2D(
      locale_in_global * transform::Embed3D(pose_prediction));
  const transform::Rigid2d global_pose_from_accepted = transform::Project2D(
      locale_in_global * transform::Embed3D(last_accepted_pose_));

  // 手动重定位时从点选位置按局部运动增量更新搜索中心; 普通运行时
  // 跟随运动预测. 预测相对上一次可信位姿突然跳变超过 1 m 时回退, 防止一次
  // 异常 odom 外推把后续搜索中心永久带飞.
  constexpr double kMaxSearchCenterPredictionDeviation = 1.0;
  transform::Rigid2d global_pose_prediction = global_pose_from_prediction;
  if (relocation_active_) {
    const auto& prediction = has_accepted_pose_ &&
        (pose_prediction.translation() - last_accepted_pose_.translation()).norm() >
            kMaxSearchCenterPredictionDeviation ? last_accepted_pose_ : pose_prediction;
    global_pose_prediction = common::AdvanceMapPose(
        transform::Project2D(relocation_global_target_),
        transform::Project2D(set_pose_), prediction);
  } else if (has_accepted_pose_ &&
             (pose_prediction.translation() - last_accepted_pose_.translation())
                     .norm() > kMaxSearchCenterPredictionDeviation) {
    global_pose_prediction = global_pose_from_accepted;
  }

  ++global_search_frame_counter_;
  ++global_searches_;
  // 降采样只用于 RTCSM 穷举; Ceres 和最终结构化评分使用完整点云.
  std::vector<sensor::RangefinderPoint> search_points;
  search_points.reserve(
      (filtered_gravity_aligned_point_cloud.size() + 1) / 2);
  for (size_t i = 0; i < filtered_gravity_aligned_point_cloud.size(); i += 2) {
    search_points.push_back(filtered_gravity_aligned_point_cloud[i]);
  }
  const sensor::PointCloud search_point_cloud(std::move(search_points));

  using SearchWindowMode =
      scan_matching::RealTimeCorrelativeScanMatcher2D::SearchWindowMode;
  // 所有全局搜索模式都保证不超过用户要求的 0.35 m / 0.52 rad.
  const bool tracking = is_global_match_ && global_search_fail_streak_ == 0;
  const SearchWindowMode search_window_mode =
      tracking ? SearchWindowMode::kTracking : SearchWindowMode::kManualRelocation;

  transform::Rigid2d rtcsm_global_pose = global_pose_prediction;
  field_seed_ = false;
  rival_score_ = -1.;
  std::vector<std::pair<transform::Rigid2d, double>> contenders;
  if (relocation_active_ && field_) {
    // Use a weaker prior only for field refinement. Always run the original
    // map solver below for degeneracy, odometry and the final certificate.
    auto opts = options_.ceres_scan_matcher_options();
    opts.set_translation_weight(1.);
    opts.set_rotation_weight(2.);
    scan_matching::CeresScanMatcher2D refine(opts);
    double best = -1.;
    for (const auto& seed : field_->Peaks(global_pose_prediction, search_point_cloud)) {
      auto candidate = seed;
      ceres::Solver::Summary result;
      refine.Match(seed.translation(), seed, filtered_gravity_aligned_point_cloud,
                   field_->fine(), &candidate, &result);
      if (!result.IsSolutionUsable() || !candidate.translation().allFinite() ||
          !std::isfinite(candidate.rotation().angle()) ||
          !common::ConsistentCandidate(global_pose_prediction, candidate, .35, .52))
        continue;
      const auto check = real_time_correlative_scan_matcher_.OneShotMatchScore(
          candidate, filtered_gravity_aligned_point_cloud, *global_map_);
      if (!check.valid || check.score < global_max_score_ || !std::isfinite(check.score) ||
          !localization_checks::ClearRays(*global_map_, candidate,
              filtered_gravity_aligned_point_cloud, laser_origin_)) continue;
      contenders.emplace_back(candidate, check.score);
      if (check.score <= best) continue;
      best = check.score;
      rtcsm_global_pose = candidate;
      field_seed_ = true;
    }
  }
  const double rtcsm_score = field_seed_ ? -1. :
      real_time_correlative_scan_matcher_.Match(
          global_pose_prediction, search_point_cloud, *global_map_,
          &rtcsm_global_pose, search_window_mode);

  // RTCSM 原始平均概率分数和结构化全球评分语义不同, 不能混合比较.
  // 这里只为 Ceres 选择初值, 阈值单独定义.
  constexpr double kMinRtcsmScoreForGlobalCeresInit = 0.55;
  bool use_coarse = field_seed_ || rtcsm_score >= kMinRtcsmScoreForGlobalCeresInit;
  // A thin wall or a small yaw error can depress the subsampled score.
  // Compare both seeds on the same full scan before discarding the map peak.
  if (relocation_active_ && !use_coarse && std::isfinite(rtcsm_score)) {
    const auto score_seed = [&](const transform::Rigid2d& pose) {
      return real_time_correlative_scan_matcher_.OneShotMatchScore(
          pose, filtered_gravity_aligned_point_cloud, *global_map_);
    };
    const auto peak = score_seed(rtcsm_global_pose);
    const auto prior = score_seed(global_pose_prediction);
    use_coarse = peak.valid && peak.score >= global_max_score_ &&
        (!prior.valid || peak.score > prior.score + .10) &&
        localization_checks::ClearRays(*global_map_, rtcsm_global_pose,
            filtered_gravity_aligned_point_cloud, laser_origin_);
  }
  last_coarse_score_ = std::isfinite(rtcsm_score) ? rtcsm_score : -1.;
  last_used_map_seed_ = use_coarse;
  const auto& ceres_init_pose =
      use_coarse ? rtcsm_global_pose : global_pose_prediction;

  auto global_pose_observation =
      absl::make_unique<transform::Rigid2d>(ceres_init_pose);
  ceres::Solver::Summary summary;
  scan_matching::CeresScanMatcher2D::DegeneracyInfo geometry;
  ceres_scan_matcher_.Match(
      ceres_init_pose.translation(), ceres_init_pose,
      filtered_gravity_aligned_point_cloud, *global_map_,
      global_pose_observation.get(), &summary,
      options_.use_long_corridor_handling() ? &geometry : nullptr);

  if (!summary.IsSolutionUsable() ||
      !global_pose_observation->translation().allFinite() ||
      !std::isfinite(global_pose_observation->rotation().angle())) {
    RegisterGlobalMatchFailure();
    return nullptr;
  }
  if (relocation_active_ &&
      !common::ConsistentCandidate(global_pose_prediction, *global_pose_observation,
                                   .35, .52)) {
    RegisterGlobalMatchFailure();
    return nullptr;
  }
  if (options_.use_long_corridor_handling()) {
    if (!geometry.valid) {
      RegisterGlobalMatchFailure();
      return nullptr;
    }
    is_long_corridor_ = geometry.translation_condition >
                        options_.long_corridor_condition_number_threshold();
    if (is_long_corridor_) {
      // Project in map coordinates. The prior already integrates wheel speed
      // in the tracking frame, rotated into local and then map coordinates.
      if (!last_matching_time_ ||
          !extrapolator_->HasFreshOdometry(*last_matching_time_)) {
        LOG_EVERY_N(WARNING, 30) << "Corridor: no fresh wheel odometry";
        RegisterGlobalMatchFailure();
        return nullptr;
      }
      *global_pose_observation = localization_checks::ConstrainWeakAxis(
          global_pose_from_prediction, *global_pose_observation,
          geometry.degenerate_direction);
    }
  }
  // Ceres is unconstrained. Check its final displacement as well as the
  // discrete seed, widening the next search after a rejected tracking step.
  if (!common::ConsistentCandidate(global_pose_prediction, *global_pose_observation,
                                   tracking ? .150001 : .350001,
                                   tracking ? .100001 : .520001)) {
    RegisterGlobalMatchFailure();
    return nullptr;
  }
  const scan_matching::MatchScore global_match =
      real_time_correlative_scan_matcher_.OneShotMatchScore(
          *global_pose_observation, filtered_gravity_aligned_point_cloud,
          *global_map_);
  global_match_score_ = global_match.score;
  LOG_EVERY_N(INFO, 50)
      << "Global match score: " << global_match.score
      << " (threshold " << global_max_score_ << ", valid "
      << global_match.valid << ", occupied " << global_match.occupied_ratio
      << ", free " << global_match.free_ratio << ", known "
      << global_match.known_ratio << ", unknown/outside "
      << global_match.unknown_or_outside_ratio << "), rtcsm_score "
      << rtcsm_score << ", field_seed " << field_seed_ << ", relocation " << relocation_active_
      << ", locked " << is_global_match_;

  if (!global_match.valid || !std::isfinite(global_match.score) ||
      global_match.score < global_max_score_ ||
      !localization_checks::ClearRays(*global_map_, *global_pose_observation,
          filtered_gravity_aligned_point_cloud, laser_origin_)) {
    RegisterGlobalMatchFailure();
    return nullptr;
  }

  const transform::Rigid2d local_pose = transform::Project2D(
      locale_in_global.inverse() *
      transform::Embed3D(*global_pose_observation));
  const double match_jump =
      (local_pose.translation() - pose_prediction.translation()).norm();
  if (!relocation_active_ &&
      match_jump > kMaxSearchCenterPredictionDeviation) {
    LOG(WARNING) << "Global match rejected (jump " << match_jump
                 << " m > " << kMaxSearchCenterPredictionDeviation
                 << " m from prediction), score " << global_match.score;
    RegisterGlobalMatchFailure();
    return nullptr;
  }

  if (relocation_active_) {
    // Compare against the actual post-solver pose. Seeds converging to
    // the same physical location do not constitute independent rivals.
    double winner_score = global_match.score;
    for (const auto& contender : contenders) {
      if (!common::ConsistentCandidate(*global_pose_observation,
                                       contender.first, .18, .09)) {
        rival_score_ = std::max(rival_score_, contender.second);
      } else {
        winner_score = std::max(winner_score, contender.second);
      }
    }
    const bool tied = rival_score_ >= winner_score - .015;
    if (tied) conflict_anchor_ = pose_prediction;
    // A disappearing peak at a stationary viewpoint is not new evidence.
    if (conflict_anchor_ && (tied || common::ConsistentCandidate(
            *conflict_anchor_, pose_prediction, .10, .15))) {
      ambiguous_ = true;
      RegisterGlobalMatchFailure();
      return nullptr;
    }
    conflict_anchor_.reset();
  }

  // Check before granting a lock and periodically while tracking. Repeated
  // observations from a single search window cannot prove uniqueness.
  if ((!is_global_match_ && stable_global_candidate_frames_ >= kGlobalLockStableFrames-1) ||
      (is_global_match_ && global_search_frame_counter_ % 5 == 1)) {
    const bool ambiguous = alias_index_->Ambiguous(
        *global_map_, *global_pose_observation, filtered_gravity_aligned_point_cloud,
        global_match.score, [&](const transform::Rigid2d& other, double score) {
          const auto rival = real_time_correlative_scan_matcher_.OneShotMatchScore(
              other, filtered_gravity_aligned_point_cloud, *global_map_);
          return rival.valid && rival.score >= global_max_score_ &&
              rival.score >= score - .10 && localization_checks::ClearRays(
                  *global_map_, other, filtered_gravity_aligned_point_cloud, laser_origin_);
        });
    if (ambiguous) {
      ambiguous_ = true;
      LOG_EVERY_N(WARNING, 10) << "AMBIGUOUS: competing map poses; insertion blocked";
      is_global_match_ = false;
      RegisterGlobalMatchFailure();
      return nullptr;
    }
  }
  global_search_fail_streak_ = 0;
  if (is_global_match_) {
    return absl::make_unique<transform::Rigid2d>(local_pose);
  }

  const bool candidate_matches =
      stable_global_candidate_.has_value() &&
      common::ConsistentCandidate(
          common::AdvanceMapPose(*stable_global_candidate_,
                                 candidate_local_anchor_, pose_prediction),
          *global_pose_observation, kGlobalLockPositionTolerance,
          kGlobalLockAngularTolerance);
  if (!candidate_matches) {
    stable_global_candidate_ = *global_pose_observation;
    candidate_local_anchor_ = pose_prediction;
    stable_global_candidate_frames_ = 1;
  } else {
    ++stable_global_candidate_frames_;
  }

  if (stable_global_candidate_frames_ < kGlobalLockStableFrames) {
    LOG_EVERY_N(INFO, 5)
        << "Global candidate pending: " << stable_global_candidate_frames_ << "/"
        << kGlobalLockStableFrames << " stable searches, score "
        << global_match.score;
    return nullptr;
  }

  is_global_match_ = true;
  // Start the tracking cadence at the confirmed frame.
  global_search_frame_counter_ = 1;
  relocation_active_ = false;
  stable_global_candidate_.reset();
  stable_global_candidate_frames_ = 0;
  LOG(INFO) << "Global localization locked after "
            << kGlobalLockStableFrames << " stable searches at map pose "
            << *global_pose_observation;
  return absl::make_unique<transform::Rigid2d>(local_pose);
}

/**
 * @brief 处理点云数据, 进行扫描匹配, 将点云写成地图
 * 
 * @param[in] sensor_id 点云数据对应的话题名称
 * @param[in] unsynchronized_data 传入的点云数据
 * @return std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult> 匹配后的结果
 */
// 重定位时设置目标绝对位姿 (local 系).
// 首个有效扫描使用该位姿，全局定位状态同时清零,
// 随后通过连续稳定候选确认后再锁定.
void LocalTrajectoryBuilder2D::SetPose(
    const transform::Rigid3d& pose,
    const transform::Rigid3d& relocation_global_target) {
  ResetRolling();
  set_pose_ = pose;
  relocation_global_target_ = relocation_global_target;
  last_accepted_pose_ = transform::Project2D(pose);
  has_accepted_pose_ = true;
  pending_set_pose_ = true;
  relocation_active_ = !local_only_ && options_.use_global_localization() && global_map_ != nullptr;
  is_global_match_ = false;
  stable_global_candidate_.reset();
  stable_global_candidate_frames_ = 0;
  global_search_frame_counter_ = 0;
  global_search_fail_streak_ = 0;
  last_matching_time_.reset();
  // Preserve the legacy warm-up only for trajectories without PGM matching.
  force_insert_remaining_ = (local_only_ || relocation_active_) ? 0 : 50;
  simular_valid_ = force_insert_remaining_ == 0;
}

// 设置全局栅格地图 (由外部 PGM 转换加载)
// 之后每帧 ScanMatch 先在全局地图上小窗搜索并结构化打分. 单帧达到阈值
// 只建立候选, 连续稳定后才锁定; 未确认或验证失败时仅外推.
void LocalTrajectoryBuilder2D::SetGlobalMap(
    std::shared_ptr<const ProbabilityGrid> global_map) {
  global_map_ = global_map;
  field_ = options_.use_global_localization() && !local_only_
               ? RelocationField::ForGrid(global_map_) : nullptr;
  ResetRolling();
  last_matching_time_.reset();
  if (global_map_ && options_.use_global_localization()) {
    alias_index_ = localization_checks::AliasIndex::ForGrid(global_map_);
    simular_valid_ = true;
    force_insert_remaining_ = 0;
  }
  is_global_match_ = false;
  stable_global_candidate_.reset();
  stable_global_candidate_frames_ = 0;
  global_search_fail_streak_ = 0;
  global_search_frame_counter_ = 0;
  LOG(INFO) << "Set global map for global localization: "
            << (global_map_ ? "valid" : "null");
}

std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult>
LocalTrajectoryBuilder2D::AddRangeData(
    const std::string& sensor_id, const transform::Rigid3d& locale_in_global,
    const sensor::TimedPointCloudData& unsynchronized_data) {
  
  // Step: 1 进行多个雷达点云数据的时间同步, 点云的坐标是相对于tracking_frame的
  auto synchronized_data =
      range_data_collator_.AddRangeData(sensor_id, unsynchronized_data);
  if (synchronized_data.ranges.empty()) {
    LOG(INFO) << "Range data collator filling buffer.";
    return nullptr;
  }

  const common::Time& time = synchronized_data.time;
  // The single-laser AGV has a fixed offset from the tracking frame.
  laser_origin_.setZero();
  if (synchronized_data.origins.size() == 1) {
    laser_origin_ = synchronized_data.origins.front().head<2>().cast<double>();
  }
  // Initialize extrapolator now if we do not ever use an IMU.
  // 如果不用imu, 就在雷达这初始化位姿推测器
  if (!options_.use_imu_data()) {
    InitializeExtrapolator(time);
  }

  if (extrapolator_ == nullptr) {
    // Until we've initialized the extrapolator with our first IMU message, we
    // cannot compute the orientation of the rangefinder.
    LOG(INFO) << "Extrapolator not yet initialized.";
    return nullptr;
  }

  CHECK(!synchronized_data.ranges.empty());
  // TODO(gaschler): Check if this can strictly be 0.
  CHECK_LE(synchronized_data.ranges.back().point_time.time, 0.f);

  // 计算第一个点的时间
  const common::Time time_first_point =
      time +
      common::FromSeconds(synchronized_data.ranges.front().point_time.time);
  // 只有在extrapolator_初始化时, GetLastPoseTime()是common::Time::min()
  if (time_first_point < extrapolator_->GetLastPoseTime()) {
    LOG(INFO) << "Extrapolator is still initializing.";
    return nullptr;
  }

  std::vector<transform::Rigid3f> range_data_poses;
  range_data_poses.reserve(synchronized_data.ranges.size());
  bool warned = false;

  // 预测得到每一个时间点的位姿
  for (const auto& range : synchronized_data.ranges) {
    common::Time time_point = time + common::FromSeconds(range.point_time.time);
    // 如果该时间比上次预测位姿的时间还要早,说明这个点的时间戳往回走了, 就报错
    if (time_point < extrapolator_->GetLastExtrapolatedTime()) {
      // 一个循环只报一次错
      if (!warned) {
        LOG(ERROR)
            << "Timestamp of individual range data point jumps backwards from "
            << extrapolator_->GetLastExtrapolatedTime() << " to " << time_point;
        warned = true;
      }
      time_point = extrapolator_->GetLastExtrapolatedTime();
    }
    
    // Step: 2 预测出 每个点的时间戳时刻, tracking frame 在 local slam 坐标系下的位姿
    range_data_poses.push_back(
        extrapolator_->ExtrapolatePose(time_point).cast<float>());
  }

  if (num_accumulated_ == 0) {
    // 'accumulated_range_data_.origin' is uninitialized until the last
    // accumulation.
    accumulated_range_data_ = sensor::RangeData{{}, {}, {}};
  }

  // Drop any returns below the minimum range and convert returns beyond the
  // maximum range into misses.
  // 对每个数据点进行处理
  for (size_t i = 0; i < synchronized_data.ranges.size(); ++i) {
    // 获取在tracking frame 下点的坐标
    const sensor::TimedRangefinderPoint& hit =
        synchronized_data.ranges[i].point_time;
    // 将点云的origins坐标转到 local slam 坐标系下
    const Eigen::Vector3f origin_in_local =
        range_data_poses[i] *
        synchronized_data.origins.at(synchronized_data.ranges[i].origin_index);
    
    // Step: 3 运动畸变的去除, 将相对于tracking_frame的hit坐标 转成 local坐标系下的坐标
    sensor::RangefinderPoint hit_in_local =
        range_data_poses[i] * sensor::ToRangefinderPoint(hit);
    
    // 计算这个点的距离, 这里用的是去畸变之后的点的距离
    const Eigen::Vector3f delta = hit_in_local.position - origin_in_local;
    const float range = delta.norm();
    
    // param: min_range max_range
    if (range >= options_.min_range()) {
      if (range <= options_.max_range()) {
        // 在这里可以看到, returns里保存的是local slam下的去畸变之后的点的坐标
        accumulated_range_data_.returns.push_back(hit_in_local);
      } else {
        // Step: 4 超过max_range时的处理: 用一个距离进行替代, 并放入misses里
        hit_in_local.position =
            origin_in_local +
            // param: missing_data_ray_length, 是个比例, 不是距离
            options_.missing_data_ray_length() / range * delta;
        accumulated_range_data_.misses.push_back(hit_in_local);
      }
    }
  } // end for

  // 有一帧有效的数据了
  ++num_accumulated_;

  // param: num_accumulated_range_data 几帧有效的点云数据进行一次扫描匹配
  if (num_accumulated_ >= options_.num_accumulated_range_data()) {
    // 计算2次有效点云数据的的时间差
    const common::Time current_sensor_time = synchronized_data.time;
    absl::optional<common::Duration> sensor_duration;
    if (last_sensor_time_.has_value()) {
      sensor_duration = current_sensor_time - last_sensor_time_.value();
    }
    last_sensor_time_ = current_sensor_time;

    // 重置变量
    num_accumulated_ = 0;

    // 获取机器人当前姿态
    const transform::Rigid3d gravity_alignment = transform::Rigid3d::Rotation(
        extrapolator_->EstimateGravityOrientation(time));

    // TODO(gaschler): This assumes that 'range_data_poses.back()' is at time
    // 'time'.
    // 以最后一个点的时间戳估计出的坐标为这帧数据的原点
    accumulated_range_data_.origin = range_data_poses.back().translation();
    
    return AddAccumulatedRangeData(
        time, locale_in_global,
        // 将点云变换到local原点处, 且姿态为0
        TransformToGravityAlignedFrameAndFilter(
            gravity_alignment.cast<float>() * range_data_poses.back().inverse(),
            accumulated_range_data_),
        gravity_alignment, sensor_duration);
  }

  return nullptr;
}

/**
 * @brief 进行扫描匹配, 将点云写入地图
 * 
 * @param[in] time 点云的时间戳
 * @param[in] gravity_aligned_range_data 原点位于local坐标系原点处的点云
 * @param[in] gravity_alignment 机器人当前姿态
 * @param[in] sensor_duration 2帧点云数据的时间差
 * @return std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult> 
 */
std::unique_ptr<LocalTrajectoryBuilder2D::MatchingResult>
LocalTrajectoryBuilder2D::AddAccumulatedRangeData(
    const common::Time time, const transform::Rigid3d& locale_in_global,
    const sensor::RangeData& gravity_aligned_range_data,
    const transform::Rigid3d& gravity_alignment,
    const absl::optional<common::Duration>& sensor_duration) {
  // 如果处理完点云之后数据为空, 就报错. 使用单线雷达时不要设置min_z
  if (gravity_aligned_range_data.returns.empty()) {
    LOG(WARNING) << "Dropped empty horizontal range data.";
    return nullptr;
  }

  // Computes a gravity aligned pose prediction.
  // 进行位姿的预测, 先验位姿
  transform::Rigid3d non_gravity_aligned_pose_prediction =
      extrapolator_->ExtrapolatePose(time);

  // Step: 7 对 returns点云 进行自适应体素滤波，返回的点云的数据类型是PointCloud
  const sensor::PointCloud& filtered_gravity_aligned_point_cloud =
      sensor::AdaptiveVoxelFilter(gravity_aligned_range_data.returns,
                                  options_.adaptive_voxel_filter_options());
  if (filtered_gravity_aligned_point_cloud.empty()) {
    return nullptr;
  }

  // Consume the seed once, only on a usable scan. AddPose below is the
  // sole feedback for this scan, even during manual relocalization.
  if (pending_set_pose_) {
    non_gravity_aligned_pose_prediction = set_pose_;
    pending_set_pose_ = false;
  }
  const transform::Rigid2d pose_prediction = transform::Project2D(
      non_gravity_aligned_pose_prediction * gravity_alignment.inverse());

  // local map frame <- gravity-aligned frame
  // Local scan matching always precedes scheduled absolute correction.
  const bool guarded = local_only_ || (options_.use_global_localization() && global_map_);
  const bool gap = guarded && last_matching_time_ &&
      common::ToSeconds(time - *last_matching_time_) > 1.;
  if (gap) {
    const auto prior = graph_from_rolling_;
    ResetRolling();
    graph_from_rolling_ = prior;
    is_global_match_ = false;
    global_search_fail_streak_ = 0;
    stable_global_candidate_.reset();
    stable_global_candidate_frames_ = 0;
  }
  const bool bootstrap = guarded && rolling_->submaps().empty();
  const auto reference = guarded && !bootstrap ? rolling_->submaps().front() : nullptr;
  const auto& raw = filtered_gravity_aligned_point_cloud;
  sensor::PointCloud clean;
  sensor::RangeData clean_ranges;
  size_t suspects = 0;
  bool filter = false;
  if (reference && options_.use_dynamic_object_removal()) {
    const auto keep = [&](const sensor::RangefinderPoint& hit) {
      return !transient_.Suspect(time, *reference->grid(),
          pose_prediction * hit.position.head<2>().cast<double>());
    };
    clean = raw.copy_if(keep);
    suspects = raw.size() - clean.size();
    if (suspects && clean.size() >= 16 && clean.size()*2 >= raw.size()) {
      clean_ranges = {gravity_aligned_range_data.origin,
                      gravity_aligned_range_data.returns.copy_if(keep),
                      gravity_aligned_range_data.misses};
      filter = clean_ranges.returns.size() * 2 >= gravity_aligned_range_data.returns.size();
    }
  }
  const auto& matching = filter ? clean : raw;
  const auto& insertion = filter ? clean_ranges : gravity_aligned_range_data;
  auto pose_estimate_2d = ScanMatch(time, pose_prediction, locale_in_global, matching);

  if (pose_estimate_2d == nullptr) {
    LOG(WARNING) << "Scan matching failed.";
    return nullptr;
  }

  // Only local motion goes back into deskew and velocity estimation.
  const auto rolling_pose = transform::Embed3D(*pose_estimate_2d) * gravity_alignment;
  extrapolator_->AddPose(time, rolling_pose);
  bool allow_insertion = last_pose_source_ != PoseSource::kExtrapolation;
  if (guarded) {
    // Evaluate raw evidence before writing this scan into either submap.
    const double local_score = reference ? real_time_correlative_scan_matcher_
        .OneShotMatchScore(*pose_estimate_2d, raw, *reference->grid()).score : -1.;
    const bool local_ok = reference && allow_insertion;
    if (allow_insertion && options_.use_dynamic_object_removal())
      transient_.Remember(time, *pose_estimate_2d, raw);
    if (allow_insertion) {
      rejected_local_ = 0;
    } else {
      ++rejected_local_;
    }
    // A discontinuous scene can make the old temporary grid unusable.
    // Seed a fresh private grid after three misses. Never certify that seed.
    const bool reseed = rejected_local_ >= 3;
    if (reseed) {
      transient_ = TransientReturns();
      last_coarse_score_ = -1.;
      field_seed_ = false;
      last_used_map_seed_ = false;
      scene_ = SceneWindow();
      rolling_.reset(new ActiveSubmaps2D(options_.submaps_options()));
      rolling_filter_.reset(new MotionFilter(options_.motion_filter_options()));
      rejected_local_ = 0;
    }
    if ((allow_insertion || reseed) &&
        !rolling_filter_->IsSimilar(time, rolling_pose)) {
      rolling_->InsertRangeData(TransformRangeData(insertion,
          transform::Embed3D(pose_estimate_2d->cast<float>())));
      ++local_updates_;
    }
    if (bootstrap) last_pose_source_ = PoseSource::kExtrapolation;
    if (local_only_) {
      // The graph supplies only the fixed initial map transform. No nodes
      // means no cross-trajectory constraints against the frozen pbstream.
      last_matching_time_ = time;
      tracking_state_ = bootstrap ? "HARD_INITIALIZING" :
          (allow_insertion ? "HARD_LOCAL" : "HARD_DEGRADED");
      allow_insertion = false;
    } else {
      *pose_estimate_2d = FuseGlobal(time, *pose_estimate_2d, locale_in_global,
                                    filtered_gravity_aligned_point_cloud,
                                    &allow_insertion);
    }
    double global_score = -1.;
    const char* environment = "DISABLED";
    if (!local_only_) {
      const auto projected = transform::Project2D(locale_in_global *
          transform::Embed3D(*pose_estimate_2d));
      const auto evidence = real_time_correlative_scan_matcher_.OneShotMatchScore(
          projected, raw, *global_map_);
      global_score = evidence.score;
      const std::string state = TrackingState();
      environment = scene_.Observe(time, local_score, global_score, evidence.known_ratio,
          local_ok && !is_long_corridor_ && extrapolator_->HasFreshOdometry(time) &&
          (state == "TRACKING" || state == "LOCAL_TRACKING"));
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "{\"stamp_ticks\":" << common::ToUniversal(time)
        << ",\"state\":\"" << TrackingState()
        << "\",\"environment\":\"" << environment
        << "\",\"nodes\":" << scene_.size()
        << ",\"local_score\":" << local_score
        << ",\"global_score\":" << global_score
        << ",\"global_searches\":" << global_searches_
        << ",\"relocation_rival_score\":" << rival_score_
        << ",\"relocation_conflict\":" << (conflict_anchor_ ? "true" : "false")
        << ",\"blend_duration_s\":" << blend_duration_
        << ",\"field_seed\":" << (field_seed_ ? "true" : "false")
        << ",\"last_coarse_score\":" << last_coarse_score_
        << ",\"last_used_map_seed\":" << (last_used_map_seed_ ? "true" : "false")
        << ",\"stable_frames\":" << stable_global_candidate_frames_
        << ",\"global_locked\":" << (is_global_match_ ? "true" : "false")
        << ",\"points\":" << raw.size()
        << ",\"suspected_dynamic\":" << suspects
        << ",\"filtered\":" << (filter ? suspects : 0) << "}";
    std::atomic_store(&diagnostics_, std::make_shared<const std::string>(out.str()));
  }
  const transform::Rigid3d pose_estimate =
      transform::Embed3D(*pose_estimate_2d) * gravity_alignment;

  // Step: 8 将 原点位于local坐标系原点处的点云 变换成 原点位于匹配后的位姿处的点云
  sensor::RangeData range_data_in_local =
      TransformRangeData(insertion,
                         transform::Embed3D(pose_estimate_2d->cast<float>()));
  
  // 只有经过匹配验证的帧才写入 submap / pose graph. 低分拒绝帧仍发布
  // 位推以维持跟踪和时序, 但不能把错误位姿下的点云写进子图; 否则错误
  // 观测会污染下一次局部匹配, 形成"越错越难拉回"的闭环.
  std::unique_ptr<InsertionResult> insertion_result;
  if (allow_insertion) {
    insertion_result = InsertIntoSubmap(
        time, range_data_in_local, matching,
        pose_estimate, gravity_alignment.rotation());
  } else if (last_pose_source_ == PoseSource::kExtrapolation) {
    LOG_EVERY_N(WARNING, 30)
        << "Localization unverified: no submap insertion or pose graph node";
  }

  // 计算耗时
  const auto wall_time = std::chrono::steady_clock::now();
  if (last_wall_time_.has_value()) {
    const auto wall_time_duration = wall_time - last_wall_time_.value();
    kLocalSlamLatencyMetric->Set(common::ToSeconds(wall_time_duration));
    if (sensor_duration.has_value()) {
      kLocalSlamRealTimeRatio->Set(common::ToSeconds(sensor_duration.value()) /
                                   common::ToSeconds(wall_time_duration));
    }
  }
  // 计算cpu耗时
  const double thread_cpu_time_seconds = common::GetThreadCpuTimeSeconds();
  if (last_thread_cpu_time_seconds_.has_value()) {
    const double thread_cpu_duration_seconds =
        thread_cpu_time_seconds - last_thread_cpu_time_seconds_.value();
    if (sensor_duration.has_value()) {
      kLocalSlamCpuRealTimeRatio->Set(
          common::ToSeconds(sensor_duration.value()) /
          thread_cpu_duration_seconds);
    }
  }
  last_wall_time_ = wall_time;
  last_thread_cpu_time_seconds_ = thread_cpu_time_seconds;

  // Preserve every measured obstacle in the published point cloud.
  if (filter) {
    range_data_in_local = TransformRangeData(gravity_aligned_range_data,
        transform::Embed3D(pose_estimate_2d->cast<float>()));
  }
  return absl::make_unique<MatchingResult>(
      MatchingResult{time, pose_estimate, std::move(range_data_in_local),
                     std::move(insertion_result)});
}

/**
 * @brief 将处理后的雷达数据写入submap
 * 
 * @param[in] time 点云的时间
 * @param[in] range_data_in_local 校正后的点云
 * @param[in] filtered_gravity_aligned_point_cloud 自适应体素滤波后的点云
 * @param[in] pose_estimate 扫描匹配后的三维位姿
 * @param[in] gravity_alignment 
 * @return std::unique_ptr<LocalTrajectoryBuilder2D::InsertionResult> 
 */
std::unique_ptr<LocalTrajectoryBuilder2D::InsertionResult>
LocalTrajectoryBuilder2D::InsertIntoSubmap(
    const common::Time time, const sensor::RangeData& range_data_in_local,
    const sensor::PointCloud& filtered_gravity_aligned_point_cloud,
    const transform::Rigid3d& pose_estimate,
    const Eigen::Quaterniond& gravity_alignment) {
  // 如果移动距离过小, 或者时间过短, 不进行地图的更新
  // (仅当 simular_valid_ 为 true 时 motion filter 生效;
  //  重定位刚开始 simular_valid_=false, 跳过过滤强制快速插数据)
  if (motion_filter_.IsSimilar(time, pose_estimate) && simular_valid_) {
    return nullptr;
  }
  // 强制插入帧计数递减: 重定位后前 50 帧 (force_insert_remaining_>0)
  // 不管是否移动都插入; 减到 0 恢复 motion filter 正常过滤
  if (force_insert_remaining_ > 0) {
    --force_insert_remaining_;
    if (force_insert_remaining_ == 0) {
      simular_valid_ = true;
      LOG(INFO) << "Relocation force insert done (50 frames), motion filter "
                   "resumed";
    }
  }
  // 将点云数据写入到submap中
  std::vector<std::shared_ptr<const Submap2D>> insertion_submaps =
      active_submaps_.InsertRangeData(range_data_in_local);
  // 打印子图数据累计 (重定位刚开始时观察快速累积)
  if (force_insert_remaining_ > 0) {
    LOG(INFO) << "Relocation force insert, submap range data: "
              << active_submaps_.submaps().front()->num_range_data()
              << ", remaining: " << force_insert_remaining_;
  }

  // 生成InsertionResult格式的数据进行返回
  return absl::make_unique<InsertionResult>(InsertionResult{
      std::make_shared<const TrajectoryNode::Data>(TrajectoryNode::Data{
          time,
          gravity_alignment,
          filtered_gravity_aligned_point_cloud,  // 这里存的是体素滤波后的点云, 不是校准后的点云
          pose_estimate}),
      std::move(insertion_submaps)});
}

// 将IMU数据加入到Extrapolator中
void LocalTrajectoryBuilder2D::AddImuData(const sensor::ImuData& imu_data) {
  CHECK(options_.use_imu_data()) << "An unexpected IMU packet was added.";
  InitializeExtrapolator(imu_data.time);
  extrapolator_->AddImuData(imu_data);
}

// 将里程计数据加入到Extrapolator中
void LocalTrajectoryBuilder2D::AddOdometryData(
    const sensor::OdometryData& odometry_data) {
  if (extrapolator_ == nullptr) {
    // Until we've initialized the extrapolator we cannot add odometry data.
    LOG(INFO) << "Extrapolator not yet initialized.";
    return;
  }
  extrapolator_->AddOdometryData(odometry_data);
}

// 如果Extrapolator没有初始化就进行初始化
void LocalTrajectoryBuilder2D::InitializeExtrapolator(const common::Time time) {
  // 如果已经初始化过了就直接返回
  if (extrapolator_ != nullptr) {
    return;
  }

  // 初始化位姿推测器
  extrapolator_ = absl::make_unique<PoseExtrapolator>(
      ::cartographer::common::FromSeconds(options_.pose_extrapolator_options()
                                              .constant_velocity()
                                              .pose_queue_duration()), // 0.001s
      options_.pose_extrapolator_options()
          .constant_velocity()
          .imu_gravity_time_constant()); // 10
  // 添加初始位姿
  extrapolator_->AddPose(time, transform::Rigid3d::Identity());
}

void LocalTrajectoryBuilder2D::RegisterMetrics(
    metrics::FamilyFactory* family_factory) {
  auto* latency = family_factory->NewGaugeFamily(
      "mapping_2d_local_trajectory_builder_latency",
      "Duration from first incoming point cloud in accumulation to local slam "
      "result");
  kLocalSlamLatencyMetric = latency->Add({});
  auto* real_time_ratio = family_factory->NewGaugeFamily(
      "mapping_2d_local_trajectory_builder_real_time_ratio",
      "sensor duration / wall clock duration.");
  kLocalSlamRealTimeRatio = real_time_ratio->Add({});

  auto* cpu_real_time_ratio = family_factory->NewGaugeFamily(
      "mapping_2d_local_trajectory_builder_cpu_real_time_ratio",
      "sensor duration / cpu duration.");
  kLocalSlamCpuRealTimeRatio = cpu_real_time_ratio->Add({});
  auto score_boundaries = metrics::Histogram::FixedWidth(0.05, 20);
  auto* scores = family_factory->NewHistogramFamily(
      "mapping_2d_local_trajectory_builder_scores", "Local scan matcher scores",
      score_boundaries);
  kRealTimeCorrelativeScanMatcherScoreMetric =
      scores->Add({{"scan_matcher", "real_time_correlative"}});
  auto cost_boundaries = metrics::Histogram::ScaledPowersOf(2, 0.01, 100);
  auto* costs = family_factory->NewHistogramFamily(
      "mapping_2d_local_trajectory_builder_costs", "Local scan matcher costs",
      cost_boundaries);
  kCeresScanMatcherCostMetric = costs->Add({{"scan_matcher", "ceres"}});
  auto distance_boundaries = metrics::Histogram::ScaledPowersOf(2, 0.01, 10);
  auto* residuals = family_factory->NewHistogramFamily(
      "mapping_2d_local_trajectory_builder_residuals",
      "Local scan matcher residuals", distance_boundaries);
  kScanMatcherResidualDistanceMetric =
      residuals->Add({{"component", "distance"}});
  kScanMatcherResidualAngleMetric = residuals->Add({{"component", "angle"}});
}

}  // namespace mapping
}  // namespace cartographer
