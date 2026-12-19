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

#include "cartographer/mapping/internal/2d/scan_matching/real_time_correlative_scan_matcher_2d.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

#include "Eigen/Geometry"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/common/math.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/internal/2d/tsdf_2d.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/transform.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {
namespace {

constexpr double kMaxNonLocalTranslation = 0.35;
constexpr double kMaxNonLocalOrientation = 0.52;
constexpr double kSearchLimitEpsilon = 1e-9;

// 计算点云在指定像素坐标位置下与TSDF2D地图匹配的得分
float ComputeCandidateScore(const TSDF2D& tsdf,
                            const DiscreteScan2D& discrete_scan,
                            int x_index_offset, int y_index_offset) {
  float candidate_score = 0.f;
  float summed_weight = 0.f;
  for (const Eigen::Array2i& xy_index : discrete_scan) {
    const Eigen::Array2i proposed_xy_index(xy_index.x() + x_index_offset,
                                           xy_index.y() + y_index_offset);
    const std::pair<float, float> tsd_and_weight =
        tsdf.GetTSDAndWeight(proposed_xy_index);
    const float normalized_tsd_score =
        (tsdf.GetMaxCorrespondenceCost() - std::abs(tsd_and_weight.first)) /
        tsdf.GetMaxCorrespondenceCost();
    const float weight = tsd_and_weight.second;
    candidate_score += normalized_tsd_score * weight;
    summed_weight += weight;
  }
  if (summed_weight == 0.f) return 0.f;
  candidate_score /= summed_weight;
  CHECK_GE(candidate_score, 0.f);
  return candidate_score;
}

// 计算点云在指定像素坐标位置下与ProbabilityGrid地图匹配的得分
float ComputeCandidateScore(const ProbabilityGrid& probability_grid,
                            const DiscreteScan2D& discrete_scan,
                            int x_index_offset, int y_index_offset) {
  float candidate_score = 0.f;
  for (const Eigen::Array2i& xy_index : discrete_scan) {
    // 对每个点都加上像素坐标的offset, 相当于对点云进行平移
    const Eigen::Array2i proposed_xy_index(xy_index.x() + x_index_offset,
                                           xy_index.y() + y_index_offset);
    // 获取占用的概率
    const float probability =
        probability_grid.GetProbability(proposed_xy_index);
    // 以概率为得分
    candidate_score += probability;
  }
  // 计算平均得分
  candidate_score /= static_cast<float>(discrete_scan.size());
  CHECK_GT(candidate_score, 0.f);
  return candidate_score;
}

}  // namespace

RealTimeCorrelativeScanMatcher2D::RealTimeCorrelativeScanMatcher2D(
    const proto::RealTimeCorrelativeScanMatcherOptions& options)
    : options_(options) {}

// 生成所有的候选解
std::vector<Candidate2D>
RealTimeCorrelativeScanMatcher2D::GenerateExhaustiveSearchCandidates(
    const SearchParameters& search_parameters) const {
  int num_candidates = 0;
  // 计算候选解的个数
  for (int scan_index = 0; scan_index != search_parameters.num_scans;
       ++scan_index) {
    const int num_linear_x_candidates =
        (search_parameters.linear_bounds[scan_index].max_x -
         search_parameters.linear_bounds[scan_index].min_x + 1);
    const int num_linear_y_candidates =
        (search_parameters.linear_bounds[scan_index].max_y -
         search_parameters.linear_bounds[scan_index].min_y + 1);
    num_candidates += num_linear_x_candidates * num_linear_y_candidates;
  }

  std::vector<Candidate2D> candidates;
  candidates.reserve(num_candidates);

  // 生成候选解, 候选解是由像素坐标的偏差组成的
  for (int scan_index = 0; scan_index != search_parameters.num_scans;
       ++scan_index) {
    for (int x_index_offset = search_parameters.linear_bounds[scan_index].min_x;
         x_index_offset <= search_parameters.linear_bounds[scan_index].max_x;
         ++x_index_offset) {
      for (int y_index_offset =
               search_parameters.linear_bounds[scan_index].min_y;
           y_index_offset <= search_parameters.linear_bounds[scan_index].max_y;
           ++y_index_offset) {
        candidates.emplace_back(scan_index, x_index_offset, y_index_offset,
                                search_parameters);
      }
    }
  }
  CHECK_EQ(candidates.size(), num_candidates);
  return candidates;
}

/**
 * @brief 相关性扫描匹配 - 计算量很大
 *
 * @param[in] initial_pose_estimate 预测出来的先验位姿
 * @param[in] point_cloud 用于匹配的点云 点云的原点位于local坐标系原点
 * @param[in] grid 用于匹配的栅格地图
 * @param[out] pose_estimate 校正后的位姿
 * @param[in] search_window_mode 暴力搜索窗口模式
 *   kLocalMatch 使用配置默认窗口 (局部子图匹配)
 *   kManualRelocation 0.35m / 0.52rad (手动重定位全局搜索)
 *   kMotionExceeded 0.35m / 0.52rad (运动距离超限后的全局搜索)
 *   kWideRange/kExtraWideRange 仅兼容旧接口, 同样限制为 0.35m / 0.52rad
 * @return double 匹配得分
 */
double RealTimeCorrelativeScanMatcher2D::Match(
    const transform::Rigid2d& initial_pose_estimate,
    const sensor::PointCloud& point_cloud, const Grid2D& grid,
    transform::Rigid2d* pose_estimate,
    SearchWindowMode search_window_mode) const {
  CHECK(pose_estimate != nullptr);

  // Step: 1 将点云旋转到预测的方向上
  const Eigen::Rotation2Dd initial_rotation = initial_pose_estimate.rotation();
  const sensor::PointCloud rotated_point_cloud = sensor::TransformPointCloud(
      point_cloud,
      transform::Rigid3f::Rotation(Eigen::AngleAxisf(
          initial_rotation.cast<float>().angle(), Eigen::Vector3f::UnitZ())));

  // 根据 search_window_mode 选择暴力搜索窗口大小
  double linear_search_window = options_.linear_search_window();
  double angular_search_window = options_.angular_search_window();
  bool is_score_for_global_search = false;
  switch (search_window_mode) {
    case kTracking:
      linear_search_window = 0.15;
      angular_search_window = 0.10;
      is_score_for_global_search = true;
      break;
    case kManualRelocation:
      // 手动重定位: 位置 0.35m (用户要求, 覆盖点选/时序/播包轻微偏差)
      // + 角度 ±30° (0.52rad, 参照 0.35m/±30° 重定位窗口).
      // 粗角步长下候选量可控，点云降采样后单帧开销较低。
      linear_search_window = 0.35;
      angular_search_window = 0.52;  // ±30°
      is_score_for_global_search = true;
      VLOG(1) << ">>>>>>>> use 0.35 & 0.52 rtcsm (manual relocation)";
      break;
    case kMotionExceeded:
      linear_search_window = 0.35;
      angular_search_window = 0.52;
      is_score_for_global_search = true;
      VLOG(1) << ">>>>>>>> use 0.35 & 0.52 rtcsm";
      break;
    case kWideRange:
      // 已禁用 (用户要求搜索窗口不得超过 0.35m):
      // 原为 1.0m/±30°, 现与 kManualRelocation 同为 0.35m/±30°,
      // 保证即使误用也不超过 0.35m 上限.
      linear_search_window = 0.35;
      angular_search_window = 0.52;
      is_score_for_global_search = true;
      VLOG(1) << "use 0.35 & 0.52 rtcsm (kWideRange disabled)";
      break;
    case kExtraWideRange:
      // 已禁用 (用户要求搜索窗口不得超过 0.35m):
      // 原为 3.0m/±60°, 现与 kManualRelocation 同为 0.35m/±30°.
      linear_search_window = 0.35;
      angular_search_window = 0.52;
      is_score_for_global_search = true;
      VLOG(1) << ">>>>>>>> use 0.35 & 0.52 rtcsm (kExtraWideRange disabled)";
      break;
    case kLocalMatch:
      // 使用配置默认窗口 (局部子图匹配)
      break;
  }

  // 根据配置参数初始化 SearchParameters
  SearchParameters search_parameters(
      linear_search_window, angular_search_window, rotated_point_cloud,
      grid.limits().resolution());

  // 手动重定位: 强制粗角度步长 (0.03rad ≈ 1.7°).
  // 雷达最远点 ~20m 时步长会细到 0.0025rad, 90° 也产生 600+ 角度,
  // 候选爆炸卡死; 粗步长 30 角度 → 61 角度候选 × 位置 21² ≈ 2.7 万,
  // 单帧 <33ms 可完成, 角度精度由后续 Ceres 精修补齐
  if (search_window_mode == kManualRelocation || search_window_mode == kTracking) {
    constexpr double kCoarseAngularStep = 0.03;
    search_parameters.angular_perturbation_step_size = kCoarseAngularStep;
    search_parameters.num_angular_perturbations =
        std::ceil(angular_search_window / kCoarseAngularStep);
    search_parameters.num_scans =
        2 * search_parameters.num_angular_perturbations + 1;
    search_parameters.linear_bounds.clear();
    const int num_linear_perturbations =
        std::ceil(linear_search_window / search_parameters.resolution);
    search_parameters.linear_bounds.assign(
        search_parameters.num_scans,
        SearchParameters::LinearBounds{-num_linear_perturbations,
                                       num_linear_perturbations,
                                       -num_linear_perturbations,
                                       num_linear_perturbations});
  }

  // Step: 2 生成按照不同角度旋转后的点云集合
  const std::vector<sensor::PointCloud> rotated_scans =
      GenerateRotatedScans(rotated_point_cloud, search_parameters);

  // Step: 3 将旋转后的点云集合按照预测出的平移量进行平移, 获取平移后的点在地图中的索引
  const std::vector<DiscreteScan2D> discrete_scans = DiscretizeScans(
      grid.limits(), rotated_scans,
      Eigen::Translation2f(initial_pose_estimate.translation().x(),
                           initial_pose_estimate.translation().y()));

  // Step: 4 生成所有的候选解
  std::vector<Candidate2D> candidates =
      GenerateExhaustiveSearchCandidates(search_parameters);

  // SearchParameters 使用方形平移窗口，四角欧氏距离可达 0.35 * sqrt(2)；
  // 角度候选数使用 ceil() 后也可能超过边界。候选评分前按最终位姿的
  // 欧氏平移和绝对角差再过滤一次，确保非局部搜索绝不返回硬上限之外的解。
  if (search_window_mode != kLocalMatch) {
    candidates.erase(
        std::remove_if(candidates.begin(), candidates.end(),
                       [linear_search_window, angular_search_window](const Candidate2D& candidate) {
                         return std::hypot(candidate.x, candidate.y) >
                                    std::min(kMaxNonLocalTranslation, linear_search_window) +
                                        kSearchLimitEpsilon ||
                                std::abs(candidate.orientation) >
                                    std::min(kMaxNonLocalOrientation, angular_search_window) +
                                        kSearchLimitEpsilon;
                       }),
        candidates.end());
    CHECK(!candidates.empty());
  }

  // Step: 5 计算所有候选解的加权得分
  ScoreCandidates(grid, discrete_scans, search_parameters, &candidates,
                  is_score_for_global_search);

  // Step: 6 获取最优解
  const Candidate2D& best_candidate =
      *std::max_element(candidates.begin(), candidates.end());

  // Step: 7 将计算出的偏差量加上原始位姿获得校正后的位姿
  *pose_estimate = transform::Rigid2d(
      {initial_pose_estimate.translation().x() + best_candidate.x,
       initial_pose_estimate.translation().y() + best_candidate.y},
      initial_rotation * Eigen::Rotation2Dd(best_candidate.orientation));
  return best_candidate.score;
}

// 在给定位姿处对点云与栅格地图做单次打分
// (不搜索, 只评估该位姿本身的匹配分数)
// 用于全局匹配结果打分: 把匹配到的位姿在全局栅格地图上打分,
// 分数高说明当前帧与全局地图贴合好 (位置正确), 分数低说明位置可能丢失
double RealTimeCorrelativeScanMatcher2D::OneShotMatch(
    const transform::Rigid2d& initial_pose_estimate,
    const sensor::PointCloud& point_cloud, const Grid2D& grid) const {
  return OneShotMatchScore(initial_pose_estimate, point_cloud, grid).score;
}

MatchScore RealTimeCorrelativeScanMatcher2D::OneShotMatchScore(
    const transform::Rigid2d& initial_pose_estimate,
    const sensor::PointCloud& point_cloud, const Grid2D& grid) const {
  MatchScore result;
  if (point_cloud.empty() || grid.GetGridType() != GridType::PROBABILITY_GRID) {
    return result;
  }

  const auto& probability_grid = static_cast<const ProbabilityGrid&>(grid);
  const sensor::PointCloud point_cloud_in_map =
      sensor::TransformPointCloud(point_cloud,
                                  transform::Embed3D(initial_pose_estimate)
                                      .cast<float>());
  const auto& limits = probability_grid.limits();
  constexpr float kOccupiedProbability = 0.55f;
  constexpr float kFreeProbability = 0.45f;

  std::size_t occupied_count = 0;
  std::size_t free_count = 0;
  std::size_t known_count = 0;
  std::size_t unknown_or_outside_count = 0;
  for (const auto& point : point_cloud_in_map) {
    const Eigen::Array2i center = limits.GetCellIndex(point.position.head<2>());
    if (!limits.Contains(center)) {
      ++unknown_or_outside_count;
      continue;
    }

    // Allow a one-cell offset for laser endpoint quantization and slight yaw
    // error. The test remains on the original map, so free-space information is
    // not destroyed by an inflated copy.
    bool occupied_hit = false;
    for (int dx = -1; dx <= 1 && !occupied_hit; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const Eigen::Array2i neighbour(center.x() + dx, center.y() + dy);
        if (limits.Contains(neighbour) && probability_grid.IsKnown(neighbour) &&
            probability_grid.GetProbability(neighbour) >=
                kOccupiedProbability) {
          occupied_hit = true;
          break;
        }
      }
    }
    if (occupied_hit) {
      ++occupied_count;
      ++known_count;
      continue;
    }

    if (!probability_grid.IsKnown(center)) {
      ++unknown_or_outside_count;
      continue;
    }
    ++known_count;
    if (probability_grid.GetProbability(center) <= kFreeProbability) {
      ++free_count;
    }
  }

  const double num_points = static_cast<double>(point_cloud.size());
  result.occupied_ratio = occupied_count / num_points;
  result.free_ratio = free_count / num_points;
  result.known_ratio = known_count / num_points;
  result.unknown_or_outside_ratio = unknown_or_outside_count / num_points;
  result.score = result.occupied_ratio - 0.75 * result.free_ratio -
                 0.35 * result.unknown_or_outside_ratio;

  constexpr double kMinKnownRatio = 0.25;
  constexpr double kMinOccupiedRatio = 0.20;
  constexpr double kMaxFreeRatio = 0.30;
  constexpr double kMinScore = 0.05;
  result.valid = result.known_ratio >= kMinKnownRatio &&
                 result.occupied_ratio >= kMinOccupiedRatio &&
                 result.free_ratio <= kMaxFreeRatio &&
                 result.score >= kMinScore;
  if (!result.valid) {
    result.score = 0.;
  }
  return result;
}

// 计算所有候选解的加权得分
void RealTimeCorrelativeScanMatcher2D::ScoreCandidates(
    const Grid2D& grid, const std::vector<DiscreteScan2D>& discrete_scans,
    const SearchParameters& search_parameters,
    std::vector<Candidate2D>* const candidates,
    bool is_score_for_global_search) const {
  // 手动重定位/全局搜索打分时, 平移和旋转惩罚权重调小,
  // 让分数主要反映点云与地图的贴合度 (大窗口搜索偏移本来就大)
  const double translation_delta_cost_weight =
      is_score_for_global_search
          ? 0.001
          : options_.translation_delta_cost_weight();
  const double rotation_delta_cost_weight =
      is_score_for_global_search ? 0.001 : options_.rotation_delta_cost_weight();

  for (Candidate2D& candidate : *candidates) {
    switch (grid.GetGridType()) {
      case GridType::PROBABILITY_GRID:
        candidate.score = ComputeCandidateScore(
            static_cast<const ProbabilityGrid&>(grid),
            discrete_scans[candidate.scan_index], candidate.x_index_offset,
            candidate.y_index_offset);
        break;
      case GridType::TSDF:
        candidate.score = ComputeCandidateScore(
            static_cast<const TSDF2D&>(grid),
            discrete_scans[candidate.scan_index], candidate.x_index_offset,
            candidate.y_index_offset);
        break;
    }
    // 对得分进行加权
    candidate.score *=
        std::exp(-common::Pow2(std::hypot(candidate.x, candidate.y) *
                                   translation_delta_cost_weight +
                               std::abs(candidate.orientation) *
                                   rotation_delta_cost_weight));
  }
}

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer
