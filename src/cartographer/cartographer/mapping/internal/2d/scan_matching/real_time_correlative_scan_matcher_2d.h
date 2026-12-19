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

#ifndef CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_REAL_TIME_CORRELATIVE_SCAN_MATCHER_2D_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_REAL_TIME_CORRELATIVE_SCAN_MATCHER_2D_H_

// This is an implementation of the algorithm described in "Real-Time
// Correlative Scan Matching" by Olson.
//
// The correlative scan matching algorithm is exhaustively evaluating the scan
// matching search space. As described by the paper, the basic steps are:
//
// 1) Evaluate the probability p(z|xi, m) over the entire 3D search window using
// the low-resolution table.
// 2) Find the best voxel in the low-resolution 3D space that has not already
// been considered. Denote this value as Li. If Li < Hbest, terminate: Hbest is
// the best scan matching alignment.
// 3) Evaluate the search volume inside voxel i using the high resolution table.
// Suppose the log-likelihood of this voxel is Hi. Note that Hi <= Li since the
// low-resolution map overestimates the log likelihoods. If Hi > Hbest, set
// Hbest = Hi.
//
// This can be made even faster by transforming the scan exactly once over some
// discretized range.

#include <iostream>
#include <memory>
#include <vector>

#include "Eigen/Core"
#include "cartographer/mapping/2d/grid_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/correlative_scan_matcher_2d.h"
#include "cartographer/mapping/proto/scan_matching/real_time_correlative_scan_matcher_options.pb.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {

// Structural scan-match score for fixed-pose validation.
// Unlike the raw average probability used by the correlative search, this score
// explicitly distinguishes occupied, free, unknown and out-of-map endpoints.
struct MatchScore {
  double score = 0.;
  double known_ratio = 0.;
  double occupied_ratio = 0.;
  double free_ratio = 0.;
  double unknown_or_outside_ratio = 1.;
  bool valid = false;
};

// An implementation of "Real-Time Correlative Scan Matching" by Olson.
class RealTimeCorrelativeScanMatcher2D {
 public:
  explicit RealTimeCorrelativeScanMatcher2D(
      const proto::RealTimeCorrelativeScanMatcherOptions& options);

  RealTimeCorrelativeScanMatcher2D(const RealTimeCorrelativeScanMatcher2D&) =
      delete;
  RealTimeCorrelativeScanMatcher2D& operator=(
      const RealTimeCorrelativeScanMatcher2D&) = delete;

  // Aligns 'point_cloud' within the 'grid' given an
  // 'initial_pose_estimate' then updates 'pose_estimate' with the result and
  // returns the score.
  //
  // search_window_mode 控制暴力搜索窗口大小 (默认局部匹配窗口)。
  // 所有非局部模式均硬限制为 0.35 m / ±0.52 rad；kWideRange 和
  // kExtraWideRange 仅为兼容旧调用保留，不再扩大窗口。
  enum SearchWindowMode {
    kLocalMatch = 0,
    kManualRelocation = 1,
    kMotionExceeded = 2,
    kTracking = 3,
    kWideRange = 5,        // 兼容旧调用；等同 0.35 m / ±0.52 rad
    kExtraWideRange = 6,   // 兼容旧调用；等同 0.35 m / ±0.52 rad
  };
  double Match(const transform::Rigid2d& initial_pose_estimate,
               const sensor::PointCloud& point_cloud, const Grid2D& grid,
               transform::Rigid2d* pose_estimate,
               SearchWindowMode search_window_mode = kLocalMatch) const;

  // 在给定位姿处对点云与栅格地图做单次打分
  // (不搜索, 只评估该位姿的匹配分数), 用于全局/局部匹配分数对比
  double OneShotMatch(const transform::Rigid2d& initial_pose_estimate,
                      const sensor::PointCloud& point_cloud,
                      const Grid2D& grid) const;

  // Scores a fixed pose without searching. A one-cell occupied-neighbour
  // tolerance is used, but free/unknown/outside endpoints still reduce the
  // score. The result is marked invalid when the scan does not contain enough
  // structural evidence to validate a localization result.
  MatchScore OneShotMatchScore(
      const transform::Rigid2d& initial_pose_estimate,
      const sensor::PointCloud& point_cloud, const Grid2D& grid) const;

  // Computes the score for each Candidate2D in a collection. The cost is
  // computed as the sum of probabilities or normalized TSD values, different
  // from the Ceres CostFunctions: http://ceres-solver.org/modeling.html
  //
  // Visible for testing.
  // is_score_for_global_search=true 时把平移/旋转惩罚权重调小,
  // 让大窗口暴力搜索 (手动重定位/全局搜索) 的分数主要反映点云与地图的贴合度
  void ScoreCandidates(const Grid2D& grid,
                       const std::vector<DiscreteScan2D>& discrete_scans,
                       const SearchParameters& search_parameters,
                       std::vector<Candidate2D>* candidates,
                       bool is_score_for_global_search = false) const;

 private:
  std::vector<Candidate2D> GenerateExhaustiveSearchCandidates(
      const SearchParameters& search_parameters) const;

  const proto::RealTimeCorrelativeScanMatcherOptions options_;
};

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer

#endif  // CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_REAL_TIME_CORRELATIVE_SCAN_MATCHER_2D_H_
