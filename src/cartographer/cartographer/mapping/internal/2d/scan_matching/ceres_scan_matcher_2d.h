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

#ifndef CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_CERES_SCAN_MATCHER_2D_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_CERES_SCAN_MATCHER_2D_H_

#include <memory>
#include <vector>

#include "Eigen/Core"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/mapping/2d/grid_2d.h"
#include "cartographer/mapping/proto/scan_matching/ceres_scan_matcher_options_2d.pb.h"
#include "cartographer/sensor/point_cloud.h"
#include "ceres/ceres.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {

proto::CeresScanMatcherOptions2D CreateCeresScanMatcherOptions2D(
    common::LuaParameterDictionary* parameter_dictionary);

// Align scans with an existing map using Ceres.
class CeresScanMatcher2D {
 public:
  explicit CeresScanMatcher2D(const proto::CeresScanMatcherOptions2D& options);
  virtual ~CeresScanMatcher2D();

  CeresScanMatcher2D(const CeresScanMatcher2D&) = delete;
  CeresScanMatcher2D& operator=(const CeresScanMatcher2D&) = delete;

  // Aligns 'point_cloud' within the 'grid' given an
  // 'initial_pose_estimate' and returns a 'pose_estimate' and the solver
  // 'summary'.
  // 可选输出 'condition_number': 约束矩阵 J^T J 的条件数 (最大/最小特征值之比),
  // 退化信息（长走廊等约束不足的环境）。传 nullptr 则不计算。
  //
  // ⚠️ 只对**平移 2×2 块**做特征值分解：
  //   H 的平移项单位是 m²、旋转项是 rad²，混在一个 3×3 里求 λmin/λmax
  //   得到的比值没有物理意义（单位差异本身就有 ~25 倍），会让非退化场景
  //   也被判成退化。旋转的可观测性另外用 angular_condition 单独给出。
  struct DegeneracyInfo {
    bool valid = false;
    double lambda_min = 0.0;      // 平移块最小特征值 (m^-2)
    double lambda_max = 0.0;      // 平移块最大特征值
    double translation_condition = 0.0;   // λmax/λmin，越大越退化
    double angular_information = 0.0;     // H(2,2)，旋转方向的约束强度
    Eigen::Vector2d degenerate_direction = Eigen::Vector2d::UnitX();
  };

  // 用于判断匹配是否退化 (长走廊等约束不足的环境). 传 nullptr 则不计算.
  void Match(const Eigen::Vector2d& target_translation,
             const transform::Rigid2d& initial_pose_estimate,
             const sensor::PointCloud& point_cloud, const Grid2D& grid,
             transform::Rigid2d* pose_estimate,
             ceres::Solver::Summary* summary,
             DegeneracyInfo* degeneracy = nullptr) const;

 private:
  // 计算退化信息：H = JᵀJ 的**平移 2×2 块**特征值 + 退化方向。
  DegeneracyInfo ComputeDegeneracy(ceres::Problem& problem) const;

  const proto::CeresScanMatcherOptions2D options_;
  ceres::Solver::Options ceres_solver_options_;
};

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer

#endif  // CARTOGRAPHER_MAPPING_INTERNAL_2D_SCAN_MATCHING_CERES_SCAN_MATCHER_2D_H_
