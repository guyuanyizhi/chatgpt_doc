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

#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"

#include <limits>
#include <utility>
#include <vector>

#include "Eigen/Core"
#include "Eigen/Eigenvalues"
#include "cartographer/common/internal/ceres_solver_options.h"
#include "cartographer/common/lua_parameter_dictionary.h"
#include "cartographer/mapping/2d/grid_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/occupied_space_cost_function_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/rotation_delta_cost_functor_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/translation_delta_cost_functor_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/tsdf_match_cost_function_2d.h"
#include "cartographer/transform/transform.h"
#include "ceres/ceres.h"
#include "glog/logging.h"

namespace cartographer {
namespace mapping {
namespace scan_matching {

proto::CeresScanMatcherOptions2D CreateCeresScanMatcherOptions2D(
    common::LuaParameterDictionary* const parameter_dictionary) {
  proto::CeresScanMatcherOptions2D options;
  options.set_occupied_space_weight(
      parameter_dictionary->GetDouble("occupied_space_weight"));
  options.set_translation_weight(
      parameter_dictionary->GetDouble("translation_weight"));
  options.set_rotation_weight(
      parameter_dictionary->GetDouble("rotation_weight"));
  *options.mutable_ceres_solver_options() =
      common::CreateCeresSolverOptionsProto(
          parameter_dictionary->GetDictionary("ceres_solver_options").get());
  return options;
}

CeresScanMatcher2D::CeresScanMatcher2D(
    const proto::CeresScanMatcherOptions2D& options)
    : options_(options),
      ceres_solver_options_(
          common::CreateCeresSolverOptions(options.ceres_solver_options())) {
  ceres_solver_options_.linear_solver_type = ceres::DENSE_QR;
}

CeresScanMatcher2D::~CeresScanMatcher2D() {}

/**
 * @brief 基于Ceres的扫描匹配
 * 
 * @param[in] target_translation 预测出来的先验位置, 只有xy
 * @param[in] initial_pose_estimate (校正后的)先验位姿, 有xy与theta
 * @param[in] point_cloud 用于匹配的点云 点云的原点位于local坐标系原点
 * @param[in] grid 用于匹配的栅格地图
 * @param[out] pose_estimate 优化之后的位姿
 * @param[out] summary 
 */
void CeresScanMatcher2D::Match(const Eigen::Vector2d& target_translation,
                               const transform::Rigid2d& initial_pose_estimate,
                               const sensor::PointCloud& point_cloud,
                               const Grid2D& grid,
                               transform::Rigid2d* const pose_estimate,
                               ceres::Solver::Summary* const summary,
                               DegeneracyInfo* const degeneracy) const {
  double ceres_pose_estimate[3] = {initial_pose_estimate.translation().x(),
                                   initial_pose_estimate.translation().y(),
                                   initial_pose_estimate.rotation().angle()};
  ceres::Problem problem;

  // 地图部分的残差
  CHECK_GT(options_.occupied_space_weight(), 0.);
  switch (grid.GetGridType()) {
    case GridType::PROBABILITY_GRID:
      problem.AddResidualBlock(
          CreateOccupiedSpaceCostFunction2D(
              options_.occupied_space_weight() /
                  std::sqrt(static_cast<double>(point_cloud.size())),
              point_cloud, grid),
          nullptr /* loss function */, ceres_pose_estimate);
      break;
    case GridType::TSDF:
      problem.AddResidualBlock(
          CreateTSDFMatchCostFunction2D(
              options_.occupied_space_weight() /
                  std::sqrt(static_cast<double>(point_cloud.size())),
              point_cloud, static_cast<const TSDF2D&>(grid)),
          nullptr /* loss function */, ceres_pose_estimate);
      break;
  }

  // 平移的残差
  CHECK_GT(options_.translation_weight(), 0.);
  problem.AddResidualBlock(
      TranslationDeltaCostFunctor2D::CreateAutoDiffCostFunction(
          options_.translation_weight(), target_translation), // 平移的目标值, 没有使用校准后的平移
      nullptr /* loss function */, ceres_pose_estimate);      // 平移的初值

  // 旋转的残差, 固定了角度不变
  CHECK_GT(options_.rotation_weight(), 0.);
  problem.AddResidualBlock(
      RotationDeltaCostFunctor2D::CreateAutoDiffCostFunction(
          options_.rotation_weight(), ceres_pose_estimate[2]), // 角度的目标值
      nullptr /* loss function */, ceres_pose_estimate);       // 角度的初值

  // 根据配置进行求解
  ceres::Solve(ceres_solver_options_, &problem, summary);

  *pose_estimate = transform::Rigid2d(
      {ceres_pose_estimate[0], ceres_pose_estimate[1]}, ceres_pose_estimate[2]);

  // ==================== 退化判断: 约束矩阵条件数 (方案2) ====================
  // 求解后对 problem 求残差雅可比 J, 计算信息矩阵 H = J^T J (3x3),
  // 特征值比 (条件数) 反映各方向约束强弱:
  //   正常环境: 三个方向约束均衡, 条件数适中
  //   长走廊:   沿走廊方向约束弱 -> 最小特征值极小 -> 条件数巨大
  // 调用方根据条件数判断是否处于退化环境 (见 local_trajectory_builder_2d)
  if (degeneracy != nullptr) {
    *degeneracy = summary->IsSolutionUsable() ? ComputeDegeneracy(problem)
                                             : DegeneracyInfo{};
  }
}

// 计算残差雅可比 J 的信息矩阵 J^T J 的条件数 (最大/最小特征值之比)
CeresScanMatcher2D::DegeneracyInfo CeresScanMatcher2D::ComputeDegeneracy(
    ceres::Problem& problem) const {
  DegeneracyInfo info;

  // 求稀疏雅可比（行 = 残差数，列 = 参数数 3）
  ceres::CRSMatrix jacobian;
  if (!problem.Evaluate(ceres::Problem::EvaluateOptions(), nullptr, nullptr,
                        nullptr, &jacobian) || jacobian.num_rows <= 3) {
    return info;
  }

  // H = JᵀJ（3×3 稠密）。注意只统计前 3 列（xyθ）。
  //
  // 退化判据必须只看激光占用空间残差。问题末尾另外加入了平移先验
  // (2 个残差)和旋转先验 (1 个残差)，它们是里程计/姿态正则，不是环境
  // 几何约束；如果把它们计入 H，长走廊的弱轴会被先验人为补强，条件数
  // 会接近 1，导致退化处理永远不触发。残差块按 AddResidualBlock 顺序
  // 排列，因此去掉最后 3 行。
  constexpr int kTranslationPriorRows = 2;
  constexpr int kRotationPriorRows = 1;
  const int scan_rows = std::max(
      0, jacobian.num_rows - kTranslationPriorRows - kRotationPriorRows);
  Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
  for (int row = 0; row < scan_rows; ++row) {
    for (int a = jacobian.rows[row]; a < jacobian.rows[row + 1]; ++a) {
      const int ca = jacobian.cols[a];
      if (ca < 0 || ca >= 3) continue;
      for (int b = jacobian.rows[row]; b < jacobian.rows[row + 1]; ++b) {
        const int cb = jacobian.cols[b];
        if (cb < 0 || cb >= 3) continue;
        H(ca, cb) += jacobian.values[a] * jacobian.values[b];
      }
    }
  }

  // ★ 只对平移 2×2 块求特征值。
  //   H 的平移项单位是 m²、旋转项是 rad²，把两者混在一个 3×3 里求
  //   λmax/λmin 得到的是"单位差异"而不是"退化程度" —— 单位差异本身就有
  //   约 25 倍，非退化的房间也会被判成退化。
  // A featureless scan provides no preferred corridor direction.
  if (!H.allFinite() || H(0, 0) + H(1, 1) <= 1e-12) return info;
  const Eigen::Matrix2d H_xy = H.topLeftCorner<2, 2>();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> solver(H_xy);
  if (solver.info() != Eigen::Success) {
    return info;
  }
  info.valid = true;
  info.lambda_min = solver.eigenvalues()(0);
  info.lambda_max = solver.eigenvalues()(1);
  info.degenerate_direction = solver.eigenvectors().col(0).normalized();
  info.angular_information = H(2, 2);

  constexpr double kTiny = 1e-12;
  info.translation_condition =
      (info.lambda_min < kTiny)
          ? std::numeric_limits<double>::max()
          : info.lambda_max / info.lambda_min;
  return info;
}

}  // namespace scan_matching
}  // namespace mapping
}  // namespace cartographer
