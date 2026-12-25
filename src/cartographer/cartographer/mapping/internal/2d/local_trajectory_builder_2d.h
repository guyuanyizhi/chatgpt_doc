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

#ifndef CARTOGRAPHER_MAPPING_INTERNAL_2D_LOCAL_TRAJECTORY_BUILDER_2D_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_2D_LOCAL_TRAJECTORY_BUILDER_2D_H_

#include <atomic>
#include <string>
#include "cartographer/mapping/internal/2d/scene_monitor.h"
#include <chrono>
#include <memory>

#include "cartographer/common/time.h"
#include "cartographer/mapping/internal/2d/localization_checks.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/2d/submap_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/real_time_correlative_scan_matcher_2d.h"
#include "cartographer/mapping/internal/motion_filter.h"
#include "cartographer/mapping/internal/range_data_collator.h"
#include "cartographer/mapping/pose_extrapolator.h"
#include "cartographer/mapping/proto/local_trajectory_builder_options_2d.pb.h"
#include "cartographer/metrics/family_factory.h"
#include "cartographer/sensor/imu_data.h"
#include "cartographer/sensor/internal/voxel_filter.h"
#include "cartographer/sensor/odometry_data.h"
#include "cartographer/sensor/range_data.h"
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace mapping {

class RelocationField;

// Wires up the local SLAM stack (i.e. pose extrapolator, scan matching, etc.)
// without loop closure.
// TODO(gaschler): Add test for this class similar to the 3D test.
class LocalTrajectoryBuilder2D {
 public:
  // 将点云插入到地图后的result
  struct InsertionResult {
    std::shared_ptr<const TrajectoryNode::Data> constant_data;
    std::vector<std::shared_ptr<const Submap2D>> insertion_submaps; // 最多只有2个子图的指针
  };
  // 扫描匹配的result
  struct MatchingResult {
    common::Time time;
    transform::Rigid3d local_pose;
    sensor::RangeData range_data_in_local; // 经过扫描匹配之后位姿校准之后的雷达数据
    // 'nullptr' if dropped by the motion filter.
    std::unique_ptr<const InsertionResult> insertion_result;
  };

  explicit LocalTrajectoryBuilder2D(
      const proto::LocalTrajectoryBuilderOptions2D& options,
      const std::vector<std::string>& expected_range_sensor_ids);
  ~LocalTrajectoryBuilder2D();

  LocalTrajectoryBuilder2D(const LocalTrajectoryBuilder2D&) = delete;
  LocalTrajectoryBuilder2D& operator=(const LocalTrajectoryBuilder2D&) = delete;

  // Returns 'MatchingResult' when range data accumulation completed,
  // otherwise 'nullptr'. Range data must be approximately horizontal
  // for 2D SLAM. `TimedPointCloudData::time` is when the last point in
  // `range_data` was acquired, `TimedPointCloudData::ranges` contains the
  // relative time of point with respect to `TimedPointCloudData::time`.
  // locale_in_global 是 local frame 到 global frame 的变换,
  // 由 GlobalTrajectoryBuilder 从 pose_graph 查询, 供全局定位匹配使用
  std::unique_ptr<MatchingResult> AddRangeData(
      const std::string& sensor_id, const transform::Rigid3d& locale_in_global,
      const sensor::TimedPointCloudData& range_data);
  void AddImuData(const sensor::ImuData& imu_data);
  void AddOdometryData(const sensor::OdometryData& odometry_data);

  // 重定位时设置绝对位姿, 下一次扫描匹配直接用该位姿
  // (覆盖 extrapolator 的预测), 防止新轨迹从错误预测起步漂移
  // relocation_global_target: 用户点击位置的 map 系绝对位姿,
  // 重定位搜索中心基于该位姿和局部运动增量计算。
  void SetPose(const transform::Rigid3d& pose,
               const transform::Rigid3d& relocation_global_target);

  // 设置全局栅格地图 (由外部加载的 PGM 转换而来),
  // 用于全局定位. 每帧点云在全局地图上小窗搜索并结构化打分,
  // 达到阈值的单帧结果只进入候选; 连续多个搜索帧稳定一致后才锁定.
  // 未锁定或验证失败时仅外推，不写入活动子图。
  void SetGlobalMap(std::shared_ptr<const ProbabilityGrid> global_map);

  void EnableLocalOnly() {
    local_only_ = true;
    ResetRolling();
  }
  std::string MatchDiagnostics() const {
    auto snapshot = std::atomic_load(&diagnostics_);
    return snapshot ? *snapshot : "";
  }
  const char* TrackingState() const { return tracking_state_.load(); }
  int GlobalSearches() const { return global_searches_; }
  int LocalUpdates() const { return local_updates_; }

  static void RegisterMetrics(metrics::FamilyFactory* family_factory);

 private:
  std::unique_ptr<MatchingResult> AddAccumulatedRangeData(
      common::Time time, const transform::Rigid3d& locale_in_global,
      const sensor::RangeData& gravity_aligned_range_data,
      const transform::Rigid3d& gravity_alignment,
      const absl::optional<common::Duration>& sensor_duration);
  sensor::RangeData TransformToGravityAlignedFrameAndFilter(
      const transform::Rigid3f& transform_to_gravity_aligned_frame,
      const sensor::RangeData& range_data) const;
  std::unique_ptr<InsertionResult> InsertIntoSubmap(
      common::Time time, const sensor::RangeData& range_data_in_local,
      const sensor::PointCloud& filtered_gravity_aligned_point_cloud,
      const transform::Rigid3d& pose_estimate,
      const Eigen::Quaterniond& gravity_alignment);

  // Scan matches 'filtered_gravity_aligned_point_cloud' and returns the
  // observed pose, or nullptr on failure.
  // locale_in_global 是 local frame 到 global frame 的变换,
  // 全局匹配时把 local 系位姿转到 global 系在全局栅格地图上匹配打分
  std::unique_ptr<transform::Rigid2d> ScanMatch(
      common::Time time, const transform::Rigid2d& pose_prediction,
      const transform::Rigid3d& locale_in_global,
      const sensor::PointCloud& filtered_gravity_aligned_point_cloud);

  // 全局定位匹配. 有全局栅格地图时, 把 local 系预测位姿转到
  // global 系, 在全局地图上暴力搜索 + Ceres 精匹配 + OneShotMatch 打分,
  // 达到 global_max_score_ 的帧进入连续稳定候选; 候选确认后返回全局位姿
  // (转回 local 系), 未确认或验证失败时返回 nullptr, 由调用方退回局部匹配.
  // 全局搜索结果只用于全局定位本身, 不会作为局部 submap 匹配的初值.
  std::unique_ptr<transform::Rigid2d> TryGlobalMatch(
      const transform::Rigid2d& pose_prediction,
      const transform::Rigid3d& locale_in_global,
      const sensor::PointCloud& filtered_gravity_aligned_point_cloud);

  // 记录一次全局验证失败; 已锁定时连续失败达到阈值会解除锁定,
  // 并清空稳定候选以便重新搜索确认.
  void RegisterGlobalMatchFailure();

  // 动态障碍物剔除: 把点云转到 global 系, 若点在全局栅格地图上占用概率
  // 低于阈值 (不在静态地图上), 判为动态障碍物并剔除.
  // 返回剔除后的点云; 若剔除后点数不足一半, 返回原有点云 (防过度剔除).
  // 双判断: 局部地图与全局地图都空闲才判动态,
  // 避免位姿轻微偏差时把正常点误删 (local 阈值 0.6 / global 阈值 0.5)
  sensor::PointCloud RemoveDynamicPoints(
      const sensor::PointCloud& filtered_gravity_aligned_point_cloud,
      const transform::Rigid3d& locale_in_global,
      const transform::Rigid2d& pose_prediction,
      const Grid2D* local_grid) const;

  // Lazily constructs a PoseExtrapolator.
  void InitializeExtrapolator(common::Time time);

  const proto::LocalTrajectoryBuilderOptions2D options_;
  ActiveSubmaps2D active_submaps_;

  // Disposable local maps never enter the pose graph. Motion prediction
  // stays in their continuous frame, even during an absolute correction.
  std::unique_ptr<ActiveSubmaps2D> rolling_;
  std::unique_ptr<MotionFilter> rolling_filter_;
  transform::Rigid2d graph_from_rolling_ = transform::Rigid2d::Identity();
  double blend_duration_ = 0.;
  double rival_score_ = -1.;
  absl::optional<transform::Rigid2d> conflict_anchor_;
  double alignment_progress_ = 0.;
  absl::optional<transform::Rigid2d> target_transform_;
  absl::optional<common::Time> last_search_, last_fix_;
  transform::Rigid2d last_search_pose_ = transform::Rigid2d::Identity();
  double last_coarse_score_ = -1.;
  std::shared_ptr<const RelocationField> field_;
  bool field_seed_ = false;
  bool last_used_map_seed_ = false;
  int rejected_local_ = 0, global_searches_ = 0, local_updates_ = 0;
  bool ambiguous_ = false;
  double distance_without_fix_ = 0.;
  absl::optional<transform::Rigid2d> previous_local_;
  TransientReturns transient_;
  SceneWindow scene_;
  std::shared_ptr<const std::string> diagnostics_;
  bool local_only_ = false;
  std::atomic<const char*> tracking_state_{"INITIALIZING"};

  void ResetRolling();
  transform::Rigid2d FuseGlobal(common::Time time,
      const transform::Rigid2d& local, const transform::Rigid3d& local_to_map,
      const sensor::PointCloud& cloud, bool* verified);


  MotionFilter motion_filter_;
  scan_matching::RealTimeCorrelativeScanMatcher2D
      real_time_correlative_scan_matcher_;
  scan_matching::CeresScanMatcher2D ceres_scan_matcher_;

  std::unique_ptr<PoseExtrapolator> extrapolator_;

  int num_accumulated_ = 0;
  sensor::RangeData accumulated_range_data_;

  absl::optional<std::chrono::steady_clock::time_point> last_wall_time_;
  absl::optional<double> last_thread_cpu_time_seconds_;
  absl::optional<common::Time> last_sensor_time_;

  // 重定位设置的目标绝对位姿 (local 系), >0 表示待生效
  transform::Rigid3d set_pose_ = transform::Rigid3d::Identity();
  bool pending_set_pose_ = false;
  // 手动重定位锁定标志: 重定位后持续在固定上限窗口搜索, 直到全局候选
  // 连续稳定并锁定. 窗口始终不超过 SearchWindowMode 的硬上限.
  bool relocation_active_ = false;
  // 重定位时用户点击位置的 map 系绝对位姿 (全局搜索中心锚定点)
  transform::Rigid3d relocation_global_target_ =
      transform::Rigid3d::Identity();

  // ==================== 重定位强制插数据 ====================
  // 重定位刚开始时, 新轨迹子图需要快速累积数据 (max_num_range_data
  // = 50): SetPose 后前 50 帧跳过 motion filter 强制插入 (位姿固定时
  // motion filter 判"没移动"会挡掉所有插入, 子图空 -> 局部匹配无约束).
  // 累计 50 帧后恢复 motion filter 正常过滤.
  bool simular_valid_ = true;
  int force_insert_remaining_ = 0;

  // ==================== 全局定位 ====================
  // 全局栅格地图 (由 PGM 转换加载), 非空时每帧先尝试全局匹配打分
  std::shared_ptr<const ProbabilityGrid> global_map_ = nullptr;
  // 全局匹配结构化分数阈值: occupied/free/unknown 分别贡献/扣分,
  // 分数 >= 该值且 MatchScore.valid 时才进入稳定确认流程.
  double global_max_score_ = 0.25;
  // 全局匹配是否已激活 (分数超过阈值后持续用全局匹配维持位置)
  std::shared_ptr<const localization_checks::AliasIndex> alias_index_;
  Eigen::Vector2d laser_origin_ = Eigen::Vector2d::Zero();
  bool is_global_match_ = false;
  absl::optional<common::Time> last_matching_time_;
  // 最近一次全局匹配得分 (供日志/调试)
  double global_match_score_ = 0.;

  // 手动重定位后的前 N 帧每帧全角度搜索 (秒响应锁定),
  // 之后降为每 5 帧一次 (点偏/持续失败时节流, 防 CPU 打满)
  static constexpr int kRelocationBurstFrames = 20;
  // 连续全局匹配失败次数. 已锁定时连续失败达到阈值才解锁.
  int global_search_fail_streak_ = 0;
  // Count actual PGM searches, not incoming scans.
  int global_search_frame_counter_ = 0;

  // 全局重定位锁定门控. 单帧高分只建立候选, 必须在连续搜索帧中保持
  // 位姿一致后才允许切换全局定位, 防止相似结构造成单帧跳变锁死.
  static constexpr int kGlobalLockStableFrames = 6;
  static constexpr double kGlobalLockPositionTolerance = 0.30;
  static constexpr double kGlobalLockAngularTolerance = 10. * M_PI / 180.;
  static constexpr int kGlobalSearchFailuresToUnlock = 3;
  absl::optional<transform::Rigid2d> stable_global_candidate_;
  transform::Rigid2d candidate_local_anchor_ = transform::Rigid2d::Identity();
  int stable_global_candidate_frames_ = 0;

  // ==================== 长走廊退化 ====================
  // 约束矩阵条件数超阈值时为 true (退化环境: 长走廊/空旷)
  bool is_long_corridor_ = false;
  // 连续处于退化的帧数（用于"位姿已退化为纯外推"的告警与降级判断）
  int consecutive_degenerate_frames_ = 0;

  // ==================== 位姿来源 (调试/防污染) ====================
  // 每帧 ScanMatch 结果来源: GLOBAL 全局定位 / LOCAL 局部匹配 /
  // EXTRAPOLATION 位姿外推 (保留位推). 供日志打印与上层决策.
  // EXTRAPOLATION 帧仍回喂 extrapolator 以推进预测队列, 但不写入 submap /
  // pose graph, 避免错误位姿和点云污染后续局部匹配.
  enum class PoseSource {
    kGlobal,
    kLocal,
    kExtrapolation,
  };
  PoseSource last_pose_source_ = PoseSource::kLocal;
  // 最近一次被采纳的位姿 (GLOBAL/LOCAL 匹配结果, local 系):
  // 全局/局部都失败时, 若位推 (odom 外推) 不可信 (重定位后新轨迹
  // 跟随 odom 飞), 用它保持位置 (避免位推污染 + 跟踪飞走)
  transform::Rigid2d last_accepted_pose_ =
      transform::Rigid2d::Identity();
  bool has_accepted_pose_ = false;

  RangeDataCollator range_data_collator_;
};

}  // namespace mapping
}  // namespace cartographer

#endif  // CARTOGRAPHER_MAPPING_INTERNAL_2D_LOCAL_TRAJECTORY_BUILDER_2D_H_
