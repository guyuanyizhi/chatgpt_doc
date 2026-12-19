#ifndef CARTOGRAPHER_MAPPING_SOFT_POSE_SEARCH_H_
#define CARTOGRAPHER_MAPPING_SOFT_POSE_SEARCH_H_
#include <memory>
#include "absl/types/optional.h"
#include "cartographer/common/time.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/proto/local_trajectory_builder_options_2d.pb.h"
#include "cartographer/sensor/range_data.h"

namespace cartographer {
namespace mapping {
class LocalTrajectoryBuilder2D;

// Single request, driven serially by immutable snapshots of live local SLAM.
// Returns map_from_local only after the regular global lock checks succeed.
class SoftPoseSearch {
 public:
  SoftPoseSearch(const proto::LocalTrajectoryBuilderOptions2D& options,
                 std::shared_ptr<const ProbabilityGrid> grid,
                 const transform::Rigid3d& click);
  ~SoftPoseSearch();
  absl::optional<transform::Rigid3d> Observe(
      common::Time time, const transform::Rigid3d& local_pose,
      const sensor::RangeData& range_data_in_local);
 private:
  std::unique_ptr<LocalTrajectoryBuilder2D> matcher_;
  transform::Rigid3d click_;
  absl::optional<transform::Rigid2d> anchor_;
  absl::optional<common::Time> last_;
};
}  // namespace mapping
}  // namespace cartographer
#endif
