#ifndef CARTOGRAPHER_MAPPING_INTERNAL_2D_LOCALIZATION_CHECKS_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_2D_LOCALIZATION_CHECKS_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace mapping {
namespace localization_checks {

inline transform::Rigid2d ConstrainWeakAxis(const transform::Rigid2d& prediction,
                                           const transform::Rigid2d& scan,
                                           const Eigen::Vector2d& axis) {
  const Eigen::Vector2d correction = scan.translation() - prediction.translation();
  return transform::Rigid2d(scan.translation() - axis * axis.dot(correction),
                            scan.rotation().angle());
}

// DDA in Cartographer's reversed (y,x) grid axes. Exclude the return surface
// and its one-cell quantization halo, not the intervening free space.
inline bool Blocked(const ProbabilityGrid& grid, const Eigen::Vector2d& start,
                    const Eigen::Vector2d& end,
                    Eigen::Array2i* first_hit = nullptr) {
  if (first_hit) *first_hit = Eigen::Array2i::Constant(-1);
  const auto& limits = grid.limits();
  const double r = limits.resolution();
  const Eigen::Vector2d uv = (limits.max() - start).reverse() / r;
  const Eigen::Vector2d step = (start - end).reverse() / r;
  const double length = step.norm();
  if (length <= 2.) return false;
  Eigen::Array2i cell = uv.array().floor().cast<int>();
  Eigen::Array2i direction;
  Eigen::Vector2d next, stride;
  for (int k = 0; k < 2; ++k) {
    direction[k] = step[k] > 0 ? 1 : -1;
    if (std::abs(step[k]) < 1e-12) {
      next[k] = stride[k] = std::numeric_limits<double>::infinity();
    } else {
      stride[k] = 1. / std::abs(step[k]);
      next[k] = (cell[k] + (direction[k] > 0 ? 1 : 0) - uv[k]) / step[k];
    }
  }
  const double stop = 1. - 1.5 / length;
  double t = 0.;
  while (t < stop) {
    if (!limits.Contains(cell)) return true;
    if (grid.IsKnown(cell) && grid.GetProbability(cell) >= .55f) {
      if (first_hit) *first_hit = cell;
      return true;
    }
    t = next.minCoeff();
    for (int k = 0; k < 2; ++k) {
      if (next[k] <= t) {
        cell[k] += direction[k];
        next[k] += stride[k];
      }
    }
  }
  return false;
}

// Require contiguous occupancy on both sides of a crossing. This is a
// geometric cue, not a semantic classification of a permanent wall.
inline bool OnLongSurface(const ProbabilityGrid& grid, const Eigen::Array2i& hit) {
  for (const Eigen::Array2i& axis : {Eigen::Array2i(1, 0), Eigen::Array2i(0, 1),
                                    Eigen::Array2i(1, 1), Eigen::Array2i(1, -1)}) {
    const int n = std::ceil(.4 / (grid.limits().resolution() *
                                  axis.cast<double>().matrix().norm()));
    bool continuous = true;
    for (int k = 1; k <= n && continuous; ++k) {
      for (int sign : {-1, 1}) {
        const Eigen::Array2i q = hit + (sign * k) * axis;
        if (!grid.limits().Contains(q) || !grid.IsKnown(q) ||
            grid.GetProbability(q) < .55f) {
          continuous = false;
          break;
        }
      }
    }
    if (continuous) return true;
  }
  return false;
}

inline bool ClearRays(const ProbabilityGrid& grid, const transform::Rigid2d& pose,
                      const sensor::PointCloud& cloud, const Eigen::Vector2d& laser) {
  const Eigen::Vector2d start = pose * laser;
  size_t blocked = 0, deep = 0, distinct = 0;
  Eigen::Array2i cells[3];
  for (const auto& p : cloud) {
    const Eigen::Vector2d end = pose * p.position.head<2>().cast<double>();
    Eigen::Array2i hit;
    if (!Blocked(grid, start, end, &hit)) continue;
    if (++blocked * 5 > cloud.size()) return false;
    if (!grid.limits().Contains(hit) ||
        (end - grid.limits().GetCellCenter(hit).cast<double>()).norm() < .30 ||
        !OnLongSurface(grid, hit)) continue;
    ++deep;
    size_t i = 0;
    while (i < distinct && !(cells[i] == hit).all()) ++i;
    if (i == distinct && distinct < 3) cells[distinct++] = hit;
    if (deep >= 6 && deep * 20 >= cloud.size() && distinct == 3) return false;
  }
  return !cloud.empty();
}

// Check repeated structures at all four warehouse aisle headings. A
// one-cell dilation is used only for proposing alternatives. Full scoring and
// free-space checks must pass before an alternative can veto the match.
class AliasIndex {
 public:
  // Repeated /initialpose creates new trajectory builders for the same
  // immutable grid. Avoid retaining a second map-sized buffer per builder.
  static std::shared_ptr<const AliasIndex> ForGrid(
      const std::shared_ptr<const ProbabilityGrid>& grid) {
    static std::mutex mutex;
    static std::weak_ptr<const ProbabilityGrid> previous_grid;
    static std::weak_ptr<const AliasIndex> previous_index;
    std::lock_guard<std::mutex> lock(mutex);
    if (previous_grid.lock() == grid) {
      if (auto cached = previous_index.lock()) return cached;
    }
    auto index = std::make_shared<AliasIndex>();
    index->Build(*grid);
    previous_grid = grid;
    previous_index = index;
    return index;
  }

  void Build(const ProbabilityGrid& grid) {
    const auto size = grid.limits().cell_limits();
    rows_ = size.num_x_cells;
    cols_ = size.num_y_cells;
    near_.assign(static_cast<size_t>(rows_) * cols_, 0);
    occupied_.clear();
    for (int y = 0; y < cols_; ++y) {
      for (int x = 0; x < rows_; ++x) {
        const Eigen::Array2i cell(x, y);
        if (!grid.IsKnown(cell) || grid.GetProbability(cell) < .55f) continue;
        occupied_.push_back(cell);
        for (int i = std::max(0,x-1); i <= std::min(rows_-1,x+1); ++i)
          for (int j = std::max(0,y-1); j <= std::min(cols_-1,y+1); ++j)
            near_[j*rows_+i] = 1;
      }
    }
  }

  template <typename Score>
  bool Ambiguous(const ProbabilityGrid& grid, const transform::Rigid2d& pose,
                 const sensor::PointCloud& cloud, double score, Score verify) const {
    if (cloud.size() < 16) return true;
    const auto& limits = grid.limits();
    const double r = limits.resolution();
    const auto base = limits.GetCellIndex(pose.translation().cast<float>());
    for (int turn : {0, 2, 1, -1}) {
      const double heading = pose.rotation().angle() + turn * (M_PI / 2.);
      const transform::Rigid2d rotated(pose.translation(), heading);
      Eigen::Array2i hits[16];
      for (size_t i = 0; i < 16; ++i) {
        const Eigen::Vector2d p =
            rotated * cloud[i * cloud.size() / 16].position.head<2>().cast<double>();
        hits[i] = limits.GetCellIndex(p.cast<float>());
      }
      // Multiple anchors can propose exactly the same pose. Count it once.
      Eigen::Array2i checked[32];
      int verified = 0;
      for (int anchor : {0,5,10}) {
        for (const auto& cell : occupied_) {
          const Eigen::Array2i shift = cell - hits[anchor];
          if (turn == 0 && shift.cast<double>().matrix().squaredNorm()*r*r < .64)
            continue;
          const Eigen::Array2i center = base + shift;
          if (!limits.Contains(center) || near_[center.y()*rows_+center.x()]) continue;
          int misses = 0;
          for (const auto& h : hits) {
            const Eigen::Array2i q = h + shift;
            if ((!limits.Contains(q) || !near_[q.y()*rows_+q.x()]) && ++misses > 5)
              break;
          }
          if (misses > 5) continue;
          // Bound expensive full-cloud evaluations in highly repetitive maps.
          bool duplicate = false;
          for (int i = 0; i < verified; ++i) {
            if ((checked[i] == shift).all()) {
              duplicate = true;
              break;
            }
          }
          if (duplicate) continue;
          if (verified == 32) return true;
          checked[verified++] = shift;
          const transform::Rigid2d alternative(
              pose.translation() - r * Eigen::Vector2d(shift.y(),shift.x()),
              heading);
          if (verify(alternative, score)) return true;
        }
      }
    }
    return false;
  }

 private:
  int rows_ = 0, cols_ = 0;
  std::vector<unsigned char> near_;
  std::vector<Eigen::Array2i> occupied_;
};
}  // namespace localization_checks
}  // namespace mapping
}  // namespace cartographer
#endif
