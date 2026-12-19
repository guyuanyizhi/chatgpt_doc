#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <unordered_set>
#include "cartographer/common/time.h"
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace mapping {

// Evidence is private to one trajectory. No lookup in a global grid, even
// indirectly, so that local tracking also works in changed and hard-mode areas.
class TransientReturns {
  using Cells = std::unordered_set<uint64_t>;
  static uint64_t Key(int x, int y) {
    return (uint64_t(uint32_t(x)) << 32) | uint32_t(y);
  }

 public:
  void Remember(common::Time time, const transform::Rigid2d& pose,
                const sensor::PointCloud& raw) {
    if (!frames_.empty() && time <= frames_.back().time) return;
    if (frames_.size() == 3) frames_.pop_front();
    frames_.push_back({time, {}});
    for (const auto& hit : raw) {
      const auto p = pose * hit.position.head<2>().cast<double>();
      frames_.back().cells.insert(Key(std::floor(p.x()*10), std::floor(p.y()*10)));
    }
  }

  bool Suspect(common::Time time, const Grid2D& grid, const Eigen::Vector2d& p) const {
    if (grid.GetGridType() != GridType::PROBABILITY_GRID) return false;
    const auto& map = static_cast<const ProbabilityGrid&>(grid);
    const auto cell = map.limits().GetCellIndex(p.cast<float>());
    if (!map.limits().Contains(cell) || !map.IsKnown(cell) ||
        map.GetProbability(cell) >= .5f) return false;
    for (int x = -1; x <= 1; ++x)
      for (int y = -1; y <= 1; ++y) {
        const Eigen::Array2i c = cell + Eigen::Array2i(x,y);
        if (map.limits().Contains(c) && map.IsKnown(c) &&
            map.GetProbability(c) >= .55f) return false;
      }
    // Repeated returns in previously free space may be new stationary stock.
    const int x = std::floor(p.x()*10), y = std::floor(p.y()*10);
    int support = 0;
    for (const auto& frame : frames_) {
      if (time <= frame.time || common::ToSeconds(time - frame.time) > .6) continue;
      bool found = false;
      for (int i = -1; i <= 1 && !found; ++i)
        for (int j = -1; j <= 1 && !found; ++j)
          found = frame.cells.count(Key(x+i,y+j));
      if (found && ++support >= 2) return false;
    }
    return true;
  }

 private:
  struct Frame { common::Time time; Cells cells; };
  std::deque<Frame> frames_;
};

class SceneWindow {
 public:
  // Three time-separated observations, including frames without graph nodes.
  const char* Observe(common::Time time, double local, double global,
                      double known, bool reliable) {
    if (!reliable || known < .60 || local < .55) {
      nodes_.clear();
      return "UNKNOWN";
    }
    if (!nodes_.empty()) {
      const double dt = common::ToSeconds(time - nodes_.back().time);
      if (dt < 0. || dt > .8) nodes_.clear();
    }
    if (nodes_.empty() || common::ToSeconds(time - nodes_.back().time) >= .25) {
      nodes_.push_back({time, global});
      if (nodes_.size() > 3) nodes_.pop_front();
    }
    if (nodes_.size() < 3) return "COLLECTING";
    bool low = global < .25, high = global >= .45;
    for (const auto& n : nodes_) {
      low &= n.score < .25;
      high &= n.score >= .45;
    }
    return low ? "CHANGE_SUSPECTED" : high ? "CONSISTENT" : "UNCERTAIN";
  }
  size_t size() const { return nodes_.size(); }
 private:
  struct Node { common::Time time; double score; };
  std::deque<Node> nodes_;
};
}  // namespace mapping
}  // namespace cartographer
