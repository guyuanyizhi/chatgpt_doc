#pragma once
#include "grid.hpp"
namespace senad {
struct Constraint {
  int i, j;
  Pose z;
  bool loop;
};
// Keep GTSAM headers out of the ROS and scan matching translation units.
class Incremental {
  struct Impl;
  std::unique_ptr<Impl> impl;

public:
  Incremental();
  ~Incremental();
  Incremental(Incremental &&) noexcept;
  Incremental &operator=(Incremental &&) noexcept;
  void clear();
  size_t factors() const;
  bool update(std::vector<Pose> &poses, const std::vector<Constraint> &edges);
};
} // namespace senad
