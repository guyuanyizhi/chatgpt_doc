#pragma once

#include <cmath>
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace mapping {

struct TailDelta {
  double meters;
  double degrees;
  bool warning() const { return meters >= .08 || degrees >= 3.; }
  bool severe() const { return meters >= .15 || degrees >= 3.; }
};

// Relative transforms remove any common change in the global frame.
inline TailDelta CompareSubmapPair(const transform::Rigid2d& before_a,
                                   const transform::Rigid2d& before_b,
                                   const transform::Rigid2d& after_a,
                                   const transform::Rigid2d& after_b) {
  const auto change = (before_a.inverse() * before_b).inverse() *
                      (after_a.inverse() * after_b);
  return {change.translation().norm(),
          std::abs(change.normalized_angle()) * 180. / std::acos(-1.)};
}

}  // namespace mapping
}  // namespace cartographer
