#ifndef CARTOGRAPHER_COMMON_LOCALIZATION_GUARD_H_
#define CARTOGRAPHER_COMMON_LOCALIZATION_GUARD_H_

#include <cmath>
#include <cstdint>

namespace cartographer {
namespace common {

// One instance per subscription. Rejected packets never lower the watermark.
class SensorTimeGuard {
 public:
  bool Accept(int64_t ns) {
    if (ns <= last_ns_) return false;
    last_ns_ = ns;
    return true;
  }

 private:
  int64_t last_ns_ = -1;
};

template <typename Pose>
Pose RelativePose(const Pose& base, const Pose& target) {
  return base.inverse() * target;
}

// Predict in the map using the local motion since the anchor observation.
template <typename Pose>
Pose AdvanceMapPose(const Pose& anchor, const Pose& local_anchor,
                    const Pose& prediction) {
  return anchor * RelativePose(local_anchor, prediction);
}

template <typename Pose>
bool ConsistentCandidate(const Pose& expected, const Pose& observed,
                         double distance_limit, double angle_limit) {
  const auto delta = RelativePose(expected, observed);
  const double angle = delta.rotation().angle();
  return delta.translation().norm() < distance_limit &&
         std::abs(std::atan2(std::sin(angle), std::cos(angle))) < angle_limit;
}

}  // namespace common
}  // namespace cartographer

#endif  // CARTOGRAPHER_COMMON_LOCALIZATION_GUARD_H_
