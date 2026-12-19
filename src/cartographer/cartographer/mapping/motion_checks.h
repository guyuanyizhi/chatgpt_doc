#pragma once

#include <cmath>
#include "cartographer/sensor/imu_data.h"
#include "cartographer/sensor/odometry_data.h"

namespace cartographer {
namespace mapping {

// Broad physical envelope for floor vehicles, in SI units.
inline bool ValidImuSample(const sensor::ImuData& sample) {
  const double a = sample.linear_acceleration.norm();
  return a >= 1. && a <= 40. && sample.angular_velocity.norm() <= 10.;
}

inline bool ValidWheelPose(const sensor::OdometryData& sample) {
  return sample.pose.translation().allFinite() && sample.pose.IsValid();
}

inline bool PlausibleWheelStep(const sensor::OdometryData& prev,
                               const sensor::OdometryData& next) {
  const double dt = common::ToSeconds(next.time - prev.time);
  if (dt <= 0.) return false;
  const auto delta = prev.pose.inverse() * next.pose;
  return delta.translation().norm() <= 6. * dt + .01 &&
         Eigen::AngleAxisd(delta.rotation()).angle() <= 5. * dt + .01;
}

}  // namespace mapping
}  // namespace cartographer
