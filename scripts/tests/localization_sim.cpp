// Standalone regression test for the production pose and time guards.
// A synthetic scanner sees known, asymmetric landmarks with Gaussian noise.
#include "cartographer/common/localization_guard.h"
#include <cassert>
#include <complex>
#include <iostream>
#include <random>
#include <vector>

using Point = std::complex<double>;
using namespace cartographer::common;
struct Pose {
  Point p;
  double yaw;
  Pose inverse() const { return {-p * std::polar(1., -yaw), -yaw}; }
  Point operator*(Point q) const { return p + std::polar(1., yaw) * q; }
  Pose operator*(Pose b) const { return {*this * b.p, yaw + b.yaw}; }
  const Pose& rotation() const { return *this; }
  const Pose& translation() const { return *this; }
  double angle() const { return yaw; }
  double norm() const { return std::abs(p); }
};

Pose Observe(Pose truth, std::mt19937& rng) {
  const std::vector<Point> map{{0,0},{2,3},{-3,2},{8,-1},{4,9},{7,2}};
  std::normal_distribution<double> noise(0., .01);
  std::vector<Point> scan;
  Point a{}, b{}, cross{};
  for (auto landmark : map) {
    scan.push_back(truth.inverse() * landmark + Point(noise(rng),noise(rng)));
    a += scan.back();
    b += landmark;
  }
  a /= map.size();
  b /= map.size();
  for (size_t i = 0; i < map.size(); ++i)
    cross += std::conj(scan[i] - a) * (map[i] - b);
  return {b - a * std::polar(1., std::arg(cross)), std::arg(cross)};
}

int main() {
  SensorTimeGuard time;
  assert(!time.Accept(-1) && time.Accept(0) && time.Accept(100));
  assert(!time.Accept(90) && !time.Accept(95) && !time.Accept(100));
  assert(time.Accept(101));
  const double pi = std::acos(-1.);
  const Pose base{{9,-2},pi/2}, target{{4,3},3.12};
  assert(!ConsistentCandidate(base * target, target, .30, .175));
  assert(ConsistentCandidate(base * RelativePose(base,target),target,1e-9,1e-9));
  assert(ConsistentCandidate(target,{{4,3},-3.12},.30,.175));
  std::mt19937 rng(42);
  int old_pass = 0, new_pass = 0;
  for (int trial = 0; trial < 1000; ++trial) {
    Pose first{{.3,-.2},-.4};
    Pose anchor = Observe(target,rng);
    bool old_ok = true, new_ok = true;
    for (int i = 1; i < 6; ++i) {
      Pose motion{{i*.10,i*.015},i*.045};
      Pose measured = Observe(target * motion,rng);
      Pose expected = AdvanceMapPose(anchor,first,first * motion);
      old_ok &= ConsistentCandidate(anchor,measured,.30,pi/18);
      new_ok &= ConsistentCandidate(expected,measured,.30,pi/18);
      assert(!ConsistentCandidate(expected,measured * Pose{{.6,0},0},.30,pi/18));
      assert(!ConsistentCandidate(expected,measured * Pose{{0,0},.4},.30,pi/18));
    }
    old_pass += old_ok;
    new_pass += new_ok;
  }
  std::cout << "Moving six-scan groups, old=" << old_pass
            << ", compensated=" << new_pass << " / 1000\n";
  assert(old_pass == 0 && new_pass == 1000);
}
