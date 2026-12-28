#pragma once
#include "flow.hpp"
#include "match.hpp"
namespace senad {
// Planar nominal pose with additive error [dx,dy,dtheta,dv,gyro bias].
struct Filter {
  using Cov = Eigen::Matrix<double, 5, 5>;
  Pose pose;
  double speed = 0, bias = 0, omega = 0;
  Cov P = Cov::Identity() * .001;
  bool slip = false, weak = false;
  double local_score = 0;
  void inject(Eigen::Matrix<double, 5, 1> e) {
    pose.t += e.head<2>();
    pose.a = wrap(pose.a + e(2));
    speed += e(3);
    bias = std::clamp(bias + e(4), -.1, .1);
  }
  void predict(double dt, std::optional<double> wheel,
               std::optional<double> gyro, double wheel_yaw) {
    if (wheel) {
      double var = slip ? .25 : .0025;
      auto k = (P.col(3) / (P(3, 3) + var)).eval();
      inject(k * (*wheel - speed));
      P = (P - k * P.row(3)).eval();
    }
    omega = gyro ? *gyro - bias : wheel_yaw;
    Pose delta = step(speed, omega, dt);
    V u = Eigen::Rotation2Dd(pose.a) * delta.t;
    Cov A = Cov::Identity();
    A(0, 2) = -u.y();
    A(1, 2) = u.x();
    A.block<2, 1>(0, 3) =
        Eigen::Rotation2Dd(pose.a + omega * dt * .5) * V(dt, 0);
    if (gyro)
      A(2, 4) = -dt;
    pose = pose * delta;
    P = A * P * A.transpose();
    P.diagonal() +=
        dt * (Eigen::Matrix<double, 5, 1>() << (wheel && !slip ? .001 : .04),
              wheel && !slip ? .001 : .04, gyro ? .0005 : .01, .3, .00001)
                 .finished();
  }
  bool correct(const Fit &f, double dt) {
    local_score = f.score;
    weak = f.weak();
    if (f.score < .4 || !pose.near(f.p, .28, .23))
      return false;
    D e;
    e << f.p.t - pose.t, wrap(f.p.a - pose.a);
    // Information-form update leaves the weak direction under motion control.
    M information = f.info / std::max(1., f.info.trace() / 120.) / .02;
    M S = (M::Identity() + information * P.topLeftCorner<3, 3>()).inverse() *
          information;
    auto K = (P.leftCols<3>() * S).eval();
    inject(K * e);
    P = (P - K * P.topRows<3>()).eval();
    P = (.5 * (P + P.transpose())).eval();
    slip = !weak && e.head<2>().norm() > std::max(.045, .4 * dt);
    return true;
  }
};
struct Local {
  Filter filter;
  std::deque<std::pair<Pose, Scan>> window;
  std::unique_ptr<Atlas> map;
  V laser = V::Zero();
  Scan previous_scan;
  bool used_scan_motion = false;
  bool good = false;
  bool unsupported_axis = false;
  void update(const Scan &s) {
    auto p = filter.pose;
    if (!good || (!window.empty() && window.back().first.near(p, .14, .11)))
      return;
    window.emplace_back(p, s);
    if (window.size() > 18)
      window.pop_front();
    Grid g(480, 480, .05, p.t - V(12, 12));
    for (auto &[q, scan] : window)
      g.insert(q, scan, laser);
    map = std::make_unique<Atlas>(std::move(g));
  }
  void process(double dt, const Scan &raw, std::optional<double> v,
               std::optional<double> gyro, double wz) {
    const Pose prior = filter.pose;
    good = raw.size() >= 20;
    unsupported_axis = false;
    filter.local_score = 0;
    if (!v && !good)
      filter.speed = 0;
    filter.predict(dt, v, gyro, wz);
    used_scan_motion = false;
    if (map && good) {
      auto fit = map->check(filter.pose, raw, laser);
      if (!v && dt > 0 && dt <= .25 && !previous_scan.empty()) {
        auto motion = scanMotion(previous_scan, raw, prior.inv() * filter.pose);
        if (motion && motion->t.norm() <= 2. * dt + .03 &&
            (!gyro || std::abs(wrap(motion->a - filter.omega * dt)) < .05)) {
          auto candidate = map->check(prior * (*motion), raw, laser);
          if (candidate.valid() && !candidate.weak() &&
              candidate.score > fit.score + .005 &&
              candidate.p.near(prior * (*motion), .08, .05)) {
            fit = candidate;
            used_scan_motion = true;
          }
        }
      }
      unsupported_axis = fit.weak() && (!v || filter.slip);
      if (unsupported_axis) {
        // Coasting along an unobservable corridor is not a measurement.
        // Do not insert a keyframe or certify a global fix from this scan.
        previous_scan.clear();
        filter.weak = true;
        filter.local_score = fit.score;
        filter.pose.t = prior.t;
        filter.speed = 0;
        good = false;
        return;
      }
      good = filter.correct(fit, dt);
      if (!good && !v) {
        filter.pose.t = prior.t;
        filter.speed = 0;
      }
    }
    if (good)
      previous_scan = raw;
    else
      previous_scan.clear();
  }
};
// Returns are expressed in base coordinates at the last beam.
inline Scan deskew(const std::vector<float> &ranges, double start, double da,
                   double increment, double lo, double hi, Pose sensor,
                   double v, double omega) {
  Scan s;
  size_t stride = std::max<size_t>(1, (ranges.size() + 719) / 720);
  for (size_t i = 0; i < ranges.size(); i += stride) {
    double z = ranges[i];
    if (!std::isfinite(z) || z < lo || z > hi)
      continue;
    V q = sensor.apply(Eigen::Rotation2Dd(start + da * i) * V(z, 0));
    s.push_back(
        step(v, omega, increment * (ranges.size() - 1 - i)).inv().apply(q));
  }
  return s;
}
struct Changes {
  struct Evidence {
    int count = 0;
    Pose last;
  };
  std::map<int, Evidence> cells;
  int suspected = 0, persistent = 0;
  double ratio = 0;
  Scan observe(const Atlas &m, Pose p, const Scan &s, bool trusted) {
    Scan clean;
    suspected = persistent = 0;
    for (auto v : s) {
      V b = p.apply(v);
      int k = m.grid.id(b);
      if (k < 0 || m.grid.at(b) >= 0 || m.fine.sample(b) < .2) {
        clean.push_back(v);
        continue;
      }
      ++suspected;
      if (trusted) {
        if (cells.size() > 50000)
          cells.clear();
        auto &c = cells[k];
        if (!c.count || !c.last.near(p, .25, .25)) {
          c.count++;
          c.last = p;
        }
      }
      auto it = cells.find(k);
      if (it != cells.end() && it->second.count >= 3) {
        ++persistent;
        clean.push_back(v);
      }
    }
    ratio = double(suspected) / std::max<size_t>(1, s.size());
    return clean.size() >= std::max<size_t>(25, s.size() / 2) ? clean : s;
  }
};
} // namespace senad
