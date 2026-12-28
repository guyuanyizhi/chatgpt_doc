#include "engine.hpp"
#include <iostream>
using namespace senad;
double p95(std::vector<double> x) {
  if (x.empty())
    throw std::runtime_error("no samples");
  std::sort(x.begin(), x.end());
  return x.at(size_t(std::ceil(.95 * x.size())) - 1);
}
int main(int argc, char **argv) {
  Grid g(240, 200, .05, {-6, -5});
  for (int k = 0; k < int(g.cells.size()); k++) {
    V p = g.center(k);
    bool wall = std::abs(p.x()) > 5.8 || std::abs(p.y()) > 4.8 ||
                (p.y() > 2 && p.x() > 0 && p.x() < .12) ||
                (p.x() < -3 && p.y() < 1 && p.y() > .8) ||
                (p - V(3, -2)).norm() < .22;
    g.cells[k] = wall ? 8 : -8;
  }
  auto m = std::make_shared<Atlas>(std::move(g));
  int runs = argc > 1 ? std::stoi(argv[1]) : 32;
  int locked = 0, false_lock = 0;
  int used = 0;
  const std::string mode = argc > 2 ? argv[2] : "normal";
  if (mode != "normal" && mode != "dropout" && mode != "laser")
    return 2;
  std::vector<double> elapsed, err, heading, latency;
  for (int i = 0; i < runs; ++i) {
    Engine e({});
    e.atlas = m;
    Pose start{{.65 * std::sin(i), .6 * std::cos(i)}, wrap(i * .72)};
    Pose seed = start;
    seed.t += Eigen::Rotation2Dd(i * 2.4) * V(.05 + .08 * (i % 4), 0);
    seed.a += .08 * (i % 5 - 2);
    e.reset(seed, Mode::Soft);
    bool seen = false, wrong = false;
    for (int j = 0; j < 45; j++) {
      double t = .1 * j;
      Pose truth = start * step(.16, .08, t);
      // Closed form circular trajectory, independent of the predictor's
      // midpoint rule.
      truth.t =
          start.apply({2 * std::sin(.08 * t), 2 * (1 - std::cos(.08 * t))});
      Scan s = m->grid.simulate(truth);
      int n = 0;
      for (auto &v : s) {
        ++n;
        v *= 1 + .002 * std::sin(7 * n + t * 10);
        if (j >= 20 && j < 32 && n % 6 == 0)
          v *= .65;
      }
      auto begin = std::chrono::steady_clock::now();
      if (mode == "laser")
        e.process(t, s);
      else if (mode == "dropout" && j >= 10 && j < 35)
        e.process(t, s, {}, .081);
      else
        e.process(t, s, .162, .081);
      used += e.local.used_scan_motion;
      elapsed.push_back(std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - begin)
                            .count());
      if (e.state != "TRACKING")
        continue;
      if (!seen) {
        latency.push_back(t);
        seen = true;
      }
      err.push_back((truth.t - e.pose().t).norm());
      heading.push_back(std::abs(wrap(truth.a - e.pose().a)) * 180 / pi);
      wrong |= !truth.near(e.pose(), .1, .05);
    }
    locked += seen;
    false_lock += wrong;
  }
  std::cout << "mode=" << mode << " scan_seeds=" << used << " runs=" << runs
            << " tracked_runs=" << locked << " wrong_runs=" << false_lock
            << " tracked_frames=" << err.size()
            << " total_frames=" << elapsed.size() << " p95_error_m=" << p95(err)
            << " p95_yaw_deg=" << p95(heading) << " p95_lock_s=" << p95(latency)
            << " p95_process_ms=" << p95(elapsed) << std::endl;
  return false_lock || locked < runs * .9 ? 1 : 0;
}
