// Build against upstream Cartographer, not the modified Cartographer fork.
#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/mapping/internal/2d/scan_matching/ceres_scan_matcher_2d.h"
#include "cartographer/mapping/internal/2d/scan_matching/real_time_correlative_scan_matcher_2d.h"
#include "match.hpp"
#include <iostream>
#include <sstream>
using namespace senad;
namespace cm = cartographer::mapping;
namespace sm = cm::scan_matching;
namespace ct = cartographer::transform;
struct Counts {
  int valid = 0, local = 0, optimized = 0;
  std::vector<double> times;
  void record(const Fit &fit, Pose truth, Pose opt, double ms) {
    times.push_back(ms);
    if (!fit.valid())
      return;
    valid++;
    local += fit.p.near(truth, .1, .05);
    optimized += fit.p.near(opt, .1, .05);
  }
  void print(const char *name) {
    std::sort(times.begin(), times.end());
    std::cout << name << "," << times.size() << "," << valid << "," << local
              << "," << optimized << ","
              << times.at(size_t(std::ceil(.95 * times.size())) - 1) << "\n";
  }
};
int main(int argc, char **argv) {
  if (argc != 4)
    return 2;
  auto grid = Grid::load(argv[1]);
  // Neither method gets the submap conflict sidecar.
  grid.quality.clear();
  Atlas atlas(std::move(grid));
  auto &g = atlas.grid;
  cm::ValueConversionTables tables;
  cm::ProbabilityGrid map(cm::MapLimits(g.r, g.origin + g.r * V(g.w, g.h),
                                        cm::CellLimits(g.h, g.w)),
                          &tables);
  for (int k = 0; k < g.w * g.h; ++k)
    if (g.cells[k] != 0)
      map.SetProbability(map.limits().GetCellIndex(g.center(k).cast<float>()),
                         g.cells[k] > 0 ? .9f : .1f);
  sm::proto::RealTimeCorrelativeScanMatcherOptions coarse;
  coarse.set_linear_search_window(.35);
  coarse.set_angular_search_window(.52);
  coarse.set_translation_delta_cost_weight(.1);
  coarse.set_rotation_delta_cost_weight(.1);
  sm::RealTimeCorrelativeScanMatcher2D rtc(coarse);
  sm::proto::CeresScanMatcherOptions2D opts;
  opts.set_occupied_space_weight(1);
  opts.set_translation_weight(10);
  opts.set_rotation_weight(40);
  opts.mutable_ceres_solver_options()->set_num_threads(1);
  opts.mutable_ceres_solver_options()->set_max_num_iterations(20);
  sm::CeresScanMatcher2D solver(opts);
  std::ifstream scans(argv[2]), reference(argv[3]);
  std::string line;
  Counts carto, senad;
  int i = 0;
  using Clock = std::chrono::steady_clock;
  while (std::getline(scans, line)) {
    std::istringstream row(line);
    Pose p, opt;
    if (!(row >> p.t.x() >> p.t.y() >> p.a) ||
        !(reference >> opt.t.x() >> opt.t.y() >> opt.a))
      return 3;
    Scan scan;
    cartographer::sensor::PointCloud pc;
    V v;
    while (row >> v.x() >> v.y()) {
      scan.push_back(v.cast<float>().cast<double>());
      pc.push_back({Eigen::Vector3f(v.x(), v.y(), 0)});
    }
    if (scan.size() < 20)
      return 4;
    Pose click = p;
    click.t += Eigen::Rotation2Dd(i * 2.4) * V(.2, 0);
    click.a += .15;
    ct::Rigid2d seed(click.t, click.a), peak, final;
    for (int method = 0; method < 2; ++method) {
      auto begin = Clock::now();
      Fit fit;
      bool native = (i + method) % 2;
      if (native) {
        auto candidates = atlas.search(click, scan, V::Zero());
        for (auto &c : candidates)
          if (c.score > fit.score)
            fit = c;
      } else {
        rtc.Match(seed, pc, map, &peak);
        ceres::Solver::Summary summary;
        solver.Match(peak.translation(), peak, pc, map, &final, &summary);
        fit.p = {final.translation(), final.rotation().angle()};
        if (summary.IsSolutionUsable() && fit.p.near(click, .350001, .520001))
          verify(fit, g, atlas.fine, scan, V::Zero());
      }
      (native ? senad : carto)
          .record(
              fit, p, opt,
              std::chrono::duration<double, std::milli>(Clock::now() - begin)
                  .count());
    }
    ++i;
  }
  if (!i || !(reference >> std::ws).eof())
    return 5;
  std::cout << "matcher,scans,accepted,close_local,close_optimized,p95_ms\n";
  carto.print("Cartographer-RTCSM-Ceres");
  senad.print("Senad");
}
