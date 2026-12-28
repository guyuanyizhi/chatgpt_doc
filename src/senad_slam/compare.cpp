// Matched pose-graph benchmark. All solvers receive the same measurements,
// insertion order, prior, relative weights, loop loss and update schedule.
#include "backend.hpp"
#include <array>
#include <ceres/ceres.h>
#include <iostream>
#include <random>
using namespace senad;
using Params = std::array<double, 3>;
struct Residual {
  Pose z;
  template <class T> bool operator()(const T *a, const T *b, T *r) const {
    T dx = b[0] - a[0], dy = b[1] - a[1], c = cos(a[2]), s = sin(a[2]);
    r[0] = c * dx + s * dy - z.t.x();
    r[1] = c * dy - s * dx - z.t.y();
    T yaw = b[2] - a[2] - z.a;
    r[2] = T(3) * atan2(sin(yaw), cos(yaw));
    return true;
  }
};
bool ceresSolve(Graph &g) {
  std::vector<Params> values;
  for (auto &n : g.nodes)
    values.push_back({n.p.t.x(), n.p.t.y(), n.p.a});
  ceres::Problem p;
  auto *loss = new ceres::ScaledLoss(new ceres::CauchyLoss(.3), 3,
                                     ceres::TAKE_OWNERSHIP);
  bool assigned = false;
  for (auto &e : g.edges) {
    p.AddResidualBlock(
        new ceres::AutoDiffCostFunction<Residual, 3, 3, 3>(new Residual{e.z}),
        e.loop ? loss : nullptr, values[e.i].data(), values[e.j].data());
    assigned |= e.loop;
  }
  if (!assigned)
    delete loss;
  p.SetParameterBlockConstant(values[0].data());
  ceres::Solver::Options options;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  options.num_threads = 1;
  options.max_num_iterations = 8;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &p, &summary);
  if (!summary.IsSolutionUsable())
    return false;
  for (size_t i = 0; i < values.size(); ++i)
    g.nodes[i].p = {{values[i][0], values[i][1]}, values[i][2]};
  return true;
}
double percentile(std::vector<double> v, double p) {
  std::sort(v.begin(), v.end());
  return v.at(size_t(std::ceil(p * v.size())) - 1);
}
int main() {
  using Clock = std::chrono::steady_clock;
  struct Stats {
    std::vector<double> times, rmse, loops;
    int invalid = 0;
  };
  Stats stats[3];
  std::cout << "solver,trajectories,updates,median_ms,p95_ms,loop_p95_ms,"
               "median_rmse_m,failed_checks\n";
  for (int trial = 0; trial < 12; trial++) {
    // Three laps. Odometry edges every frame, short-range links every
    // four frames, loop links every 16 frames from the second lap on.
    std::mt19937 rng(2026 + trial);
    std::normal_distribution<double> normal;
    std::vector<Pose> truth;
    Graph graphs[3];
    for (int k = 0; k <= 240; k++) {
      double a = k * 2 * pi / 80;
      truth.push_back({{4 * std::sin(a), 4 - 4 * std::cos(a)}, wrap(a)});
      auto observe = [&](int i, double sigma) {
        auto z = truth[i].inv() * truth[k];
        z.t += sigma * V(normal(rng), normal(rng));
        z.a = wrap(z.a + sigma * normal(rng) / 3);
        return z;
      };
      Pose motion = k ? observe(k - 1, .009) : Pose{};
      for (auto &g : graphs) {
        Pose p = k ? g.nodes.back().p * motion : Pose{};
        g.nodes.push_back({p, p, {}});
        if (k)
          g.edges.push_back({k - 1, k, motion, false});
      }
      if (k < 4 || k % 4)
        continue;
      auto link = observe(k - 4, .006);
      bool loop = k >= 80 && k % 16 == 0;
      auto closure = loop ? observe(k - 80, .004) : Pose{};
      for (int j = 0; j < 3; j++) {
        int i = (trial + j) % 3;
        auto &g = graphs[i];
        auto &st = stats[i];
        g.edges.push_back({k - 4, k, link, false});
        if (loop)
          g.edges.push_back({k - 80, k, closure, true});
        auto start = Clock::now();
        bool ok = i == 0   ? g.solveSparse(loop ? 1 : std::max(1, k - 7))
                  : i == 1 ? g.solve(1)
                           : (ceresSolve(g) && g.validate());
        double ms =
            std::chrono::duration<double, std::milli>(Clock::now() - start)
                .count();
        if (!ok)
          st.invalid++;
        st.times.push_back(ms);
        if (loop)
          st.loops.push_back(ms);
        if (k == 240) {
          double sum = 0;
          for (int l = 0; l <= k; l++)
            sum += (g.nodes[l].p.t - truth[l].t).squaredNorm();
          st.rmse.push_back(std::sqrt(sum / (k + 1)));
        }
      }
    }
  }
  const char *names[] = {"Senad-sparse", "GTSAM-iSAM2", "Ceres-batch"};
  int failed = 0;
  for (int i = 0; i < 3; i++) {
    auto &st = stats[i];
    failed += st.invalid;
    std::cout << names[i] << "," << st.rmse.size() << "," << st.times.size()
              << "," << percentile(st.times, .5) << ","
              << percentile(st.times, .95) << "," << percentile(st.loops, .95)
              << "," << percentile(st.rmse, .5) << "," << st.invalid << "\n";
  }
  return failed ? 1 : 0;
}
