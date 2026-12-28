#include "incremental.hpp"
#include <gtsam/geometry/Pose2.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
namespace senad {
struct Incremental::Impl {
  static gtsam::ISAM2Params options() {
    gtsam::ISAM2Params p;
    p.relinearizeSkip = 1;
    p.relinearizeThreshold = 0.001;
    return p;
  }
  gtsam::ISAM2 solver{options()};
  size_t vertices = 0, edges = 0;
};
Incremental::Incremental() = default;
Incremental::~Incremental() = default;
Incremental::Incremental(Incremental &&) noexcept = default;
Incremental &Incremental::operator=(Incremental &&) noexcept = default;
void Incremental::clear() { impl.reset(); }
size_t Incremental::factors() const { return impl ? impl->edges : 0; }
bool Incremental::update(std::vector<Pose> &poses,
                         const std::vector<Constraint> &edges) {
  using namespace gtsam;
  if (poses.empty())
    return false;
  try {
    if (!impl || poses.size() < impl->vertices || edges.size() < impl->edges)
      impl = std::make_unique<Impl>();
    auto &cache = *impl;
    auto convert = [](const Pose &p) { return Pose2(p.t.x(), p.t.y(), p.a); };
    Values initial;
    NonlinearFactorGraph delta;
    for (size_t k = cache.vertices; k < poses.size(); k++)
      initial.insert(k, convert(poses[k]));
    if (!cache.vertices)
      delta.emplace_shared<PriorFactor<Pose2>>(
          0, convert(poses[0]), noiseModel::Isotropic::Sigma(3, 1e-5));
    auto base = noiseModel::Diagonal::Sigmas(Vector3(1, 1, 1. / 3));
    auto loop = noiseModel::Robust::Create(
        noiseModel::mEstimator::Cauchy::Create(.3 * std::sqrt(3.)),
        noiseModel::Diagonal::Sigmas(Vector3(1, 1, 1. / 3) / std::sqrt(3.)));
    bool closure = false;
    for (size_t k = cache.edges; k < edges.size(); k++) {
      auto &e = edges[k];
      SharedNoiseModel noise = base;
      if (e.loop) {
        noise = loop;
        closure = true;
      }
      delta.emplace_shared<BetweenFactor<Pose2>>(e.i, e.j, convert(e.z), noise);
    }
    cache.solver.update(delta, initial);
    // Large loop corrections need additional relinearization.
    if (closure)
      for (int i = 0; i < 4; ++i)
        cache.solver.update();
    auto values = cache.solver.calculateBestEstimate();
    auto corrected = poses;
    for (size_t k = 0; k < poses.size(); k++) {
      auto p = values.at<Pose2>(k);
      corrected[k] = {{p.x(), p.y()}, p.theta()};
      if (!corrected[k].t.allFinite() || !std::isfinite(p.theta())) {
        clear();
        return false;
      }
    }
    corrected.front() = poses.front();
    poses.swap(corrected);
    cache.vertices = poses.size();
    cache.edges = edges.size();
    return true;
  } catch (const std::exception &) {
    clear();
    return false;
  }
}
} // namespace senad
