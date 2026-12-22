#ifndef CARTOGRAPHER_MAPPING_INTERNAL_2D_RELOCATION_FIELD_H_
#define CARTOGRAPHER_MAPPING_INTERNAL_2D_RELOCATION_FIELD_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

#include "cartographer/mapping/2d/probability_grid.h"
#include "cartographer/sensor/point_cloud.h"
#include "cartographer/transform/rigid_transform.h"

namespace cartographer {
namespace mapping {

// Read-only search aids. Neither grid may be used to certify a match.
class RelocationField {
 public:
  using Pose = transform::Rigid2d;

  static std::shared_ptr<const RelocationField> ForGrid(
      const std::shared_ptr<const ProbabilityGrid>& source) {
    if (!source) return nullptr;
    const auto& size = source->limits().cell_limits();
    // Bound memory and stencil sizes on unusually large/fine maps.
    const double r = source->limits().resolution();
    if (!std::isfinite(r) || r < .02 || r > .10 ||
        static_cast<std::int64_t>(size.num_x_cells) * size.num_y_cells > 16000000)
      return nullptr;
    static std::mutex lock;
    static std::weak_ptr<const ProbabilityGrid> key;
    static std::shared_ptr<const RelocationField> cache;
    std::lock_guard<std::mutex> guard(lock);
    if (key.lock() != source) {
      cache.reset();
      cache.reset(new RelocationField(*source));
      key = source;
    }
    return cache;
  }

  const ProbabilityGrid& fine() const { return fine_; }

  // Score each rotated scan once per lattice offset. Keep spatially distinct
  // peaks, so a single broad wall cannot consume all refinement slots.
  std::vector<Pose> Peaks(const Pose& center, const sensor::PointCloud& scan) const {
    struct Peak { Pose pose; double score; };
    std::vector<Peak> peaks;
    const double step = coarse_.limits().resolution();
    const int n = static_cast<int>(std::floor(.35 / step + 1e-8));
    std::vector<Eigen::Array2i> cells;
    cells.reserve(scan.size());
    for (int k = -17; k <= 17; ++k) {
      const double yaw = center.rotation().angle() + k * .03;
      const auto base = Pose(center.translation(), yaw).cast<float>();
      cells.clear();
      for (const auto& p : scan)
        cells.push_back(coarse_.limits().GetCellIndex(base * p.position.head<2>()));
      for (int i = -n; i <= n; ++i) {
        for (int j = -n; j <= n; ++j) {
          if (std::hypot(i, j) * step > .35000001) continue;
          const Eigen::Array2i shift(-j, -i);
          double sum = 0.;
          for (const auto& cell : cells) sum += coarse_.GetProbability(cell + shift);
          const Eigen::Vector2d offset(i * step, j * step);
          peaks.push_back({Pose(center.translation() + offset, yaw), sum});
        }
      }
    }
    std::stable_sort(peaks.begin(), peaks.end(),
                     [](const Peak& a, const Peak& b) { return a.score > b.score; });
    std::vector<Pose> result;
    for (const auto& peak : peaks) {
      if (std::any_of(result.begin(), result.end(), [&](const Pose& p) {
            return (p.translation() - peak.pose.translation()).norm() < .14 &&
                   std::abs((p.inverse() * peak.pose).rotation().angle()) < .08;
          })) continue;
      result.push_back(peak.pose);
      if (result.size() == 3) break;
    }
    return result;
  }

 private:
  explicit RelocationField(const ProbabilityGrid& source)
      : fine_(source.limits(), &tables_),
        coarse_(MapLimits(2 * source.limits().resolution(), source.limits().max(),
            CellLimits((source.limits().cell_limits().num_x_cells + 1) / 2,
                       (source.limits().cell_limits().num_y_cells + 1) / 2)), &tables_) {
    Build(source, 1, .065, .20, &fine_);
    Build(source, 2, .15, .45, &coarse_);
  }

  // Exact truncated Euclidean distance transform. First find the nearest
  // occupied cell horizontally, then minimize dx^2 + dy^2 within the cutoff.
  static void Build(const ProbabilityGrid& source, int scale, double sigma,
                    double cutoff, ProbabilityGrid* out) {
    const auto& limits = out->limits();
    const int w = limits.cell_limits().num_x_cells;
    const int h = limits.cell_limits().num_y_cells;
    const double r = limits.resolution();
    const int radius = static_cast<int>(std::ceil(cutoff / r));
    std::vector<unsigned char> dx(w*h, radius + 1);
    std::vector<bool> known(w*h);
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        const int index = y*w+x;
        for (int a = 0; a < scale; ++a) {
          for (int b = 0; b < scale; ++b) {
            const Eigen::Array2i id(x*scale+a, y*scale+b);
            if (!source.limits().Contains(id) || !source.IsKnown(id)) continue;
            known[index] = true;
            if (source.GetProbability(id) >= .55f) dx[index] = 0;
          }
        }
        if (x && dx[index] > dx[index-1]+1) dx[index] = dx[index-1]+1;
      }
      for (int i = y*w+w-2; i >= y*w; --i)
        if (dx[i] > dx[i+1]+1) dx[i] = dx[i+1]+1;
    }
    for (int y = 0; y < h; ++y) {
      for (int x = 0; x < w; ++x) {
        if (!known[y*w+x]) continue;
        int best = (radius+1)*(radius+1);
        for (int j = std::max(0, y - radius); j <= std::min(h - 1, y + radius); ++j) {
          const int d = dx[j*w+x];
          best = std::min(best, d*d + (j-y)*(j-y));
        }
        const double d2 = best*r*r;
        if (d2 <= cutoff*cutoff)
          out->SetProbability({x, y}, .1 + .8 * std::exp(-.5*d2/(sigma*sigma)));
      }
    }
  }

  ValueConversionTables tables_;
  ProbabilityGrid fine_, coarse_;
};

}  // namespace mapping
}  // namespace cartographer
#endif
