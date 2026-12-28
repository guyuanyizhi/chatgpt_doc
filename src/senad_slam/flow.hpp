#pragma once
#include "grid.hpp"
namespace senad {
// Robust point-to-line motion seed for ordered scans. The rolling map
// certifies the solution; this seed is not fused as a wheel measurement.
inline std::optional<Pose> scanMotion(const Scan &prev, const Scan &scan,
                                      Pose init) {
  if (prev.size() < 36 || scan.size() < 36)
    return {};
  Pose p = init;
  for (int iter = 0; iter < 5; iter++) {
    M h = M::Zero();
    D b = D::Zero();
    int support = 0;
    for (size_t j = 0; j < scan.size(); j += 1 + scan.size() / 240) {
      V q = p.apply(scan[j]);
      double best = .3 * .3;
      int k = -1;
      for (size_t i = 1; i + 1 < prev.size(); ++i) {
        double d = (prev[i] - q).squaredNorm();
        if (d < best) {
          best = d;
          k = int(i);
        }
      }
      if (k < 0)
        continue;
      V tangent = prev[k + 1] - prev[k - 1];
      if (tangent.norm() < .005 || tangent.norm() > .55 ||
          (prev[k + 1] + prev[k - 1] - 2 * prev[k]).norm() > .09)
        continue;
      V normal = V(-tangent.y(), tangent.x()).normalized();
      double e = normal.dot(q - prev[k]);
      double w = 1. / (1. + e * e / .0036);
      V u = q - p.t;
      D jac(normal.x(), normal.y(), u.x() * normal.y() - u.y() * normal.x());
      h += w * jac * jac.transpose();
      b += w * e * jac;
      if (std::abs(e) < .08)
        ++support;
    }
    auto xy = h.topLeftCorner<2, 2>();
    if (xy.determinant() < .025 * xy.trace() * xy.trace() + 1e-6 ||
        h(2, 2) < 1. || h.determinant() < .005 * h.diagonal().prod() ||
        (iter == 4 && support < 24))
      return {};
    D dx = h.ldlt().solve(-b);
    if (!dx.allFinite())
      return {};
    p.t += dx.head<2>();
    p.a = wrap(p.a + dx.z());
    if (!p.near({}, .35, .25))
      return {};
  }
  return p;
}
} // namespace senad
