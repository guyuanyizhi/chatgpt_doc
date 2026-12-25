#pragma once
#include "grid.hpp"
#include <atomic>
namespace senad {
struct Fit {
  Pose p;
  double score = 0, blocked = 0, known = 0, precise = 0;
  M info = M::Zero();
  bool valid() const { return score > .54 && blocked < .12 && known > .42; }
  bool weak() const {
    return info.topLeftCorner<2, 2>().determinant() <
           .025 * std::pow(info.topLeftCorner<2, 2>().trace(), 2) + 1e-8;
  }
};
inline Fit refine(const Field &f, Pose p, const Scan &s) {
  Fit fit;
  for (int it = 0; it < 10; it++) {
    M h = M::Zero();
    D b = D::Zero();
    Eigen::Rotation2Dd rot(p.a);
    for (auto &v : s) {
      V u = rot * v, g;
      double z = f.sample(p.t + u, &g);
      D j(g.x(), g.y(), u.x() * g.y() - u.y() * g.x());
      double w = 1 / (1 + 100 * z * z);
      h += w * j * j.transpose();
      b += w * z * j;
    }
    fit.info = h;
    D dx = (h + M::Identity() * 1.5).ldlt().solve(-b);
    dx /= std::max({1., dx.head<2>().norm() / .12, std::abs(dx.z()) / .065});
    p.t += dx.head<2>();
    p.a = wrap(p.a + dx.z());
    if (dx.norm() < .0003)
      break;
  }
  fit.p = p;
  return fit;
}
inline void verify(Fit &v, const Grid &g, const Field &f, const Scan &s,
                   V laser) {
  int hits = 0, known = 0, bad = 0, n = 0;
  double precise = 0;
  for (size_t j = 0; j < s.size(); ++j) {
    V b = v.p.apply(s[j]);
    double z = f.sample(b);
    precise += std::exp(-.5 * std::pow(z / g.r, 2));
    hits += z < 1.65 * g.r;
    known += g.at(b) != 0 || z < 1.65 * g.r;
    if (j % 3 == 0) {
      ++n;
      g.ray(v.p.apply(laser), b, [&](int k) {
        if (g.cells[k] >= 3 &&
            (g.center(k) - b).norm() > std::max(.15, 3 * g.r)) {
          ++bad;
          return false;
        }
        return true;
      });
    }
  }
  v.known = double(known) / std::max<size_t>(1, s.size());
  v.blocked = double(bad) / std::max(1, n);
  v.precise = precise / std::max<size_t>(1, s.size());
  v.score = std::max(0., (.45 * precise + .55 * hits) /
                                 std::max<size_t>(1, s.size()) -
                             .9 * v.blocked);
}
struct Atlas {
  Grid grid;
  Field fine, coarse;
  explicit Atlas(Grid g) : grid(std::move(g)), fine(grid), coarse(grid, 2) {}
  Fit check(Pose p, const Scan &s, V laser) const {
    auto v = refine(fine, p, s);
    verify(v, grid, fine, s, laser);
    return v;
  }
  std::vector<Fit> search(Pose center, const Scan &s, V laser, bool all = false,
                          const std::atomic<bool> *cancel = nullptr) const {
    if (s.size() < 20)
      return {};
    struct Seed {
      double cost;
      Pose p;
      bool operator<(const Seed &q) const { return cost < q.cost; }
    };
    std::priority_queue<Seed> top;
    int N = all ? 36 : 13;
    double step = all ? std::max(.25, coarse.r) : .07;
    int nx = all ? int(grid.r * grid.w / step) + 1 : 11,
        ny = all ? int(grid.r * grid.h / step) + 1 : 11;
    V base = all ? grid.origin : V(center.t - V(.35, .35));
    for (int k = -N; k <= (all ? N - 1 : N); k++) {
      double a = center.a + k * (all ? pi / N : .04);
      Scan rotated;
      for (size_t i = 0; i < s.size();
           i += std::max<size_t>(1, s.size() / (all ? 32 : 72)))
        rotated.push_back(Eigen::Rotation2Dd(a) * s[i]);
      for (int j = 0; j < ny; j++) {
        if (cancel && cancel->load())
          return {};
        for (int i = 0; i < nx; i++) {
          V t = base + V(i * step, j * step);
          if (all ? grid.at(t) >= 0 : (t - center.t).norm() > .350001)
            continue;
          double cost = 0;
          for (auto &v : rotated) {
            cost += std::min(.42, coarse.sample(t + v));
            if (top.size() == 128 && cost > top.top().cost)
              break;
          }
          if (top.size() < 128 || cost < top.top().cost) {
            top.push({cost, {t, wrap(a)}});
            if (top.size() > 128)
              top.pop();
          }
        }
      }
    }
    std::vector<Seed> seeds;
    while (!top.empty()) {
      seeds.push_back(top.top());
      top.pop();
    }
    std::vector<Fit> out;
    std::vector<Pose> used;
    for (auto i = seeds.rbegin(); i != seeds.rend(); ++i) {
      if (std::any_of(used.begin(), used.end(),
                      [&](Pose q) { return q.near(i->p, .14, .08); }))
        continue;
      used.push_back(i->p);
      auto p = refine(coarse, i->p, s).p;
      auto v = check(p, s, laser);
      if ((all || center.near(v.p, .350001, .520001)) && v.valid())
        out.push_back(v);
      if (used.size() >= (all ? 24 : 8))
        break;
    }
    return out;
  }
};
struct Hypotheses {
  struct Track {
    Fit fit;
    double evidence;
    int age;
  };
  std::vector<Track> tracks;
  std::optional<Pose> conflict;
  double gap = 0;
  std::optional<Pose> update(const Atlas &m, Pose motion, Pose local,
                             const Scan &s, V laser, std::vector<Fit> fresh) {
    std::vector<Track> next;
    for (auto &t : tracks) {
      Pose pred = t.fit.p * motion;
      auto v = m.check(pred, s, laser);
      if (v.valid() && pred.near(v.p, .14, .08))
        next.push_back({v, .75 * t.evidence + .25 * v.score, t.age + 1});
    }
    for (auto &v : fresh)
      if (v.valid())
        next.push_back({v, v.score, 1});
    std::stable_sort(next.begin(), next.end(),
                     [](auto &a, auto &b) { return a.age > b.age; });
    tracks.clear();
    for (auto &t : next) {
      if (std::none_of(tracks.begin(), tracks.end(), [&](auto &q) {
            return t.fit.p.near(q.fit.p, .095, .05);
          }))
        tracks.push_back(t);
    }
    std::sort(tracks.begin(), tracks.end(),
              [](auto &a, auto &b) { return a.evidence > b.evidence; });
    if (tracks.size() > 8)
      tracks.resize(8);
    gap = tracks.empty()       ? 0
          : tracks.size() == 1 ? 1
                               : tracks[0].evidence - tracks[1].evidence;
    if (tracks.empty())
      return {};
    if (gap < .065) {
      conflict = local;
      return {};
    }
    if (conflict && local.near(*conflict, .12, .18))
      return {};
    conflict.reset();
    if (tracks.front().age < 6 || tracks.front().fit.weak())
      return {};
    return tracks.front().fit.p;
  }
};
} // namespace senad
