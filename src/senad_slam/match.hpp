#pragma once
#include "grid.hpp"
#include <atomic>
namespace senad {
struct Fit {
  Pose p;
  double score = 0, blocked = 0, known = 0, precise = 0;
  double raw_score = 0, support = 1, log_likelihood = 0;
  M info = M::Zero();
  bool valid() const {
    return score > .54 && raw_score > .54 && support >= .6 && blocked < .12 &&
           known > .42;
  }
  bool weak() const {
    return info.topLeftCorner<2, 2>().determinant() <
           .025 * std::pow(info.topLeftCorner<2, 2>().trace(), 2) + 1e-8;
  }
};
// Scale the normal equations by reliability (equivalent to applying
// sqrt(weight) to each interpolated residual and its Jacobian).
inline double reliability(const Grid &grid, V point) {
  if (grid.quality.empty())
    return 1.;
  int k = grid.id(point);
  if (k < 0)
    return 1.;
  return grid.quality[k] == 0 ? .25 : 1.;
}
inline Fit refine(const Field &f, Pose p, const Scan &s,
                  const Grid *grid = nullptr) {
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
      if (grid)
        w *= reliability(*grid, p.t + u);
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
  double precise = 0, weighted = 0, total = 0, log_sum = 0;
  for (size_t j = 0; j < s.size(); ++j) {
    V b = v.p.apply(s[j]);
    double z = f.sample(b);
    const double w = reliability(g, b);
    const double hit = std::exp(-.5 * std::pow(z / g.r, 2));
    precise += hit;
    total += w;
    weighted += w * (.45 * hit + .55 * (z < 1.65 * g.r));
    log_sum += w * std::log(.1 + .9 * hit);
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
  const double count = std::max<size_t>(1, s.size());
  v.support = total / count;
  v.log_likelihood = log_sum / count - .9 * v.blocked - (1. - v.support);
  v.score = std::max(0., weighted / std::max(1., total) - .9 * v.blocked);
  v.raw_score = std::max(0., (.45 * precise + .55 * hits) /
                                     std::max<size_t>(1, s.size()) -
                                 .9 * v.blocked);
  v.score = std::min(v.score, v.raw_score);
}
struct Atlas {
  Grid grid;
  Field fine, coarse;
  explicit Atlas(Grid g) : grid(std::move(g)), fine(grid), coarse(grid, 2) {}
  Fit check(Pose p, const Scan &s, V laser) const {
    auto v = refine(fine, p, s);
    // Locate the basin before changing residual weights. Otherwise a bad
    // starting pose can downweight unrelated inliers on the way to the wall.
    if (!grid.quality.empty() &&
        std::any_of(s.begin(), s.end(), [&](const V &pt) {
          return reliability(grid, v.p.apply(pt)) < 1.;
        })) {
      auto adjusted = refine(fine, v.p, s, &grid);
      if (!v.p.near(adjusted.p, .07, .035))
        return {};
      v = adjusted;
    }
    verify(v, grid, fine, s, laser);
    return v;
  }
  std::vector<Fit> search(Pose center, const Scan &s, V laser, bool all = false,
                          const std::atomic<bool> *cancel = nullptr,
                          bool expanded = false, bool bounded = true) const {
    if (s.size() < 20)
      return {};
    struct Seed {
      double cost;
      Pose p;
      bool operator<(const Seed &q) const { return cost < q.cost; }
    };
    std::priority_queue<Seed> top;
    int N = all ? 36 : 13;
    const double radius = expanded ? .70 : .35;
    double step = all ? std::max(.25, coarse.r) : radius / 5;
    int nx = all ? int(grid.r * grid.w / step) + 1 : 11,
        ny = all ? int(grid.r * grid.h / step) + 1 : 11;
    V base = all ? grid.origin : V(center.t - V(radius, radius));
    // Group adjacent free translations in scanline order, preserving heap ties.
    struct Block {
      int i, j, size;
    };
    std::vector<Block> blocks;
    std::vector<float> minima;
    // Bilinear interpolation is bounded below by the minimum corner.
    // Include one extra column for translation rounding.
    const int span = all ? int(std::ceil(3 * step / coarse.r)) + 2 : 0;
    if (all && bounded) {
      for (int j = 0; j < ny; ++j) {
        if (cancel && cancel->load())
          return {};
        for (int i = 0; i < nx;) {
          V t = base + V(i * step, j * step);
          if (grid.at(t) >= 0) {
            ++i;
            continue;
          }
          int count = 1;
          while (count < 4 && i + count < nx &&
                 grid.at(base + V((i + count) * step, j * step)) < 0)
            ++count;
          blocks.push_back({i, j, count});
          i += count;
        }
      }
      if (blocks.empty())
        return {};
      // Minimum of both interpolation rows across a four-pose interval.
      minima.resize(coarse.d.size());
      for (int y = 0; y + 1 < coarse.h; ++y) {
        if (cancel && cancel->load())
          return {};
        std::deque<std::pair<int, float>> q;
        for (int x = coarse.w - 1; x >= 0; --x) {
          int k = y * coarse.w + x;
          while (!q.empty() && q.front().first - k > span)
            q.pop_front();
          float z = std::min(coarse.d[k], coarse.d[k + coarse.w]);
          while (!q.empty() && q.back().second >= z)
            q.pop_back();
          q.emplace_back(k, z);
          minima[k] = q.front().second;
        }
      }
    }
    for (int k = -N; k <= (all ? N - 1 : N); k++) {
      double a = center.a + k * (all ? pi / N : .04);
      Scan rotated;
      for (size_t i = 0; i < s.size();
           i += std::max<size_t>(1, s.size() / (all ? 32 : 72)))
        rotated.push_back(Eigen::Rotation2Dd(a) * s[i]);
      auto leaf = [&](V t) {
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
      };
      if (all && bounded) {
        for (auto block : blocks) {
          if (cancel && cancel->load())
            return {};
          if (block.size == 4 && top.size() == 128) {
            V t = base + V(block.i * step, block.j * step);
            double lb = 0;
            for (auto &v : rotated) {
              V u = ((t + v) - coarse.o) / coarse.r - V(.5, .5);
              if (u.y() < 0 || u.y() >= coarse.h - 1 || u.x() >= coarse.w - 1 ||
                  u.x() < -span)
                lb += .42;
              else
                lb += std::min(.42, double(minima[int(u.y()) * coarse.w +
                                                  std::max(0, int(u.x()))]));
              if (lb > top.top().cost + 1e-8)
                break;
            }
            if (lb > top.top().cost + 1e-8)
              continue;
          }
          for (int b = 0; b < block.size; b++)
            leaf(base + V((block.i + b) * step, block.j * step));
        }
        continue;
      }
      for (int j = 0; j < ny; j++) {
        if (cancel && cancel->load())
          return {};
        for (int i = 0; i < nx; i++) {
          V t = base + V(i * step, j * step);
          if (all ? grid.at(t) >= 0 : (t - center.t).norm() > radius + 1e-6)
            continue;
          leaf(t);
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
      if ((all || center.near(v.p, radius + 1e-6, .520001)) && v.valid())
        out.push_back(v);
      if (used.size() >= (all ? 24 : 8))
        break;
    }
    return out;
  }
};
struct JointWindow {
  struct View {
    Pose local;
    Scan points;
  };
  std::deque<View> views;
  void add(Pose q, const Scan &s) {
    if (s.size() < 20 ||
        (!views.empty() && q.near(views.back().local, .06, .06)))
      return;
    if (views.size() == 4)
      views.pop_front();
    views.push_back({q, s});
  }
  std::optional<Fit> improve(const Atlas &m, const Fit &base, Pose q,
                             const Scan &s, V laser) const {
    std::vector<const View *> past;
    for (const auto &v : views)
      if (!q.near(v.local, .06, .06) && q.near(v.local, 1., .8))
        past.push_back(&v);
    if (past.size() < 2)
      return {};
    Scan cloud;
    auto append = [&](Pose rel, const Scan &scan) {
      size_t n = std::min<size_t>(160, scan.size());
      for (size_t i = 0; i < n; i++)
        cloud.push_back(rel.apply(scan[i * scan.size() / n]));
    };
    append({}, s);
    for (auto v : past)
      append(q.inv() * v->local, v->points);
    auto candidate = refine(m.fine, base.p, cloud, &m.grid);
    if (!base.p.near(candidate.p, .06, .035) || candidate.weak())
      return {};
    // Each ray starts at its own acquisition pose.
    verify(candidate, m.grid, m.fine, s, laser);
    if (!candidate.valid() || candidate.score + .02 < base.score)
      return {};
    double gain = candidate.log_likelihood - base.log_likelihood;
    for (auto v : past) {
      auto rel = q.inv() * v->local;
      Fit old, next;
      old.p = base.p * rel;
      next.p = candidate.p * rel;
      verify(old, m.grid, m.fine, v->points, laser);
      verify(next, m.grid, m.fine, v->points, laser);
      if (!next.valid() || next.score + .02 < old.score)
        return {};
      gain += next.log_likelihood - old.log_likelihood;
    }
    if (gain <= 0)
      return {};
    return candidate;
  }
};
struct Hypotheses {
  JointWindow window;
  bool refined = false;
  struct Track {
    Fit fit;
    double evidence;
    int age;
    Pose anchor;
    double history = 0, probability = 0;
    int clear_frames = 0;
    double logWeight() const { return history + fit.log_likelihood; }
  };
  std::vector<Track> tracks;
  std::optional<Pose> conflict;
  double gap = 0;
  bool expanded = false;
  double radius() const { return expanded ? .70 : .35; }
  std::optional<Pose> soft(const Atlas &m, Pose motion, Pose local,
                           const Scan &s, V laser, Pose center, bool joint,
                           bool adaptive) {
    auto fresh = m.search(center, s, laser, false, nullptr, expanded);
    tracks.erase(
        std::remove_if(
            tracks.begin(), tracks.end(),
            [&](auto &t) {
              return !(t.fit.p * motion).near(center, radius() + 1e-6, .520001);
            }),
        tracks.end());
    // Do not widen while nearby hypotheses are still competing.
    if (adaptive && !expanded && s.size() >= 20 && tracks.empty() &&
        fresh.empty() && !conflict) {
      expanded = true;
      fresh = m.search(center, s, laser, false, nullptr, true);
    }
    auto result = update(m, motion, local, s, laser, std::move(fresh),
                         joint ? std::optional<Pose>(center) : std::nullopt);
    if (result && !result->near(center, radius() + 1e-6, .520001))
      return {};
    return result;
  }
  std::optional<Pose> update(const Atlas &m, Pose motion, Pose local,
                             const Scan &s, V laser, std::vector<Fit> fresh,
                             std::optional<Pose> joint_center = {}) {
    refined = false;
    if (joint_center)
      window.add(local, s);
    std::vector<Track> next;
    for (auto &t : tracks) {
      Pose pred = t.fit.p * motion;
      auto v = m.check(pred, s, laser);
      if (v.valid() && pred.near(v.p, .14, .08)) {
        Track updated{v, .75 * t.evidence + .25 * v.score, t.age + 1, t.anchor,
                      t.history};
        updated.clear_frames = t.clear_frames;
        // A stationary repeat replaces the current view, never multiplies it.
        if (!local.near(t.anchor, .12, .18)) {
          updated.history = .7 * t.history + t.fit.log_likelihood;
          updated.anchor = local;
        }
        next.push_back(updated);
      }
    }
    for (auto &v : fresh)
      if (v.valid())
        next.push_back({v, v.score, 1, local});
    std::stable_sort(next.begin(), next.end(), [](auto &a, auto &b) {
      return a.age != b.age ? a.age > b.age : a.fit.score > b.fit.score;
    });
    tracks.clear();
    for (auto &t : next) {
      if (std::none_of(tracks.begin(), tracks.end(), [&](auto &q) {
            return t.fit.p.near(q.fit.p, .095, .05);
          }))
        tracks.push_back(t);
    }
    // A new hypothesis starts at the mean existing log prior, so it
    // does not win solely because older tracks have negative log sums.
    double prior = 0;
    int continuing = 0;
    for (auto &t : tracks)
      if (t.age > 1) {
        prior += t.history;
        ++continuing;
      }
    for (auto &t : tracks)
      if (t.age == 1)
        t.history = prior / std::max(1, continuing);
    std::stable_sort(tracks.begin(), tracks.end(),
                     [](const Track &a, const Track &b) {
                       return a.logWeight() > b.logWeight();
                     });
    // Compute ambiguity before limiting the next frame’s tracking cost.
    double sum = 0;
    for (auto &t : tracks) {
      t.probability =
          std::exp(4 * (t.logWeight() - tracks.front().logWeight()));
      sum += t.probability;
    }
    for (auto &t : tracks)
      t.probability /= sum;
    // Likelihood order need not be score order. A third hypothesis can
    // still be the strongest rival under the raw geometric evidence gate.
    gap = tracks.empty() ? 0. : 1.;
    for (size_t i = 1; i < tracks.size(); ++i)
      gap = std::min(gap, tracks.front().evidence - tracks[i].evidence);
    if (tracks.empty())
      return {};
    if (tracks.size() > 8)
      tracks.resize(8);
    // Only the same continuing leader can carry a streak across scans.
    for (size_t i = 1; i < tracks.size(); ++i)
      tracks[i].clear_frames = 0;
    auto &leader = tracks.front();
    if (gap < .065 || leader.probability < .70) {
      leader.clear_frames = 0;
      conflict = local;
      return {};
    }
    if (conflict && local.near(*conflict, .12, .18))
      return {};
    conflict.reset();
    leader.clear_frames =
        leader.fit.weak() ? 0 : std::min(3, leader.clear_frames + 1);
    if (leader.age < 6 || leader.clear_frames < 3)
      return {};
    if (joint_center &&
        leader.fit.p.near(*joint_center, radius() + 1e-6, .520001)) {
      if (auto better = window.improve(m, leader.fit, local, s, laser)) {
        if (!better->p.near(*joint_center, radius() + 1e-6, .520001))
          return leader.fit.p;
        refined = true;
        leader.fit = *better;
      }
    }
    return leader.fit.p;
  }
};
} // namespace senad
