#pragma once
#include "backend.hpp"
#include "local.hpp"
#include <future>
namespace senad {
enum class Mode { Mapping, Hard, Soft, Global, Recovery };
struct Engine {
  Local local;
  Graph graph;
  Changes changes;
  Hypotheses hypotheses;
  bool joint_refine = false;
  std::shared_ptr<const Atlas> atlas;
  Mode mode = Mode::Mapping;
  Pose offset, center, search_origin;
  std::optional<Pose> target;
  std::string state = "MAPPING";
  double last = -1, last_verified = -1, next = 0, score = -1, blocked = 0,
         travel = 0;
  double raw_score = -1, support = -1;
  int failures = 0;
  bool confirmed = false, busy = false;
  std::atomic<bool> cancel{false};
  std::future<std::vector<Fit>> pending;
  explicit Engine(Pose sensor) : sensor(sensor) {
    graph.laser = local.laser = sensor.t;
    graph.laser_yaw = sensor.a;
  }
  bool resuming = false;
  int resume_hits = 0;
  Pose resume_candidate;
  void resume(fs::path dir) {
    if (last >= 0 || atlas || !graph.nodes.empty())
      throw std::logic_error("resume requires fresh engine");
    auto restored = Graph::load(dir, sensor);
    const auto &tail = restored.nodes.back();
    local.filter.pose = tail.local;
    offset = tail.p * tail.local.inv();
    local.good = true;
    for (size_t k = restored.nodes.size() > 12 ? restored.nodes.size() - 12 : 0;
         k < restored.nodes.size(); ++k) {
      local.filter.pose = restored.nodes[k].local;
      local.update(restored.nodes[k].s);
    }
    graph = std::move(restored);
    state = "VERIFY_RESUME";
    resuming = true;
  }
  Pose sensor;
  ~Engine() {
    cancel = true;
    if (pending.valid())
      pending.wait();
  }
  Pose pose() const { return offset * local.filter.pose; }
  void reset(Pose click, Mode m) {
    if (m != Mode::Hard && !atlas)
      throw std::runtime_error("reference map required");
    if (pending.valid()) {
      cancel = true;
      pending.wait();
      pending = {};
    }
    cancel = false;
    offset = click * local.filter.pose.inv();
    center = offset;
    mode = m;
    target.reset();
    hypotheses = {};
    changes = {};
    confirmed = false;
    failures = 0;
    next = 0;
    score = raw_score = support = -1;
    blocked = 0;
    travel = 0;
    last_verified = -1;
    state = m == Mode::Hard ? "HARD_LOCAL" : "UNVERIFIED";
  }
  std::vector<Fit> wide(const Scan &s, double now) {
    if (!pending.valid()) {
      if (now < next)
        return {};
      search_origin = local.filter.pose;
      auto m = atlas;
      auto l = sensor.t;
      pending = std::async(std::launch::async, [m, l, s, this] {
        return m->search({}, s, l, true, &cancel);
      });
      return {};
    }
    if (pending.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
      return {};
    auto peaks = pending.get();
    next = now + 2;
    Pose delta = search_origin.inv() * local.filter.pose;
    // These seeds already refer to the current scan. Pass them as fresh
    // observations, never as previous tracks (which advance by motion).
    std::vector<Fit> current;
    for (auto &v : peaks) {
      auto q = atlas->check(v.p * delta, s, sensor.t);
      if (q.valid() && (v.p * delta).near(q.p, .2, .1))
        current.push_back(q);
    }
    return current;
  }
  bool process(double time, const Scan &s, std::optional<double> v = {},
               std::optional<double> gyro = {}, double wz = 0) {
    if (!std::isfinite(time) || time <= last)
      return false;
    double dt = last < 0 ? 0 : time - last;
    last = time;
    if (dt > .5) {
      dt = 0;
      local.filter.speed = 0;
      local.filter.P += Filter::Cov::Identity() * .05;
      if (mode != Mode::Mapping && mode != Mode::Hard) {
        // Cancel any search whose origin predates the interruption.
        // An unverified manual click must not escalate to full-map search.
        reset(pose(), confirmed ? Mode::Recovery : mode);
      }
    }
    if (resuming) {
      state = "VERIFY_RESUME";
      if (dt == 0)
        resume_hits = 0;
      if (s.size() < 36 || (v && std::abs(*v) > .03) ||
          (gyro && std::abs(*gyro) > .05) || std::abs(wz) > .05) {
        resume_hits = 0;
        return true;
      }
      auto seed = graph.nodes.back().local;
      auto fit = local.map->check(seed, s, sensor.t);
      if (!fit.valid() || fit.score < .75 || fit.weak() ||
          !seed.near(fit.p, .18, .12)) {
        resume_hits = 0;
        return true;
      }
      if (!resume_hits || !resume_candidate.near(fit.p, .04, .03)) {
        resume_candidate = fit.p;
        resume_hits = 0;
      }
      if (++resume_hits >= 6) {
        local.filter.pose = fit.p;
        resuming = false;
        state = "MAPPING";
      }
      return true;
    }
    auto prev = local.filter.pose;
    local.process(dt, s, v, gyro, wz);
    auto q = local.filter.pose;
    Pose motion = prev.inv() * q;
    if (local.unsupported_axis) {
      if (mode != Mode::Mapping && mode != Mode::Hard)
        reset(pose(), confirmed ? Mode::Recovery : mode);
      state = "DEGENERATE";
      return true;
    }
    if (mode == Mode::Mapping || mode == Mode::Hard) {
      local.update(s);
      if (mode == Mode::Mapping && local.good) {
        graph.add(q, s);
        if (!graph.nodes.empty())
          offset = graph.nodes.back().p * graph.nodes.back().local.inv();
      }
      state = !local.good             ? "DEGRADED"
              : mode == Mode::Mapping ? "MAPPING"
                                      : "HARD_LOCAL";
      return true;
    }
    travel += motion.t.norm();
    if (!local.good || s.size() < 20) {
      state = "DEGRADED";
      if (pending.valid())
        reset(pose(), mode);
      hypotheses = {};
      score = raw_score = support = -1;
      blocked = 0;
      target.reset();
      if (confirmed) {
        confirmed = false;
        mode = Mode::Recovery;
      }
      if (s.size() >= 20 && ++failures >= 4) {
        // A kidnapped robot cannot register against its previous rolling map.
        // Retain odometry continuity, discard stale local geometry.
        local.window.clear();
        local.map.reset();
        failures = 0;
      }
      return true;
    }
    if (!confirmed) {
      std::vector<Fit> fresh;
      if (mode == Mode::Soft) {
        fresh = atlas->search(center * q, s, sensor.t);
        auto &tracks = hypotheses.tracks;
        tracks.erase(
            std::remove_if(
                tracks.begin(), tracks.end(),
                [&](auto &t) {
                  return !(t.fit.p * motion).near(center * q, .350001, .520001);
                }),
            tracks.end());
      } else if (hypotheses.tracks.empty())
        fresh = wide(s, time);
      auto result = hypotheses.update(
          *atlas, motion, q, s, sensor.t, std::move(fresh),
          joint_refine && mode == Mode::Soft ? std::optional<Pose>(center * q)
                                             : std::nullopt);
      score = raw_score = support = -1;
      blocked = 0;
      if (!hypotheses.tracks.empty()) {
        auto &f = hypotheses.tracks.front().fit;
        score = f.score;
        raw_score = f.raw_score;
        support = f.support;
        blocked = f.blocked;
      }
      state = hypotheses.conflict ? "AMBIGUOUS" : "RELOCALIZING";
      if (result &&
          (mode != Mode::Soft || result->near(center * q, .350001, .520001))) {
        confirmed = true;
        target = *result * q.inv();
        last_verified = time;
        travel = 0;
        next = time + .15;
        failures = 0;
        if (mode != Mode::Soft) {
          offset = *target;
        }
        mode = Mode::Soft;
      }
    } else if (time >= next) {
      auto pred = target.value_or(offset) * q;
      auto f = atlas->check(pred, s, sensor.t);
      score = f.score;
      raw_score = f.raw_score;
      support = f.support;
      blocked = f.blocked;
      if (f.valid() && !f.weak() && pred.near(f.p, .15, .1)) {
        target = f.p * q.inv();
        last_verified = time;
        travel = 0;
        failures = 0;
        next = time + (busy ? .65 : .35);
      } else {
        ++failures;
        target.reset();
        next = time + .18;
      }
    }
    if (confirmed) {
      if (time - last_verified > 4 || travel > 2) {
        reset(pose(), Mode::Recovery);
        state = "LOST";
      } else if (failures) {
        state = local.filter.weak ? "DEGENERATE" : "LOCAL_TRACKING";
      } else if (target) {
        Pose delta = pose().inv() * (*target * q);
        double ratio = std::min({1., .5 * dt / std::max(1e-9, delta.t.norm()),
                                 .8 * dt / std::max(1e-9, std::abs(delta.a))});
        offset = pose() * delta.scale(ratio) * q.inv();
        state = ratio >= 1 ? "TRACKING" : "ALIGNING";
        if (ratio >= 1)
          target.reset();
      } else
        state = "TRACKING";
    }
    if (confirmed && !target) {
      auto clean = changes.observe(*atlas, pose(), s, !failures && local.good);
      if (failures && changes.ratio > .3 && !local.filter.weak)
        state = "ENV_CHANGED";
      local.update(clean);
    } else
      local.update(s);
    return true;
  }
};
} // namespace senad
