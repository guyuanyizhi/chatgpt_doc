#include "audit.hpp"
#include "engine.hpp"
#include <cstdlib>
#include <iostream>
using namespace senad;
void require(bool ok, const char *msg) {
  if (!ok)
    throw std::runtime_error(msg);
}
Grid room() {
  Grid g(180, 140, .05, {-4.5, -3.5});
  for (int y = 0; y < 140; y++)
    for (int x = 0; x < 180; x++)
      g.cells[x + y * 180] =
          (x == 2 || x == 177 || y == 2 || y == 137 || (x == 45 && y < 60) ||
           (y == 110 && x > 100) || (x == 147 && y < 44))
              ? 8
              : -8;
  return g;
}
int main(int argc, char **argv) {
  Overlap audit(5, 5);
  auto marker = [](int x, int y) { return x == 2 && y == 2 ? 0 : 205; };
  audit.add(0, 0, 5, 5, marker);
  require(audit.gray(12) == 205, "single source");
  audit.add(0, 0, 5, 5,
            [](int x, int y) { return x == 3 && y == 2 ? 0 : 254; });
  require(audit.gray(12) == 254, "neighbor tolerance");
  audit.add(0, 0, 5, 5, [](int, int) { return 254; });
  require(audit.gray(12) == 0, "missed conflict");
  Grid mask(5, 5, .05, {0, 0});
  for (int i = 0; i < 25; ++i)
    mask.quality.push_back(audit.gray(i));
  Scan duplicate(100, mask.center(11));
  require(mask.inspect({}, duplicate).conflicts == 1,
          "duplicate endpoint votes");
  auto m = std::make_shared<Atlas>(room());
  Pose truth{{.2, .15}, .12};
  auto s = m->grid.simulate(truth);
  Grid rays(100, 100, .05, {-2.5, -2.5});
  rays.insert({}, {{1, 0}, {1, 0}, {2, 0}});
  require(rays.at({1, 0}) == 5 && rays.at({.5, 0}) == -1, "duplicate rays");
  rays.insert({}, {{2, 0}});
  require(rays.at({1, 0}) == 4 && rays.at({.5, 0}) == -2, "stale cell marks");
  Local lost;
  lost.filter.speed = 1.;
  lost.process(.1, {}, {}, {}, 0);
  require(!lost.good && lost.filter.pose.t.isZero(), "blind coasting");
  Grid corridor(240, 120, .05, {-6, -3});
  for (int i = 0; i < 240; i++) {
    corridor.cells[i + 240 * 30] = 8;
    corridor.cells[i + 240 * 90] = 8;
  }
  Scan parallel;
  for (int i = 20; i < 220; i += 2) {
    parallel.push_back(corridor.center(i + 240 * 30));
    parallel.push_back(corridor.center(i + 240 * 90));
  }
  lost.map = std::make_unique<Atlas>(std::move(corridor));
  lost.filter.speed = 1.;
  lost.process(.1, parallel, {}, {}, 0);
  require(lost.unsupported_axis && !lost.good && lost.filter.pose.t.isZero(),
          "weak coasting");
  lost.process(.1, parallel, .1, {}, 0);
  require(!lost.unsupported_axis && lost.good, "wheel recovery");
  auto copy = m->grid.cells;
  Engine e({});
  e.atlas = m;
  e.reset({{.38, .21}, .24}, Mode::Soft);
  require(e.pose().t.x() == .38, "click");
  for (int i = 0; i < 15; i++)
    e.process(i * .1, s, 0., 0.);
  std::cout << e.state << " " << e.pose().t.transpose() << " " << e.score
            << std::endl;
  require(e.state == "TRACKING" && e.pose().near(truth, .04, .025), "soft");
  require(!e.process(.1, s), "timestamp");
  Engine wide({});
  wide.atlas = m;
  wide.reset(truth, Mode::Global);
  wide.pending = std::async(std::launch::async, [&] {
    return std::vector<Fit>{m->check(truth, s, V::Zero())};
  });
  wide.pending.wait();
  wide.process(0, s);
  require(!wide.hypotheses.tracks.empty() && wide.hypotheses.tracks[0].age == 1,
          "global double count");
  for (int i = 1; i < 5; i++)
    wide.process(.1 * i, s, 0., 0.);
  require(!wide.confirmed, "premature lock");
  wide.process(.5, s, 0., 0.);
  require(wide.confirmed, "six distinct observations");
  wide.process(1.5, s, 0., 0.);
  require(!wide.confirmed && wide.mode == Mode::Recovery, "recovery gap");
  wide.reset(truth, Mode::Soft);
  wide.process(2.5, s, 0., 0.);
  require(wide.mode == Mode::Soft && !wide.pending.valid(),
          "manual window lost");
  e.reset(truth, Mode::Hard);
  e.process(2, s);
  require(e.state == "HARD_LOCAL" && e.score == -1, "hard");
  require(copy == m->grid.cells, "reference changed");
  auto all = m->search({}, s, V::Zero(), true);
  require(std::any_of(all.begin(), all.end(),
                      [&](auto &v) { return v.p.near(truth, .05, .04); }),
          "global");
  std::atomic<bool> stop{true};
  require(m->search({}, s, V::Zero(), true, &stop).empty(),
          "global cancellation");
  for (double r : {.035, .05, .16}) {
    Grid g = room();
    g.r = r;
    Atlas edge(std::move(g));
    Pose q{edge.grid.origin + V(6 * r, 7 * r), -.4};
    auto boundary = edge.grid.simulate(q);
    require(boundary.size() >= 20, "boundary scan");
    auto ref =
        edge.search({}, boundary, V::Zero(), true, nullptr, false, false);
    auto fast = edge.search({}, boundary, V::Zero(), true);
    require(ref.size() == fast.size(), "bounded size");
    for (size_t i = 0; i < ref.size(); ++i)
      require(ref[i].p.near(fast[i].p, 0, 0) && ref[i].score == fast[i].score,
              "bounded mismatch");
  }
  Hypotheses wider;
  Pose far = truth;
  far.t.x() += .55;
  std::optional<Pose> fixed;
  for (int i = 0; i < 6; i++)
    fixed = wider.soft(*m, {}, {}, s, V::Zero(), far, false, true);
  require(wider.expanded && fixed && fixed->near(truth, .05, .04),
          "expanded recovery");
  wider = {};
  wider.soft(*m, {}, {}, s, V::Zero(), truth, false, true);
  require(!wider.expanded && !wider.tracks.empty(), "unnecessary expansion");
  Fit a = m->check(truth, s, V::Zero());
  JointWindow window;
  for (int i = 0; i < 10; i++)
    window.add({}, s);
  require(window.views.size() == 1 && !window.improve(*m, a, {}, s, V::Zero()),
          "duplicate view");
  for (int i = 1; i <= 5; i++) {
    Pose rel = step(-.1 * i, .02 * i, 1.);
    window.add(rel, m->grid.simulate(truth * rel));
  }
  Fit biased = a;
  biased.p.t.x() += .04;
  verify(biased, m->grid, m->fine, s, V::Zero());
  auto improved = window.improve(*m, biased, {}, s, V::Zero());
  require(window.views.size() == 4 && improved &&
              improved->p.near(truth, .02, .02),
          "joint correction");
  auto obstructed = window;
  obstructed.views.front().points.assign(80, V::Zero());
  require(!obstructed.improve(*m, biased, {}, s, V::Zero()), "bad history");
  Grid uncertain = m->grid;
  uncertain.quality.assign(uncertain.cells.size(), 0);
  Atlas untrusted(std::move(uncertain));
  auto discounted = untrusted.check(truth, s, V::Zero());
  require(discounted.raw_score > .9 && discounted.support < .3 &&
              !discounted.valid(),
          "conflict-only lock");
  require(a.valid() && std::abs(a.score - a.raw_score) < 1e-9,
          "unmasked score");
  Fit b = a;
  b.p.t.x() += 1;
  Hypotheses h;
  for (int i = 0; i < 10; i++)
    require(!h.update(*m, {}, {}, s, V::Zero(), {a, b}), "twins");
  require(h.conflict.has_value(), "no conflict");
  require(h.tracks.size() == 2 && std::abs(h.tracks[0].probability - .5) < 1e-6,
          "stationary posterior");
  require(!h.update(*m, {}, {}, s, V::Zero(), {a}), "lost rival at rest");
  Hypotheses ranked;
  Fit runner = b, third = b;
  runner.score = .65;
  runner.log_likelihood = a.log_likelihood - .75;
  third.p.t.y() += 1;
  third.log_likelihood = a.log_likelihood - 1.;
  ranked.update(*m, {}, {}, s, V::Zero(), {a, runner, third});
  require(ranked.conflict && ranked.gap < .001, "lower-ranked rival ignored");
  Hypotheses views;
  views.update(*m, {}, {}, s, V::Zero(), {a});
  auto advance = step(.16, 0, 1.);
  views.update(*m, advance, advance, m->grid.simulate(truth * advance),
               V::Zero(), {});
  require(!views.tracks.empty() && views.tracks.front().age == 2 &&
              views.tracks.front().anchor.near(advance, .001, .001),
          "motion evidence missing");
  auto shifted = m->grid.simulate(truth * advance);
  require(!h.update(*m, advance, advance, shifted, V::Zero(), {}),
          "one clear scan after conflict locked");
  require(!h.update(*m, {}, advance, shifted, V::Zero(), {}),
          "two clear scans after conflict locked");
  require(h.update(*m, {}, advance, shifted, V::Zero(), {}).has_value(),
          "stable leader failed to recover");
  std::vector<Fit> many{a};
  for (int i = 1; i <= 8; ++i) {
    Fit v = third;
    v.p.t.x() += i;
    v.log_likelihood = a.log_likelihood - i;
    v.score = i == 8 ? a.score : .6;
    many.push_back(v);
  }
  Hypotheses crowded;
  crowded.update(*m, {}, {}, s, V::Zero(), many);
  require(crowded.conflict && crowded.tracks.size() == 8,
          "pruning hid ninth rival");
  auto wall = room();
  for (int j = 0; j < 140; j++)
    wall.cells[j * 180 + 105] = 8;
  Atlas wm(wall);
  Fit blocked;
  blocked.p = truth;
  verify(blocked, wall, wm.fine, s, V::Zero());
  require(!blocked.valid() && blocked.blocked > .12, "wall");
  Filter f;
  Fit line;
  line.score = 1;
  line.info.diagonal() << 0, 100, 200;
  line.p = {{.1, .1}, 0};
  require(f.correct(line, .1) && f.weak && std::abs(f.pose.t.x()) < 1e-6 &&
              f.pose.t.y() > .01,
          "corridor");
  auto points = deskew({1, 1}, 0, 0, .1, .1, 10, {}, 1, 0);
  require(std::abs(points.front().x() - .9) < 1e-6, "deskew");
  Engine moving({});
  moving.atlas = m;
  moving.reset(truth, Mode::Soft);
  for (int i = 0; i < 70; i++) {
    auto p = truth * step(.15, 0, .1 * i);
    moving.process(.1 * i, m->grid.simulate(p), .15, 0.);
  }
  require(moving.state == "TRACKING" &&
              moving.pose().near(truth * step(.15, 0, 6.9), .06, .03),
          "moving");
  require(moving.local.window.size() > 2, "frozen local");
  auto unchanged = m->grid.cells;
  Changes scene;
  Scan clutter = s;
  for (int j = 0; j < 50; j++)
    clutter.push_back(V(.5, .001 * j));
  auto filtered = scene.observe(*m, truth, clutter, true);
  require(filtered.size() < clutter.size() && scene.suspected >= 50 &&
              unchanged == m->grid.cells,
          "dynamic");
  Engine mapping({});
  for (int i = 0; i < 50; i++)
    mapping.process(.1 * i, m->grid.simulate(truth * step(.2, 0, .1 * i)), .2,
                    0.);
  require(mapping.graph.nodes.size() >= 4 &&
              mapping.pose().near(step(.2, 0, 4.9), .07, .03),
          "mapping drift");
  require(Graph::errorRatio({{.055, 0}, .03}, {}, false) > 1.,
          "joint graph residual");
  Graph held;
  for (int i = 0; i < 9; ++i)
    held.add(truth * step(.25, 0, i),
             m->grid.simulate(truth * step(.25, 0, i)));
  auto expected = held.relative(0, 8);
  auto prior_edges = held.edges.size();
  auto prior_tail = held.nodes.back().p;
  auto saved = held.nodes[6].s;
  held.nodes[6].s.clear();
  require(!held.propose(0, 8, expected, m.get()) &&
              held.edges.size() == prior_edges &&
              held.nodes.back().p.near(prior_tail, 1e-12, 1e-12),
          "held-out rollback");
  held.nodes[6].s = saved;
  require(held.propose(0, 8, expected, m.get()), "verified closure");
  Graph g;
  for (int i = 0; i < 6; i++)
    g.add({{.3 * i, 0}, 0}, s);
  auto end = g.nodes.back().p;
  require(!g.propose(0, 5, {{-1, 0}, 0}) &&
              g.nodes.back().p.near(end, 1e-9, 1e-9),
          "rollback");
#ifdef SENAD_ISAM2
  require(g.incremental.factors() == 0, "rejected edge left in iSAM2");
#endif
  require(g.propose(0, 5, {{1.47, 0}, 0}), "loop");
#ifdef SENAD_ISAM2
  require(g.incremental.factors() == g.edges.size(), "factor count");
#endif
  auto path =
      fs::temp_directory_path() /
      ("senad-" +
       std::to_string(
           std::chrono::steady_clock::now().time_since_epoch().count()));
  g.save(path);
  auto reloaded = Grid::load(path / "map.yaml");
  require(reloaded.w == g.render().w, "snapshot");
  auto restored = Graph::load(path, {});
  require(restored.render().cells == g.render().cells &&
              restored.edges.size() == g.edges.size(),
          "session round trip");
#ifdef SENAD_ISAM2
  require(restored.incremental.factors() == 0, "unexpected cache");
  require(restored.propose(1, 5, restored.relative(1, 5)) &&
              restored.incremental.factors() == restored.edges.size(),
          "restore graph into iSAM2");
#endif
  bool rejected = false;
  try {
    Graph::load(path, {{.1, 0}, 0});
  } catch (const std::runtime_error &) {
    rejected = true;
  }
  require(rejected, "extrinsics mismatch");
  std::ofstream(path / "session.txt", std::ios::trunc) << "SENAD2D 1";
  rejected = false;
  try {
    Graph::load(path, {});
  } catch (const std::runtime_error &) {
    rejected = true;
  }
  require(rejected, "truncated state");
  fs::remove_all(path);
  Engine first({});
  first.process(0, s);
  first.graph.save(path);
  Engine second({});
  second.resume(path);
  for (int i = 0; i < 8; i++)
    second.process(.1 * i, s, .2, 0.);
  require(second.resuming && second.graph.nodes.size() == 1, "moving resume");
  for (int i = 8; i < 14; i++)
    second.process(.1 * i, s, 0., 0.);
  require(!second.resuming, "resume gate");
  for (int i = 1; i <= 20; i++)
    second.process(1.3 + .1 * i, m->grid.simulate(truth * step(.2, 0, .1 * i)),
                   .2, 0.);
  require(second.graph.nodes.size() > 1, "append after resume");
  fs::remove_all(path);
  Pose motion{{.06, .01}, .018};
  auto odom = scanMotion(s, m->grid.simulate(truth * motion), {});
  require(odom && odom->near(motion, .03, .02), "laser increment");
  require(!scanMotion(parallel, parallel, {}), "corridor laser inversion");
  std::cout << "PASS simulation\n";
  if (argc == 3 || argc == 4) {
    std::ifstream optimized;
    if (argc == 4)
      optimized.open(argv[3]);
    bool adaptive = std::getenv("SENAD_TEST_ADAPTIVE") != nullptr;
    auto distance = std::getenv("SENAD_TEST_DISTANCE");
    double offset = distance ? std::stod(distance) : .2;
    int widened = 0;
    bool joint = std::getenv("SENAD_TEST_JOINT") != nullptr;
    int corrections = 0;
    std::vector<double> latency;
    int optimized_close = 0;
    Atlas site(Grid::load(argv[1]));
    std::ifstream in(argv[2]);
    std::string row;
    int n = 0, accepted = 0, good = 0;
    std::vector<double> ms;
    Hypotheses multi;
    Pose first, seed;
    int locked = 0, close = 0;
    bool done = false;
    while (std::getline(in, row)) {
      std::istringstream r(row);
      Pose p;
      r >> p.t.x() >> p.t.y() >> p.a;
      Pose opt;
      if (argc == 4)
        require(bool(optimized >> opt.t.x() >> opt.t.y() >> opt.a),
                "missing optimized pose");
      Scan scan;
      V v;
      while (r >> v.x() >> v.y())
        scan.push_back(v);
      auto t = std::chrono::steady_clock::now();
      Pose click = p;
      click.t += Eigen::Rotation2Dd(n * 2.4) * V(offset, 0);
      click.a += .15;
      auto peaks = site.search(click, scan, V::Zero());
      ms.push_back(std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t)
                       .count());
      if (!peaks.empty()) {
        ++accepted;
        auto best =
            std::max_element(peaks.begin(), peaks.end(), [](auto &a, auto &b) {
              return a.score < b.score;
            });
        good += best->p.near(p, .1, .05);
      }
      if (n % 6 == 0) {
        multi = {};
        first = p;
        seed = click;
        done = false;
      }
      if (!done) {
        Pose local = first.inv() * p;
        static Pose prev;
        if (n % 6 == 0)
          prev = local;
        auto start = std::chrono::steady_clock::now();
        auto result = multi.soft(site, prev.inv() * local, local, scan,
                                 V::Zero(), seed * local, joint, adaptive);
        if (n % 6 == 5 && multi.expanded)
          ++widened;
        latency.push_back(std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - start)
                              .count());
        corrections += multi.refined;
        prev = local;
        if (result) {
          std::cout << "lock " << n << " error " << (result->t - p.t).norm()
                    << " score " << multi.tracks[0].fit.score << " evidence "
                    << multi.tracks[0].evidence << " gap " << multi.gap << "\n";
          if (!site.grid.quality.empty()) {
            auto evidence = site.grid.inspect(*result, scan);
            std::cout << "overlap_cells " << evidence.overlap
                      << " conflict_cells " << evidence.conflicts << "\n";
          }
          if (argc == 4) {
            std::cout << "optimized_error_m " << (result->t - opt.t).norm()
                      << " reference_delta_m " << (p.t - opt.t).norm() << "\n";
            optimized_close += result->near(opt, .1, .05);
          }
          done = true;
          ++locked;
          close += result->near(p, .1, .05);
        }
      }
      ++n;
    }
    std::cout << "offset " << offset << " adaptive " << adaptive << " widened "
              << widened << "\n";
    std::cout << "six-node groups " << n / 6 << " locked " << locked
              << " close " << close << "\n";
    if (argc == 4) {
      require((optimized >> std::ws).eof(), "extra optimized poses");
      std::cout << "optimized_close " << optimized_close << "/" << locked
                << "\n";
    }
    require(n > 0, "empty replay");
    std::sort(latency.begin(), latency.end());
    std::cout << "joint " << joint << " corrected " << corrections
              << " update_p95_ms " << latency.at(latency.size() * 95 / 100)
              << "\n";
    std::sort(ms.begin(), ms.end());
    std::cout << "nodes " << n << " candidate " << accepted << " close " << good
              << " p95_ms " << ms[int(n * .95)] << "\n";
  }
}
