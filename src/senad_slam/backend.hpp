#pragma once
#include "incremental.hpp"
#include "match.hpp"
#include <Eigen/Sparse>
namespace senad {
struct Graph {
  struct Node {
    Pose local, p;
    Scan s;
  };
  using Edge = Constraint;
#ifdef SENAD_ISAM2
  Incremental incremental;
  static constexpr const char *backend = "isam2";
#else
  static constexpr const char *backend = "sparse";
#endif
  void discardLastEdge() {
    edges.pop_back();
#ifdef SENAD_ISAM2
    // A rejected factor may already have changed the Bayes tree.
    // Rebuild lazily from only the committed edges on the next solve.
    incremental.clear();
#endif
  }
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  V laser = V::Zero();
  double laser_yaw = 0;
  int rejected = 0;
  double last_max_ratio = 0;
  // Joint translation/yaw residual in units of the existing edge limits.
  // A simultaneous large rotation and translation may violate the joint
  // budget even if the individual components appear acceptable.
  static double errorRatio(Pose actual, Pose expected, bool loop) {
    return std::hypot((actual.t - expected.t).norm() / (loop ? .13 : .06),
                      wrap(actual.a - expected.a) / (loop ? .06 : .035));
  }
  Pose relative(int i, int j) const { return nodes[i].p.inv() * nodes[j].p; }
  // Incremental active set. Older nodes stay fixed except at loop closure.
  bool solve(int first) {
#ifdef SENAD_ISAM2
    (void)first;
    std::vector<Pose> values;
    for (auto &n : nodes)
      values.push_back(n.p);
    if (!incremental.update(values, edges))
      return false;
    for (size_t i = 0; i < nodes.size(); ++i)
      nodes[i].p = values[i];
    return validate();
#else
    return solveSparse(first);
#endif
  }
  bool solveSparse(int first) {
    using Triplet = Eigen::Triplet<double>;
    first = std::max(1, first);
    int n = 3 * (int(nodes.size()) - first);
    if (n <= 0)
      return true;
    for (int it = 0; it < 8; ++it) {
      Eigen::VectorXd b = Eigen::VectorXd::Zero(n);
      std::vector<Triplet> trip;
      for (auto &e : edges) {
        if (e.j < first)
          continue;
        Pose z = relative(e.i, e.j);
        D r;
        r << z.t - e.z.t, wrap(z.a - e.z.a);
        M A = M::Zero(), B = M::Identity();
        B.topLeftCorner<2, 2>() =
            Eigen::Rotation2Dd(-nodes[e.i].p.a).toRotationMatrix();
        A = -B;
        A(0, 2) = z.t.y();
        A(1, 2) = -z.t.x();
        M W = M::Identity();
        W(2, 2) = 9;
        if (e.loop)
          W *= 3. / (1. + r.dot(W * r) / .09);
        auto add = [&](int i, int j, const M &x) {
          if (i < first || j < first)
            return;
          for (int a = 0; a < 3; a++)
            for (int c = 0; c < 3; c++)
              trip.emplace_back(3 * (i - first) + a, 3 * (j - first) + c,
                                x(a, c));
        };
        add(e.i, e.i, A.transpose() * W * A);
        add(e.i, e.j, A.transpose() * W * B);
        add(e.j, e.i, B.transpose() * W * A);
        add(e.j, e.j, B.transpose() * W * B);
        if (e.i >= first)
          b.segment<3>(3 * (e.i - first)) -= A.transpose() * W * r;
        b.segment<3>(3 * (e.j - first)) -= B.transpose() * W * r;
      }
      Eigen::SparseMatrix<double> H(n, n);
      H.setFromTriplets(trip.begin(), trip.end());
      Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(H);
      if (solver.info() != Eigen::Success)
        return false;
      Eigen::VectorXd dx = solver.solve(b);
      if (!dx.allFinite())
        return false;
      for (int i = first; i < int(nodes.size()); i++) {
        auto &p = nodes[i].p;
        p.t += dx.segment<2>(3 * (i - first));
        p.a = wrap(p.a + dx(3 * (i - first) + 2));
      }
      if (dx.norm() < 1e-6)
        break;
    }
    return validate();
  }
  bool validate() {
    last_max_ratio = 0;
    for (const auto &e : edges) {
      const double ratio = errorRatio(relative(e.i, e.j), e.z, e.loop);
      if (!std::isfinite(ratio))
        return false;
      last_max_ratio = std::max(last_max_ratio, ratio);
    }
    return last_max_ratio <= 1.;
  }
  bool propose(int i, int j, Pose z, const Atlas *reference = nullptr) {
    if (i < 0 || j <= i || j >= int(nodes.size()) || !z.t.allFinite() ||
        !std::isfinite(z.a) || (reference && j - i < 7)) {
      ++rejected;
      return false;
    }
    std::vector<Pose> backup;
    for (auto &n : nodes)
      backup.push_back(n.p);
    edges.push_back({i, j, z, true});
    if (solve(1)) {
      if (!reference)
        return true;
      // Hold out j-2 during candidate generation. Check that observation
      // directly at the optimized pose, without fitting it to the reference.
      Fit held;
      held.p = backup[i] * nodes[i].p.inv() * nodes[j - 2].p;
      verify(held, reference->grid, reference->fine, nodes[j - 2].s, laser);
      if (held.valid() && held.score >= .7)
        return true;
    }
    discardLastEdge();
    for (size_t k = 0; k < nodes.size(); k++)
      nodes[k].p = backup[k];
    ++rejected;
    return false;
  }
  void add(Pose local, const Scan &s) {
    int j = nodes.size();
    if (!j) {
      nodes.push_back({local, local, s});
      return;
    }
    if (local.near(nodes.back().local, .22, .19))
      return;
    Pose z = nodes.back().local.inv() * local;
    nodes.push_back({local, nodes.back().p * z, s});
    edges.push_back({j - 1, j, z, false});
    // Add a scan-to-keyframe factor to the active eight-pose window.
    if (j >= 3) {
      int i = j - 3;
      Grid g(480, 480, .05, nodes[i].p.t - V(12, 12));
      g.insert(nodes[i].p, nodes[i].s, laser);
      Atlas anchor(std::move(g));
      auto f = anchor.check(nodes[j].p, s, laser);
      if (f.valid() && !f.weak() && f.score > .73 &&
          nodes[j].p.near(f.p, .08, .05)) {
#ifdef SENAD_ISAM2
        // Incremental relinearization can affect nodes outside the window.
        int first = 1;
#else
        int first = std::max(1, j - 7);
#endif
        std::vector<Pose> old;
        for (int k = first; k <= j; ++k)
          old.push_back(nodes[k].p);
        edges.push_back({i, j, nodes[i].p.inv() * f.p, false});
        if (!solve(first)) {
          discardLastEdge();
          for (int k = first; k <= j; ++k)
            nodes[k].p = old[k - first];
          ++rejected;
        }
      }
    }
    if (j < 24 || j % 4)
      return;
    for (int i = 0; i < j - 20; i += 4) {
      if ((nodes[i].p.t - nodes[j].p.t).norm() > 1.5)
        continue;
      Grid g(480, 480, .05, nodes[i].p.t - V(12, 12));
      for (int k = i; k < i + 5; k++)
        g.insert(nodes[k].p, nodes[k].s, laser);
      Atlas m(std::move(g));
      auto peaks = m.search(nodes[j].p, s, laser);
      std::sort(peaks.begin(), peaks.end(),
                [](auto &a, auto &b) { return a.score > b.score; });
      if (peaks.empty() || peaks[0].weak() || peaks[0].score < .8)
        continue;
      auto best = peaks[0];
      bool tied = false;
      for (auto &v : peaks)
        if (v.score > best.score - .07 && !best.p.near(v.p, .1, .05))
          tied = true;
      Pose prev = best.p * z.inv();
      auto check = m.check(prev, nodes[j - 1].s, laser);
      if (!tied && check.valid() && check.score > .75 &&
          prev.near(check.p, .06, .04)) {
        if (propose(i, j, nodes[i].p.inv() * best.p, &m))
          break;
      }
    }
  }
  Grid render() const {
    if (nodes.empty())
      throw std::runtime_error("no keyframes");
    V lo = nodes[0].p.t, hi = lo;
    for (auto &n : nodes)
      for (auto &v : n.s) {
        lo = lo.cwiseMin(n.p.apply(v));
        hi = hi.cwiseMax(n.p.apply(v));
      }
    V span = (hi - lo) / .05;
    if (span.maxCoeff() > 16000000)
      throw std::runtime_error("map too large");
    Grid g(int(span.x()) + 41, int(span.y()) + 41, .05, lo - V(1, 1));
    for (auto &n : nodes)
      g.insert(n.p, n.s, laser);
    return g;
  }
  // The raster and graph.txt are views. This versioned file retains
  // the measurements required to construct new constraints after restart.
  void writeState(fs::path file) const {
    std::ofstream out(file);
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(17) << "SENAD2D 1 " << laser.x() << " "
        << laser.y() << " " << laser_yaw << " " << nodes.size() << " "
        << edges.size() << "\n";
    auto pose = [&](Pose p) {
      out << p.t.x() << " " << p.t.y() << " " << p.a << " ";
    };
    for (auto &n : nodes) {
      pose(n.local);
      pose(n.p);
      out << n.s.size();
      for (auto &v : n.s)
        out << " " << v.x() << " " << v.y();
      out << "\n";
    }
    for (auto &e : edges) {
      out << e.i << " " << e.j << " " << e.loop << " ";
      pose(e.z);
      out << "\n";
    }
    out << "END\n";
    out.close();
  }
  static Graph load(fs::path dir, Pose extrinsic) {
    std::ifstream in(dir / "session.txt");
    Graph g;
    size_t n = 0, m = 0;
    std::string tag;
    int version = 0;
    auto check = [](bool ok) {
      if (!ok)
        throw std::runtime_error(
            "invalid session or different laser extrinsics");
    };
    auto readPose = [&]() {
      Pose p;
      check(bool(in >> p.t.x() >> p.t.y() >> p.a) && p.t.allFinite() &&
            p.t.norm() < 1e5 && std::isfinite(p.a));
      return p;
    };
    check(bool(in >> tag >> version) && tag == "SENAD2D" && version == 1);
    auto sensor = readPose();
    check(sensor.near(extrinsic, 1e-6, 1e-6));
    g.laser = sensor.t;
    g.laser_yaw = sensor.a;
    check(bool(in >> n >> m) && n > 0 && n <= 1000000 && m >= n - 1 &&
          m <= 4 * n);
    for (size_t i = 0; i < n; i++) {
      Pose l = readPose(), p = readPose();
      size_t count;
      check(bool(in >> count) && count >= 20 && count <= 4096);
      Scan points(count);
      for (auto &v : points)
        check(bool(in >> v.x() >> v.y()) && v.allFinite() && v.norm() < 100);
      g.nodes.push_back({l, p, std::move(points)});
    }
    std::vector<bool> connected(n);
    for (size_t k = 0; k < m; k++) {
      int i, j;
      bool loop;
      check(bool(in >> i >> j >> loop) && i >= 0 && j > i && size_t(j) < n);
      Pose z = readPose();
      check(errorRatio(g.relative(i, j), z, loop) <= 1.000001);
      if (!loop && j == i + 1)
        connected[j] = true;
      g.edges.push_back({i, j, z, loop});
    }
    check(std::all_of(connected.begin() + 1, connected.end(),
                      [](bool v) { return v; }));
    check(bool(in >> tag) && tag == "END" && (in >> std::ws).eof());
    return g;
  }
  void save(fs::path dir) const {
    // The published and saved poses are identical. Never optimize during I/O.
    if (nodes.empty() || fs::exists(dir))
      throw std::runtime_error("need nodes and unused version path");
    auto temp = fs::path(dir.string() + ".partial");
    if (!fs::create_directory(temp))
      throw std::runtime_error("snapshot busy");
    try {
      auto g = render();
      g.save(temp);
      std::ofstream out(temp / "graph.txt");
      out.exceptions(std::ios::badbit | std::ios::failbit);
      out << std::setprecision(17);
      for (auto &n : nodes)
        out << "v " << n.p.t.transpose() << " " << n.p.a << "\n";
      for (auto &e : edges)
        out << "e " << e.i << " " << e.j << " " << e.z.t.transpose() << " "
            << e.z.a << " " << e.loop << "\n";
      out.close();
      writeState(temp / "session.txt");
      Grid::load(temp / "map.yaml");
      fs::rename(temp, dir);
    } catch (...) {
      fs::remove_all(temp);
      throw;
    }
  }
};
} // namespace senad
