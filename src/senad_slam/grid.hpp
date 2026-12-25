#pragma once
#include <Eigen/Dense>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <queue>
#include <yaml-cpp/yaml.h>
namespace senad {
namespace fs = std::filesystem;
using V = Eigen::Vector2d;
using Scan = std::vector<V>;
using M = Eigen::Matrix3d;
using D = Eigen::Vector3d;
constexpr double pi = 3.141592653589793;
inline double wrap(double a) { return std::remainder(a, 2 * pi); }
struct Pose {
  V t = V::Zero();
  double a = 0;
  V apply(V v) const { return t + Eigen::Rotation2Dd(a) * v; }
  Pose operator*(Pose q) const { return {apply(q.t), wrap(a + q.a)}; }
  Pose inv() const { return {Eigen::Rotation2Dd(-a) * (-t), -a}; }
  Pose scale(double f) const { return {t * f, a * f}; }
  bool near(Pose p, double d, double r) const {
    return (t - p.t).norm() <= d && std::abs(wrap(a - p.a)) <= r;
  }
};
inline Pose step(double v, double w, double dt) {
  return {Eigen::Rotation2Dd(w * dt * .5) * V(v * dt, 0), w * dt};
}
struct Grid {
  int w, h;
  double r;
  V origin;
  std::vector<int8_t> cells;
  // 0 = conflict, 205 = insufficient overlap, 254 = other overlap.
  std::vector<uint8_t> quality;
  struct Evidence {
    int overlap = 0;
    int conflicts = 0;
  };
  Evidence inspect(Pose pose, const Scan &scan) const {
    Evidence result;
    if (quality.empty())
      return result;
    // Count distinct map cells within one cell of scan endpoints. This
    // measures exposure to mapped conflicts, not a probability of error.
    std::vector<int> seen;
    for (const auto &point : scan) {
      int k = id(pose.apply(point));
      if (k < 0)
        continue;
      int x = k % w, y = k / w;
      for (int j = std::max(0, y - 1); j <= std::min(h - 1, y + 1); ++j)
        for (int i = std::max(0, x - 1); i <= std::min(w - 1, x + 1); ++i) {
          int cell = j * w + i;
          if (quality[cell] != 205)
            seen.push_back(cell);
        }
    }
    std::sort(seen.begin(), seen.end());
    auto end = std::unique(seen.begin(), seen.end());
    result.overlap = end - seen.begin();
    result.conflicts = std::count_if(seen.begin(), end,
                                     [&](int i) { return quality[i] == 0; });
    return result;
  }
  // Only writable grids allocate this scratch space, reused across scans.
  std::vector<uint8_t> marks;
  std::vector<int> touched;
  Grid(int x, int y, double res, V o) : w(x), h(y), r(res), origin(o) {
    if (x <= 0 || y <= 0 || int64_t(x) * y > 16000000 ||
        !(res >= .02 && res <= .2) || !o.allFinite())
      throw std::runtime_error("unsupported grid");
    cells.resize(x * y);
  }
  int id(V p) const {
    V f = (p - origin) / r;
    if (!(f.x() >= 0 && f.y() >= 0 && f.x() < w && f.y() < h))
      return -1;
    return int(f.x()) + w * int(f.y());
  }
  V center(int i) const { return origin + r * V(i % w + .5, i / w + .5); }
  int at(V p) const {
    int i = id(p);
    return i < 0 ? 0 : cells[i];
  }
  static Grid load(fs::path file) {
    auto y = YAML::LoadFile(file.string());
    auto o = y["origin"];
    if (o[2].as<double>() != 0 ||
        y["mode"].as<std::string>("trinary") != "trinary")
      throw std::runtime_error("need unrotated trinary map");
    std::ifstream in(file.parent_path() / y["image"].as<std::string>(),
                     std::ios::binary);
    auto token = [&]() {
      std::string s;
      while (in >> s) {
        if (s[0] != '#')
          return s;
        std::getline(in, s);
      }
      throw std::runtime_error("PGM header");
    };
    if (token() != "P5")
      throw std::runtime_error("need P5");
    int w = std::stoi(token());
    int h = std::stoi(token());
    if (token() != "255")
      throw std::runtime_error("need 8 bit");
    if (in.get() == '\r' && in.peek() == '\n')
      in.get();
    Grid g(w, h, y["resolution"].as<double>(),
           {o[0].as<double>(), o[1].as<double>()});
    double lo = y["free_thresh"].as<double>(),
           hi = y["occupied_thresh"].as<double>();
    bool neg = y["negate"].as<int>(0);
    if (!(lo >= 0 && lo < hi && hi <= 1))
      throw std::runtime_error("thresholds");
    for (int j = h - 1; j >= 0; --j)
      for (int i = 0; i < w; ++i) {
        int c = in.get();
        if (c < 0)
          throw std::runtime_error("short PGM");
        double p = (neg ? c : 255 - c) / 255.;
        g.cells[j * w + i] = p > hi ? 8 : p < lo ? -8 : 0;
      }
    if (y["conflict_image"]) {
      if (neg)
        throw std::runtime_error("conflict mask requires non-negated map");
      in.close();
      in.open(file.parent_path() / y["conflict_image"].as<std::string>(),
              std::ios::binary);
      if (token() != "P5" || std::stoi(token()) != w ||
          std::stoi(token()) != h || token() != "255")
        throw std::runtime_error("conflict mask geometry");
      if (in.get() == '\r' && in.peek() == '\n')
        in.get();
      g.quality.resize(g.cells.size());
      for (int j = h - 1; j >= 0; --j)
        for (int i = 0; i < w; ++i) {
          int c = in.get();
          if (c != 0 && c != 205 && c != 254)
            throw std::runtime_error("invalid conflict mask");
          g.quality[j * w + i] = c;
        }
    }
    return g;
  }
  void save(fs::path dir) const {
    std::ofstream pg(dir / "map.pgm", std::ios::binary), y(dir / "map.yaml");
    pg.exceptions(std::ios::failbit | std::ios::badbit);
    y.exceptions(std::ios::failbit | std::ios::badbit);
    pg << "P5\n" << w << " " << h << "\n255\n";
    for (int j = h - 1; j >= 0; --j)
      for (int i = 0; i < w; ++i) {
        int c = cells[j * w + i];
        pg.put(c >= 3 ? 0 : c < 0 ? 254 : 205);
      }
    y << std::setprecision(17) << "image: map.pgm\nresolution: " << r
      << "\norigin: [" << origin.x() << ", " << origin.y()
      << ", 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    pg.close();
    y.close();
  }
  template <class F> void ray(V a, V b, F visit) const {
    int n = int(std::ceil((a - b).norm() / (r * .65)));
    int prev = -1;
    for (int j = 0; j < n; ++j) {
      int k = id(a + (b - a) * (double(j) / n));
      if (k >= 0 && k != prev && !visit(k))
        break;
      prev = k;
    }
  }
  void insert(Pose p, const Scan &s, V laser = V::Zero()) {
    if (marks.empty())
      marks.resize(cells.size());
    touched.clear();
    auto mark = [&](int k, uint8_t value) {
      if (!marks[k])
        touched.push_back(k);
      marks[k] |= value;
    };
    const V start = p.apply(laser);
    for (auto &v : s) {
      V b = p.apply(v);
      int end = id(b);
      if (end >= 0)
        mark(end, 2);
      ray(start, b, [&](int k) {
        mark(k, 1);
        return true;
      });
    }
    // Apply once per cell, with endpoint hits taking precedence over rays.
    for (int k : touched) {
      cells[k] = marks[k] & 2 ? std::min(12, cells[k] + 5)
                              : std::max(-8, cells[k] - 1);
      marks[k] = 0;
    }
  }
  Scan simulate(Pose p, int beams = 360, double range = 12) const {
    Scan s;
    for (int j = 0; j < beams; j++) {
      V d = Eigen::Rotation2Dd(2 * pi * j / beams) * V(range, 0);
      ray(p.t, p.apply(d), [&](int k) {
        if (cells[k] < 3)
          return true;
        s.push_back(p.inv().apply(center(k)));
        return false;
      });
    }
    return s;
  }
};
// Truncated Euclidean distances, sampled continuously between cell centers.
struct Field {
  int w, h;
  double r;
  V o;
  std::vector<float> d;
  Field(const Grid &g, int stride = 1)
      : w((g.w + stride - 1) / stride), h((g.h + stride - 1) / stride),
        r(g.r * stride), o(g.origin), d(w * h, .6f) {
    for (int k = 0; k < g.w * g.h; k++)
      if (g.cells[k] >= 3) {
        int x = k % g.w / stride, y = k / g.w / stride;
        if (d[y * w + x] == 0)
          continue;
        int n = int(.6 / r);
        for (int j = std::max(0, y - n); j <= std::min(h - 1, y + n); j++)
          for (int i = std::max(0, x - n); i <= std::min(w - 1, x + n); i++) {
            float &z = d[j * w + i];
            z = std::min(
                z, float(r * std::sqrt((i - x) * (i - x) + (j - y) * (j - y))));
          }
      }
  }
  double sample(V p, V *grad = nullptr) const {
    V q = (p - o) / r - V(.5, .5);
    if (!(q.x() >= 0 && q.y() >= 0 && q.x() < w - 1 && q.y() < h - 1)) {
      if (grad)
        grad->setZero();
      return .6;
    }
    int x = q.x(), y = q.y(), k = x + w * y;
    double u = q.x() - x, v = q.y() - y;
    double a = d[k], b = d[k + 1] - a, c = d[k + w] - a,
           e = d[k + w + 1] - a - b - c;
    if (grad)
      *grad = V(b + v * e, c + u * e) / r;
    return a + b * u + c * v + e * u * v;
  }
};
} // namespace senad
