#include "match.hpp"
#include <iostream>
#include <sstream>
using namespace senad;
int main(int argc, char **argv) {
  if (argc != 3)
    return 2;
  Atlas m(Grid::load(argv[1]));
  std::ifstream in(argv[2]);
  std::string line;
  int n = 0, found = 0;
  std::vector<double> times[2];
  while (std::getline(in, line)) {
    std::istringstream row(line);
    Pose p;
    if (!(row >> p.t.x() >> p.t.y() >> p.a))
      return 2;
    Scan s;
    V v;
    while (row >> v.x() >> v.y())
      s.push_back(v);
    if (s.size() < 20)
      return 2;
    std::vector<Fit> results[2];
    for (int i = 0; i < 2; ++i) {
      int mode = (n + i) % 2;
      auto start = std::chrono::steady_clock::now();
      results[mode] = m.search({}, s, V::Zero(), true, nullptr, false, mode);
      times[mode].push_back(std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - start)
                                .count());
    }
    if (results[0].size() != results[1].size())
      return 1;
    for (size_t j = 0; j < results[0].size(); j++) {
      auto &a = results[0][j], &b = results[1][j];
      if (!a.p.near(b.p, 0, 0) || a.score != b.score)
        return 1;
    }
    found += !results[0].empty();
    n++;
  }
  if (!n)
    return 2;
  std::cout << "identical " << n << " nonempty " << found << "\n";
  for (auto &t : times) {
    std::sort(t.begin(), t.end());
    std::cout << "median_ms " << t[n / 2] << " p95_ms " << t[n * 95 / 100]
              << "\n";
  }
}
