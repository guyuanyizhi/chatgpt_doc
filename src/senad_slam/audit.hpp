#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>
namespace senad {
// Accumulate independent evidence from submaps on a shared lattice.
// Each input is one complete submap, never the blended image.
struct Overlap {
  int w, h;
  std::vector<uint8_t> flags;
  Overlap(int width, int height) : w(width), h(height), flags(size_t(w) * h) {}
  template <class Pixel> void add(int x0, int y0, int x1, int y1, Pixel pixel) {
    for (int y = std::max(0, y0); y < std::min(h, y1); ++y)
      for (int x = std::max(0, x0); x < std::min(w, x1); ++x) {
        int value = pixel(x, y);
        if (value >= 89 && value <= 205)
          continue;
        auto &bits = flags[y * w + x];
        if (bits & 1)
          bits |= 2;
        bits |= 1;
        if (value < 89) {
          bits |= 4;
          continue;
        }
        // Ignore free votes adjacent to a wall or an unknown boundary.
        bool interior = true;
        for (int j = -1; j <= 1 && interior; j++)
          for (int i = -1; i <= 1; i++)
            if (pixel(x + i, y + j) <= 205) {
              interior = false;
              break;
            }
        if (interior)
          bits |= 8;
      }
  }
  int gray(int k) const {
    const auto b = flags[k];
    if ((b & 12) == 12)
      return 0;
    return (b & 2) ? 254 : 205;
  }
};
} // namespace senad
