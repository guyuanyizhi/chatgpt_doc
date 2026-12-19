#include "cartographer_ros/localization_startup.h"

int main() {
  for (int mask = 0; mask < 32; ++mask) {
    const bool global = mask & 1, grid = mask & 2, pure = mask & 4;
    const bool state = mask & 8, frozen = mask & 16;
    const bool mapping = !global && !pure;
    const bool allowed = (!global || (grid && (!pure || state))) && (mapping || !state || frozen);
    try {
      cartographer_ros::ValidateLocalizationStartup(global, grid, pure, state, frozen);
      if (!allowed) return 1;
    } catch (const std::invalid_argument&) {
      if (allowed) return 2;
    }
  }
  return 0;
}
