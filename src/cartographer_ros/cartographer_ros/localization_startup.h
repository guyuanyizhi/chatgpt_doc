#pragma once

#include <stdexcept>

namespace cartographer_ros {

// Validate before loading trajectories. Pure global localization needs a frozen reference.
inline void ValidateLocalizationStartup(bool global_matching, bool has_grid,
                                        bool pure_localization, bool has_state,
                                        bool frozen) {
  if (global_matching && pure_localization && !has_state) {
    throw std::invalid_argument(
        "Pure global localization requires --load_state_filename=<map.pbstream>");
  }
  if (global_matching && !has_grid) {
    throw std::invalid_argument(
        "use_global_localization requires --global_map_pgm. "
        "For mapping select warehouse_2d_mapping.lua.");
  }
  if ((global_matching || pure_localization) && has_state && !frozen) {
    throw std::invalid_argument(
        "Localization requires --load_frozen_state=true for a loaded pbstream.");
  }
}

}  // namespace cartographer_ros
