/*
 * Copyright 2024 The Cartographer Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "cartographer_ros/global_map_loader.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "cartographer/mapping/2d/map_limits.h"
#include "cartographer/mapping/value_conversion_tables.h"
#include "glog/logging.h"
#include "yaml-cpp/yaml.h"

namespace cartographer_ros {

namespace {

struct MapYamlData {
  std::string image_path;
  std::string mode = "trinary";
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  bool negate = false;
  double occupied_thresh = 0.65;
  double free_thresh = 0.196;
};

std::string ToLower(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](char c) {
    return static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  });
  return value;
}

std::string GetExtension(const std::string& path) {
  const std::size_t slash = path.find_last_of("/\\");
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string::npos ||
      (slash != std::string::npos && dot < slash)) {
    return "";
  }
  return ToLower(path.substr(dot));
}

std::string GetDirectory(const std::string& path) {
  const std::size_t slash = path.find_last_of("/\\");
  return slash == std::string::npos ? "" : path.substr(0, slash + 1);
}

std::string ReplaceExtension(const std::string& path,
                             const std::string& extension) {
  const std::size_t slash = path.find_last_of("/\\");
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string::npos ||
      (slash != std::string::npos && dot < slash)) {
    return path + extension;
  }
  return path.substr(0, dot) + extension;
}

template <typename T>
bool ReadYamlScalar(const YAML::Node& root, const std::string& key, T* value) {
  const YAML::Node node = root[key];
  if (!node || !node.IsScalar()) {
    return false;
  }
  try {
    *value = node.as<T>();
    return true;
  } catch (const YAML::Exception&) {
    return false;
  }
}

bool ReadYamlBool(const YAML::Node& root, const std::string& key, bool* value) {
  const YAML::Node node = root[key];
  if (!node || !node.IsScalar()) {
    return false;
  }
  try {
    *value = node.as<bool>();
    return true;
  } catch (const YAML::Exception&) {
    try {
      *value = node.as<int>() != 0;
      return true;
    } catch (const YAML::Exception&) {
      return false;
    }
  }
}

bool ParseMapYaml(const std::string& yaml_filename, MapYamlData* yaml_data) {
  try {
    const YAML::Node root = YAML::LoadFile(yaml_filename);
    if (!root.IsMap()) {
      LOG(ERROR) << "Map yaml root must be a map: " << yaml_filename;
      return false;
    }
    if (!ReadYamlScalar(root, "image", &yaml_data->image_path) ||
        yaml_data->image_path.empty()) {
      LOG(ERROR) << "Map yaml has no valid 'image' field: " << yaml_filename;
      return false;
    }
    if (root["mode"] &&
        !ReadYamlScalar(root, "mode", &yaml_data->mode)) {
      LOG(ERROR) << "Map yaml has invalid 'mode': " << yaml_filename;
      return false;
    }
    yaml_data->mode = ToLower(yaml_data->mode);
    if (yaml_data->mode != "trinary") {
      LOG(ERROR) << "Only map yaml mode 'trinary' is supported, got '"
                 << yaml_data->mode << "': " << yaml_filename;
      return false;
    }
    if (!ReadYamlScalar(root, "resolution", &yaml_data->resolution) ||
        !std::isfinite(yaml_data->resolution) || yaml_data->resolution <= 0.0) {
      LOG(ERROR) << "Map yaml has invalid 'resolution': " << yaml_filename;
      return false;
    }

    const YAML::Node origin = root["origin"];
    if (!origin || !origin.IsSequence() || origin.size() != 3) {
      LOG(ERROR) << "Map yaml 'origin' must contain [x, y, yaw]: "
                 << yaml_filename;
      return false;
    }
    try {
      yaml_data->origin_x = origin[0].as<double>();
      yaml_data->origin_y = origin[1].as<double>();
      const double origin_yaw = origin[2].as<double>();
      if (!std::isfinite(yaml_data->origin_x) ||
          !std::isfinite(yaml_data->origin_y) ||
          !std::isfinite(origin_yaw)) {
        LOG(ERROR) << "Map yaml 'origin' contains a non-finite value: "
                   << yaml_filename;
        return false;
      }
      constexpr double kYawTolerance = 1e-9;
      if (std::abs(origin_yaw) > kYawTolerance) {
        LOG(ERROR) << "Rotated map origins are unsupported (origin yaw="
                   << origin_yaw << "): " << yaml_filename;
        return false;
      }
    } catch (const YAML::Exception&) {
      LOG(ERROR) << "Map yaml has invalid numeric origin: " << yaml_filename;
      return false;
    }

    if (root["negate"] && !ReadYamlBool(root, "negate", &yaml_data->negate)) {
      LOG(ERROR) << "Map yaml has invalid 'negate': " << yaml_filename;
      return false;
    }
    if (root["occupied_thresh"] &&
        !ReadYamlScalar(root, "occupied_thresh",
                        &yaml_data->occupied_thresh)) {
      LOG(ERROR) << "Map yaml has invalid 'occupied_thresh': " << yaml_filename;
      return false;
    }
    if (root["free_thresh"] &&
        !ReadYamlScalar(root, "free_thresh", &yaml_data->free_thresh)) {
      LOG(ERROR) << "Map yaml has invalid 'free_thresh': " << yaml_filename;
      return false;
    }
    if (!std::isfinite(yaml_data->free_thresh) ||
        !std::isfinite(yaml_data->occupied_thresh) ||
        yaml_data->free_thresh < 0.0 || yaml_data->occupied_thresh > 1.0 ||
        yaml_data->free_thresh >= yaml_data->occupied_thresh) {
      LOG(ERROR) << "Map yaml must satisfy 0 <= free_thresh < "
                    "occupied_thresh <= 1: "
                 << yaml_filename;
      return false;
    }
    return true;
  } catch (const YAML::Exception& error) {
    LOG(ERROR) << "Cannot parse map yaml " << yaml_filename << ": "
               << error.what();
    return false;
  }
}

bool SkipPgmWhitespaceAndComments(std::istream* stream) {
  while (true) {
    const int next = stream->peek();
    if (next == '#') {
      std::string comment;
      std::getline(*stream, comment);
      continue;
    }
    if (std::isspace(next)) {
      stream->get();
      continue;
    }
    return next != std::char_traits<char>::eof();
  }
}

bool ReadPgmToken(std::istream* stream, std::string* token) {
  token->clear();
  if (!SkipPgmWhitespaceAndComments(stream)) {
    return false;
  }
  while (true) {
    const int next = stream->peek();
    if (next == std::char_traits<char>::eof() || std::isspace(next) ||
        next == '#') {
      break;
    }
    token->push_back(static_cast<char>(stream->get()));
  }
  return !token->empty();
}

bool ReadPgmImage(const std::string& pgm_filename, int* width, int* height,
                  std::vector<uint8_t>* image_data) {
  std::ifstream pgm_file(pgm_filename, std::ios::binary);
  if (!pgm_file.is_open()) {
    LOG(ERROR) << "Cannot open PGM file: " << pgm_filename;
    return false;
  }

  std::string magic;
  std::string width_token;
  std::string height_token;
  std::string max_value_token;
  if (!ReadPgmToken(&pgm_file, &magic) ||
      !ReadPgmToken(&pgm_file, &width_token) ||
      !ReadPgmToken(&pgm_file, &height_token) ||
      !ReadPgmToken(&pgm_file, &max_value_token)) {
    LOG(ERROR) << "Incomplete PGM header: " << pgm_filename;
    return false;
  }
  if (magic != "P5") {
    LOG(ERROR) << "Unsupported PGM format (need binary P5): " << pgm_filename;
    return false;
  }

  try {
    *width = std::stoi(width_token);
    *height = std::stoi(height_token);
    const int max_value = std::stoi(max_value_token);
    if (*width <= 0 || *height <= 0 || max_value != 255) {
      LOG(ERROR) << "Unsupported PGM dimensions/bit depth (need 8-bit): "
                 << pgm_filename;
      return false;
    }
  } catch (const std::exception&) {
    LOG(ERROR) << "Invalid numeric value in PGM header: " << pgm_filename;
    return false;
  }

  const uint64_t num_pixels = static_cast<uint64_t>(*width) *
                              static_cast<uint64_t>(*height);
  constexpr uint64_t kMaxPixels = 100000000ULL;
  if (num_pixels == 0 || num_pixels > kMaxPixels ||
      num_pixels >
          static_cast<uint64_t>(std::numeric_limits<std::size_t>::max())) {
    LOG(ERROR) << "PGM dimensions are too large: " << pgm_filename;
    return false;
  }

  // Exactly one whitespace character separates maxval from the binary raster.
  const int separator = pgm_file.get();
  if (separator == std::char_traits<char>::eof() || !std::isspace(separator)) {
    LOG(ERROR) << "PGM header has no raster separator: " << pgm_filename;
    return false;
  }
  if (separator == '\r' && pgm_file.peek() == '\n') {
    pgm_file.get();
  }

  image_data->resize(static_cast<std::size_t>(num_pixels));
  pgm_file.read(reinterpret_cast<char*>(image_data->data()),
                static_cast<std::streamsize>(num_pixels));
  if (!pgm_file || pgm_file.gcount() !=
                       static_cast<std::streamsize>(num_pixels)) {
    LOG(ERROR) << "PGM raster is truncated: " << pgm_filename;
    return false;
  }
  return true;
}

std::string ResolveYamlPath(const std::string& input_path) {
  const std::string extension = GetExtension(input_path);
  if (extension == ".yaml" || extension == ".yml") {
    return input_path;
  }
  const auto file_exists = [](const std::string& path) {
    std::ifstream file(path);
    return file.good();
  };

  std::string stem = input_path;
  if (extension == ".pgm") {
    stem = ReplaceExtension(input_path, "");
  }
  const std::string yaml_path = stem + ".yaml";
  if (file_exists(yaml_path)) {
    return yaml_path;
  }
  const std::string yml_path = stem + ".yml";
  if (file_exists(yml_path)) {
    return yml_path;
  }
  LOG(ERROR) << "Cannot find map yaml file for '" << input_path
             << "' (tried '" << yaml_path << "' and '" << yml_path << "')";
  return yaml_path;
}

std::string ResolveImagePath(const std::string& yaml_filename,
                             const std::string& image_path) {
  if (!image_path.empty() && (image_path[0] == '/' || image_path[0] == '\\')) {
    return image_path;
  }
  return GetDirectory(yaml_filename) + image_path;
}

}  // namespace

std::shared_ptr<::cartographer::mapping::ProbabilityGrid>
LoadGlobalMapFromPgm(const std::string& map_path) {
  const std::string yaml_filename = ResolveYamlPath(map_path);
  MapYamlData yaml_data;
  if (!ParseMapYaml(yaml_filename, &yaml_data)) {
    return nullptr;
  }
  if (GetExtension(yaml_data.image_path) != ".pgm") {
    LOG(ERROR) << "Only PGM map images are supported, got: "
               << yaml_data.image_path;
    return nullptr;
  }

  const std::string image_filename =
      ResolveImagePath(yaml_filename, yaml_data.image_path);
  int width = 0;
  int height = 0;
  std::vector<uint8_t> image_data;
  if (!ReadPgmImage(image_filename, &width, &height, &image_data)) {
    return nullptr;
  }

  const Eigen::Vector2d max_corner(
      yaml_data.origin_x + width * yaml_data.resolution,
      yaml_data.origin_y + height * yaml_data.resolution);
  ::cartographer::mapping::CellLimits cell_limits(height, width);
  ::cartographer::mapping::MapLimits limits(yaml_data.resolution, max_corner,
                                            cell_limits);
  static auto conversion_tables =
      std::make_shared<::cartographer::mapping::ValueConversionTables>();
  auto probability_grid =
      std::make_shared<::cartographer::mapping::ProbabilityGrid>(
          limits, conversion_tables.get());

  std::size_t known_cells = 0;
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const uint8_t pixel = image_data[y * width + x];
      const double occupancy =
          (yaml_data.negate ? pixel : 255 - pixel) / 255.0;
      if (occupancy > yaml_data.occupied_thresh ||
          occupancy < yaml_data.free_thresh) {
        const Eigen::Array2i cell_index(y, width - 1 - x);
        probability_grid->SetProbability(
            cell_index, occupancy > yaml_data.occupied_thresh ? 0.9f : 0.1f);
        ++known_cells;
      }
    }
  }

  if (known_cells == 0) {
    LOG(ERROR) << "Global map has no known occupied/free cells: "
               << image_filename;
    return nullptr;
  }
  LOG(INFO) << "Loaded global map from " << image_filename << " (" << width
            << "x" << height << ", " << known_cells << " known cells"
            << ", resolution " << yaml_data.resolution << ", origin ("
            << yaml_data.origin_x << ", " << yaml_data.origin_y << "))";
  return probability_grid;
}

}  // namespace cartographer_ros
