// Run against the real Cartographer 2D front end, without a ROS graph.
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

#include "cartographer/mapping/internal/2d/local_trajectory_builder_2d.h"
#include "cartographer/mapping/internal/2d/local_trajectory_builder_options_2d.h"

using namespace cartographer;
using namespace cartographer::mapping;

int main(int argc, char** argv) {
  if (argc != 2) return 2;
  std::ifstream file(argv[1]);
  if (!file) return 2;
  std::ostringstream lua;
  lua << file.rdbuf() << "\nreturn TRAJECTORY_BUILDER_2D";
  auto dict = common::LuaParameterDictionary::NonReferenceCounted(lua.str(), nullptr);
  auto options = CreateLocalTrajectoryBuilderOptions2D(dict.get());
  options.set_use_imu_data(false);
  options.set_use_global_localization(true);
  options.set_global_max_score(.25);
  options.set_log_match_source(false);
  options.mutable_motion_filter_options()->set_max_time_seconds(.01);

  ValueConversionTables tables;
  MapLimits limits(.05, Eigen::Vector2d(6., 6.), CellLimits(240, 240));
  auto grid = std::make_shared<ProbabilityGrid>(limits, &tables);
  sensor::TimedPointCloud good, bad;
  for (int i = 0; i < 180; ++i) {
    const double a = i * 2. * M_PI / 180.;
    const Eigen::Vector3f ray(std::cos(a), std::sin(a), 0);
    const Eigen::Vector3f point = static_cast<float>(3.5 + .4*std::sin(3*a) +
                                                    .25*std::cos(7*a)) * ray;
    good.push_back({point, 0.f});
    bad.push_back({ray, 0.f});
    grid->SetProbability(limits.GetCellIndex(point.head<2>()), .9f);
  }
  for (int x = 0; x < 240; ++x)
    for (int y = 0; y < 240; ++y)
      if (!grid->IsKnown({x,y})) grid->SetProbability({x,y}, .1f);
  const auto original = grid->ToProto().SerializeAsString();
  const auto id = transform::Rigid3d::Identity();
  int tick = 0;
  auto map_from_local = id;
  auto feed = [&](LocalTrajectoryBuilder2D& builder, bool valid) {
    sensor::TimedPointCloudData scan{common::FromUniversal(1000000000LL + 1000000LL * ++tick),
                                    Eigen::Vector3f::Zero(), valid ? good : bad, {}};
    auto result = builder.AddRangeData("scan", map_from_local, scan);
    if (!result) throw std::runtime_error("No tracking output");
    return std::move(result->insertion_result);
  };
  LocalTrajectoryBuilder2D mapping(options, {"scan"});
  if (!feed(mapping,true)) throw std::runtime_error("Grid-free bootstrap failed");
  LocalTrajectoryBuilder2D loc(options, {"scan"});
  loc.SetGlobalMap(grid);
  loc.SetPose(id,id);
  auto reject = [&](bool valid) {
    if (feed(loc,valid)) throw std::runtime_error("Unexpected insertion at tick " +
                                                 std::to_string(tick));
  };
  for (int i = 0; i < 8; ++i) reject(false);
  for (int i = 0; i < 5; ++i) reject(true);
  reject(false);  // interrupt the candidate streak
  for (int i = 0; i < 5; ++i) reject(true);
  auto first = feed(loc,true);
  if (!first) throw std::runtime_error("Failed to bootstrap from grid");
  auto submap = first->insertion_submaps.front();
  if (submap->num_range_data() != 1) throw std::runtime_error("Dirty bootstrap");
  reject(true);
  reject(true);
  for (int i = 0; i < 12; ++i) reject(false);
  if (submap->num_range_data() != 1) throw std::runtime_error("Submap changed");
  bool recovered = false;
  for (int i = 1; i <= 15; ++i) {
    if (feed(loc,true)) {
      if (i < 6) throw std::runtime_error("Premature recovery");
      recovered = true;
      break;
    }
  }
  if (!recovered) throw std::runtime_error("Never recovered");
  tick += 20;
  for (int i = 0; i < 5; ++i) reject(true);
  if (!feed(loc,true)) throw std::runtime_error("Failed after clock gap");
  // Realistic startup mistake: the same good laser scan, but a map seed
  // two metres away, outside the allowed correction window.
  map_from_local = transform::Rigid3d::Translation(Eigen::Vector3d(2., 0., 0.));
  LocalTrajectoryBuilder2D misplaced(options, {"scan"});
  misplaced.SetGlobalMap(grid);
  misplaced.SetPose(id, map_from_local);
  for (int i = 0; i < 10; ++i) {
    if (feed(misplaced, true)) throw std::runtime_error("Bad seed entered submap");
  }
  map_from_local = id;
  options.mutable_motion_filter_options()->set_max_time_seconds(5.);
  LocalTrajectoryBuilder2D stationary(options, {"scan"});
  stationary.SetGlobalMap(grid);
  stationary.SetPose(id, id);
  int writes = 0;
  for (int i = 0; i < 12; ++i) {
    if (feed(stationary, true)) ++writes;
  }
  if (writes != 1) throw std::runtime_error("Stationary motion filter bypassed");
  if (grid->ToProto().SerializeAsString() != original)
    throw std::runtime_error("Reference grid modified");
  std::cout << "PASS: bootstrap, interrupted lock, read-only local frames, loss, "
               "recovery, time gap, bad seed, motion filter and immutable reference grid\n";
}
