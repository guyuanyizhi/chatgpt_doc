// Run against the real Cartographer 2D front end, without a ROS graph.
#include "cartographer/mapping/internal/2d/relocation_field.h"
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
  options.set_use_long_corridor_handling(true);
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
  using namespace localization_checks;
  // Thin wall between a laser and a distant return. Offset ray is clear.
  ProbabilityGrid wall(limits,&tables);
  for (int y=0; y<240; ++y) wall.SetProbability({y,115},.9f);
  if (!Blocked(wall, {-5.,0.}, {5.,0.}) || !Blocked(wall, {5.,2.}, {-5.,-1.}) ||
      Blocked(wall,{.6,0.},{5.,0.}))
    throw std::runtime_error("Thin wall traversal failed");

  // Ten percent cross a wall. A compact map obstacle alone must not
  // trigger the stronger continuous-wall veto.
  ProbabilityGrid cargo(limits, &tables);
  for (int x = 115; x <= 124; ++x) cargo.SetProbability({x,115}, .9f);
  sensor::PointCloud sparse, surface;
  for (int i = 0; i < 100; ++i) {
    const float y = (i % 10 - 4.5f) * .08f;
    sparse.push_back({Eigen::Vector3f(i < 10 ? 2.f : -2.f, y, 0.f)});
    surface.push_back({Eigen::Vector3f(.225f, y, 0.f)});
  }
  const auto zero = transform::Rigid2d::Identity();
  const Eigen::Vector2d origin(-1., 0.);
  if (!ClearRays(cargo, zero, sparse, origin) ||
      !ClearRays(wall, zero, surface, origin))
    throw std::runtime_error("Cargo or surface incorrectly vetoed");
  if (ClearRays(wall, zero, sparse, origin))
    throw std::runtime_error("Sparse wall penetration accepted");

  // Non-square odd sizes, diagonal EDT, known free space and unknown cells.
  auto tiny = std::make_shared<ProbabilityGrid>(
      MapLimits(.05, Eigen::Vector2d(2., 3.), CellLimits(11, 17)), &tables);
  tiny->SetProbability({4, 10}, .9f);
  tiny->SetProbability({5, 11}, .1f);
  tiny->SetProbability({9, 10}, .1f);
  const auto field = RelocationField::ForGrid(tiny);
  const double diagonal = .1 + .8 * std::exp(-.05 * .05 / (.065 * .065));
  if (!field || field != RelocationField::ForGrid(tiny) ||
      std::abs(field->fine().GetProbability({5, 11}) - diagonal) > .001 ||
      field->fine().IsKnown({4, 11}) ||
      field->fine().GetProbability({9, 10}) > .101 ||
      tiny->GetProbability({5, 11}) > .101)
    throw std::runtime_error("Invalid field distance, cache or unknown mask");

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
  // Soft relocation must correct an inaccurate click, including when the
  // subsampled coarse score is low. Use the actual map-frame output.
  auto check_seeds = [&](const std::vector<double>& noise_levels,
                         const std::vector<double>& offsets,
                         const std::vector<double>& angles, bool off_grid) {
    for (double noise : noise_levels) {
      auto seen = good;
      for (size_t j = 0; j < seen.size(); ++j) {
        seen[j].position.x() += noise * std::sin(42. * j);
        seen[j].position.y() += noise * std::cos(35. * j);
      }
      for (double dx : offsets) {
        for (double yaw : angles) {
          map_from_local = transform::Embed3D(transform::Rigid2d({dx, off_grid ? .025 : 0.}, yaw));
          LocalTrajectoryBuilder2D soft(options, {"scan"});
          soft.SetGlobalMap(grid);
          soft.SetPose(id, map_from_local);
          auto previous = transform::Project2D(map_from_local);
          for (int i = 0; i < 16; ++i) {
            sensor::TimedPointCloudData scan{
                common::FromUniversal(1000000000LL + 1000000LL * ++tick),
                Eigen::Vector3f::Zero(), seen, {}};
            auto r = soft.AddRangeData("scan", map_from_local, scan);
            if (!r || (i < 5 && r->insertion_result))
              throw std::runtime_error("Invalid soft relocation bootstrap");
            const auto pose = transform::Project2D(map_from_local * r->local_pose);
            if (i == 0 && ((pose.translation() - previous.translation()).norm() > .001 ||
                           std::abs(pose.rotation().angle() - yaw) > .001))
              throw std::runtime_error("First soft pose must use click before lock");
            const auto step = previous.inverse() * pose;
            if (step.translation().norm() > .07 ||
                std::abs(step.rotation().angle()) > (off_grid ? .105 : .04) ||
                (r->insertion_result && pose.translation().norm() > .03))
              throw std::runtime_error("Abrupt or prematurely inserted alignment");
            previous = pose;
            if (off_grid && i == 0 && noise == 0. &&
                soft.MatchDiagnostics().find("\"field_seed\":true") == std::string::npos)
              throw std::runtime_error("Field seed missing");
            if (!off_grid && noise == 0. && dx == .1 && yaw == 0. &&
                i == 9 && std::string(soft.TrackingState()) != "TRACKING")
              throw std::runtime_error("Small correction took over 0.9 seconds");
            if (i != 15) continue;
            if (pose.translation().norm() > .03 ||
                std::abs(pose.rotation().angle()) > .02 ||
                std::string(soft.TrackingState()) != "TRACKING")
              throw std::runtime_error("Soft relocation failed to correct seed");
          }
        }
      }
    }
  };
  check_seeds({0., .02, .04}, {.1, .2, .3}, {0., .1}, false);
  check_seeds({0., .025, .04, .05}, {.125, .225, .305},
              {.015, .105, .285, .48}, true);
  map_from_local = id;
  // Two equally good headings inside the manual search window. Repeated
  // stationary scans must not promote either heading to a verified fix.
  {
    auto repeated = std::make_shared<ProbabilityGrid>(limits, &tables);
    sensor::TimedPointCloud symmetric;
    for (int i = 0; i < 180; ++i) {
      const double a = i * M_PI / 90.;
      const float r = 3.5 + .35 * std::sin(15 * a);
      const Eigen::Vector3f point(r * std::cos(a), r * std::sin(a), 0.);
      symmetric.push_back({point, 0.f});
      const auto cell = limits.GetCellIndex(point.head<2>());
      if (!repeated->IsKnown(cell)) repeated->SetProbability(cell, .9f);
    }
    for (int x = 0; x < 240; ++x)
      for (int y = 0; y < 240; ++y)
        if (!repeated->IsKnown({x,y})) repeated->SetProbability({x,y}, .1f);
    LocalTrajectoryBuilder2D twin(options, {"scan"});
    twin.SetGlobalMap(repeated);
    twin.SetPose(id, id);
    for (int i = 0; i < 12; ++i) {
      sensor::TimedPointCloudData scan{
          common::FromUniversal(1000000000LL + 1000000LL * ++tick),
          Eigen::Vector3f::Zero(), symmetric, {}};
      auto result = twin.AddRangeData("scan", id, scan);
      if (!result || result->insertion_result)
        throw std::runtime_error("Stationary rival accepted");
    }
    if (twin.MatchDiagnostics().find("\"relocation_conflict\":true") ==
        std::string::npos)
      throw std::runtime_error("Missed rival " + twin.MatchDiagnostics());
  }
  LocalTrajectoryBuilder2D hard(options, {"scan"});
  hard.EnableLocalOnly();
  hard.SetPose(id, id);
  for (int i = 0; i < 40; ++i) {
    if (i == 20) tick += 15;  // surviving a scan gap must not re-enable matching
    if (feed(hard, true)) throw std::runtime_error("Hard trajectory wrote a graph node");
  }
  if (hard.MatchDiagnostics().find("\"global_score\":-1") == std::string::npos ||
      hard.MatchDiagnostics().find("DISABLED") == std::string::npos)
    throw std::runtime_error("Hard mode reported global evidence");
  if (hard.GlobalSearches() || hard.LocalUpdates() < 2 ||
      std::string(hard.TrackingState()) != "HARD_LOCAL")
    throw std::runtime_error("Hard trajectory failed to remain local");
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
  MapLimits twin_limits(.05, Eigen::Vector2d(16.,6.), CellLimits(240,440));
  // Adjacent aisles can have identical geometry at a different heading.
  for (int turn : {0, 1, -1, 2}) {
    auto twin = std::make_shared<ProbabilityGrid>(twin_limits, &tables);
    const Eigen::Rotation2Df rot(turn * M_PI / 2.);
    for (const auto& hit : good) {
      const Eigen::Vector2f xy = hit.position.head<2>();
      twin->SetProbability(twin_limits.GetCellIndex(xy), .9f);
      twin->SetProbability(twin_limits.GetCellIndex(
          rot * xy + Eigen::Vector2f(10.f, 0.f)), .9f);
    }
    for (int x = 0; x < 240; ++x)
      for (int y = 0; y < 440; ++y)
        if (!twin->IsKnown({x,y})) twin->SetProbability({x,y}, .1f);
    LocalTrajectoryBuilder2D repeated(options, {"scan"});
    repeated.SetGlobalMap(twin);
    repeated.SetPose(id, id);
    for (int i = 0; i < 30; ++i)
      if (feed(repeated, true))
        throw std::runtime_error("Ambiguous copy accepted at turn " +
                                 std::to_string(turn));
    if (std::string(repeated.TrackingState()) != "AMBIGUOUS")
      throw std::runtime_error("Missing ambiguity warning");
  }

  // Two straight parallel walls. Estimate the actual weak eigenvector with
  // Ceres rather than providing the direction to the projection test.
  ProbabilityGrid corridor(limits, &tables);
  for (int x = 0; x < 240; ++x)
    for (int y = 0; y < 240; ++y)
      corridor.SetProbability({x,y}, (x == 90 || x == 149) ? .9f : .1f);
  sensor::PointCloud walls;
  for (int i = -80; i <= 80; ++i)
    for (float y : {-1.475f,1.475f})
      walls.push_back({Eigen::Vector3f(.05f*i,y+.02f,0.f)});
  scan_matching::CeresScanMatcher2D matcher(options.ceres_scan_matcher_options());
  scan_matching::CeresScanMatcher2D::DegeneracyInfo info;
  ceres::Solver::Summary summary;
  auto estimate = transform::Rigid2d::Identity();
  matcher.Match(Eigen::Vector2d::Zero(), transform::Rigid2d::Identity(),
                walls, corridor, &estimate, &summary, &info);
  if (!summary.IsSolutionUsable() || !info.valid ||
      info.translation_condition <= 1000. ||
      std::abs(info.degenerate_direction.x()) < .99)
    throw std::runtime_error("Parallel walls: weak direction not detected");
  PoseExtrapolator wheel(common::FromSeconds(.001),10.);
  auto t=common::FromUniversal(1000000000LL);
  wheel.AddPose(t,id);
  wheel.AddOdometryData({t,id});
  wheel.AddOdometryData({t+common::FromSeconds(.1),
      transform::Rigid3d::Translation({.1,0.,0.})});
  const auto now=t+common::FromSeconds(.2);
  if (!wheel.HasFreshOdometry(now) || wheel.HasFreshOdometry(t+common::FromSeconds(.6)))
    throw std::runtime_error("Wheel freshness failed");
  const auto predicted=transform::Project2D(wheel.ExtrapolatePose(now));
  const auto corrected=ConstrainWeakAxis(predicted,
      transform::Rigid2d({.5,.04},.03),info.degenerate_direction);
  if ((corrected.translation()-Eigen::Vector2d(.2,.04)).norm()>1e-6 ||
      std::abs(corrected.rotation().angle()-.03)>1e-6)
    throw std::runtime_error("Directional wheel constraint failed");
  const auto late = t + common::FromSeconds(.6);
  if (wheel.ExtrapolatePose(late).translation().norm() > 1e-6)
    throw std::runtime_error("Stale wheel velocity still drives prediction");
  PoseExtrapolator faults(common::FromSeconds(.001), 10.);
  faults.AddPose(t, id);
  faults.AddOdometryData({t, id});
  faults.AddOdometryData({t, transform::Rigid3d::Translation({100.,0.,0.})});
  faults.AddOdometryData({now, transform::Rigid3d::Translation({20.,0.,0.})});
  if (faults.HasFreshOdometry(now) || faults.ExtrapolatePose(now).translation().norm() > 1e-6)
    throw std::runtime_error("Encoder discontinuity accepted");
  faults.AddOdometryData({t+common::FromSeconds(.3), id});
  faults.AddOdometryData({t+common::FromSeconds(.4), id});
  if (!faults.HasFreshOdometry(t+common::FromSeconds(.4)))
    throw std::runtime_error("Wheel failed to recover");
  PoseExtrapolator slip(common::FromSeconds(.001), 10.);
  slip.AddPose(t, id);
  slip.AddOdometryData({t, id});
  for (int i = 1; i <= 8; ++i) {
    const auto ts = t + common::FromSeconds(.1 * i);
    slip.AddOdometryData({ts, transform::Rigid3d::Translation(
        {.1 * std::min(i, 3), 0., 0.})});
    slip.CheckWheelAgreement(ts, Eigen::Vector3d::Zero());
    if (slip.HasFreshOdometry(ts) != (i < 3 || i == 8))
      throw std::runtime_error("Wheel disagreement hysteresis failed");
    slip.AddPose(ts, id);
  }
  PoseExtrapolator gyro(common::FromSeconds(.001), 10.);
  gyro.AddPose(t, id);
  gyro.AddImuData({t, {0.,0.,9.81}, {0.,0.,1.}});
  gyro.AddImuData({t, {0.,0.,9.81}, {0.,0.,4.}});
  gyro.AddImuData({now, {0.,0.,9.81}, {0.,0.,NAN}});
  gyro.AddImuData({t+common::FromSeconds(.3), {0.,0.,0.}, {0.,0.,5.}});
  const double yaw = transform::Project2D(gyro.ExtrapolatePose(late)).rotation().angle();
  if (!std::isfinite(yaw) || std::abs(yaw - .25) > 1e-6)
    throw std::runtime_error("Stale or invalid gyro affected prediction");
  std::cout << "PASS: 5 cm wall, repeated geometry, wheel freshness and weak axis\n";
  if (grid->ToProto().SerializeAsString() != original)
    throw std::runtime_error("Reference grid modified");
  std::cout << "PASS: bootstrap, interrupted lock, read-only local frames, loss, "
               "recovery, time gap, bad seed, motion filter and immutable reference grid\n";
}
