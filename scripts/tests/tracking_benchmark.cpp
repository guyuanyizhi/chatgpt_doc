// Run against the real Cartographer 2D front end, without a ROS graph.
#include <cmath>
#include <ctime>
#include <algorithm>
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
  options.set_use_imu_data(true);
  options.set_use_dynamic_object_removal(true);
  options.set_use_local_match_scoring(true);
  options.set_local_score_threshold(.25);
  options.set_use_global_localization(true);
  options.set_use_long_corridor_handling(true);
  options.set_global_max_score(.25);
  options.set_log_match_source(false);
  options.mutable_motion_filter_options()->set_max_time_seconds(2.);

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
    bad.push_back({(1.55f+.18f*std::sin(5.f*static_cast<float>(a))) * ray, 0.f});
    grid->SetProbability(limits.GetCellIndex(point.head<2>()), .9f);
  }
  for (int x = 0; x < 240; ++x)
    for (int y = 0; y < 240; ++y)
      if (!grid->IsKnown({x,y})) grid->SetProbability({x,y}, .1f);
  const auto id = transform::Rigid3d::Identity();
  for (int mode = 0; mode < 4; ++mode) {
    LocalTrajectoryBuilder2D loc(options, {"scan"});
    loc.SetGlobalMap(grid);
    loc.SetPose(id,id);
    int writes = 0, wrong = 0, recovered = 0;
    int local_frames = 0, private_at_entry = 0, private_at_exit = 0;
    double end_error = 0., largest_step = 0.;
    Eigen::Vector3d last = Eigen::Vector3d::Zero();
    const auto start = std::clock();
    for (int i = 0; i < 240; ++i) {
      const bool changed = mode == 2 && i >= 60 && i < 160;
      const double truth = (mode == 0 || mode == 3) ? 0. : .01*std::min(120,std::max(0,i-40));
      const auto t = common::FromUniversal(1000000000LL+i*500000LL);
      loc.AddImuData({t,{0.,0.,9.81},{0.,0.,0.}});
      loc.AddOdometryData({t,transform::Rigid3d::Translation({1.08*truth,0.,0.})});
      auto cloud = changed ? bad : good;
      if (mode == 3 && i >= 60 && i <= 65) {
        for (int j = 0; j < 30; ++j)
          cloud[j].position *= 0.5f;
      }
      for (auto& hit : cloud) hit.position.x() -= truth;
      auto result = loc.AddRangeData("scan",id,{t,Eigen::Vector3f::Zero(),cloud,{}});
      if (!result) throw std::runtime_error("Missing pose");
#ifndef CARTO_PREVIOUS_FRONTEND
      const auto report = loc.MatchDiagnostics();
      if (mode == 3 && i >= 60 && i <= 65) {
        const auto expected = i < 62 ? "\"filtered\":30}" : "\"filtered\":0}";
        if (report.find(expected) == std::string::npos ||
            result->range_data_in_local.returns.size() != 180)
          throw std::runtime_error("Transient filtering or obstacle publication failed");
      }
      if (mode == 2 && i == 60 && report.find("\"filtered\":0}") == std::string::npos)
        throw std::runtime_error("Mass filtering fallback failed");
      if ((mode == 2 && (i == 89 || i == 159) &&
           report.find("CHANGE_SUSPECTED") == std::string::npos) ||
          (i == 219 && report.find("CONSISTENT") == std::string::npos) ||
          (mode != 2 && report.find("CHANGE_SUSPECTED") != std::string::npos))
        throw std::runtime_error("Incorrect environment evidence");
      if (i == 59) private_at_entry = loc.LocalUpdates();
      if (i == 159) private_at_exit = loc.LocalUpdates();
      if (changed && std::string(loc.TrackingState()) == "LOCAL_TRACKING")
        ++local_frames;
#endif
      if (result->insertion_result) {
        ++writes;
        if (changed) ++wrong;
        if (i >= 160) ++recovered;
      }
      const auto xy = result->local_pose.translation();
      if (!xy.allFinite()) throw std::runtime_error("Non-finite pose");
      if (i==159) end_error=(xy-Eigen::Vector3d(truth,0.,0.)).norm();
      largest_step=std::max(largest_step,(xy-last).norm());
      last=xy;
    }
    const double ms=1000.*(std::clock()-start)/CLOCKS_PER_SEC;
#ifndef CARTO_PREVIOUS_FRONTEND
    std::cout << "pgm_searches=" << loc.GlobalSearches()
              << " local_frames=" << local_frames
              << " private_updates=" << private_at_exit-private_at_entry << " ";
    if (wrong != 0 || recovered == 0 || largest_step > .035 ||
        (mode == 2 && (local_frames < 60 || private_at_exit <= private_at_entry ||
                       end_error > .04)))
      throw std::runtime_error("Tracking or isolation regression");
#endif
    std::cout << "mode=" << mode << " cpu_ms=" << ms << " error_m=" << end_error
              << " max_step_m=" << largest_step << " writes=" << writes
              << " changed_writes=" << wrong << " later_writes=" << recovered << std::endl;
  }
}
