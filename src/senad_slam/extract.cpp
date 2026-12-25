// Offline single-trajectory diagnostics only. Never edits the pbstream.
#include "cartographer/io/proto_stream.h"
#include "cartographer/io/submap_painter.h"
#include "cartographer/sensor/compressed_point_cloud.h"
#include "cartographer/transform/transform.h"
#include <filesystem>
#include <fstream>
#include <iostream>
using namespace cartographer;
namespace fs = std::filesystem;
int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "usage: senad_extract input.pbstream new_directory\n";
    return 2;
  }
  io::ProtoStreamReader reader(argv[1]);
  mapping::proto::SerializationHeader head;
  mapping::proto::SerializedData data;
  if (!reader.ReadProto(&head) || !reader.ReadProto(&data) ||
      !data.has_pose_graph() || data.pose_graph().trajectory_size() != 1)
    return 3;
  auto traj = data.pose_graph().trajectory(0);
  fs::path dir(argv[2]);
  if (!fs::create_directory(dir))
    return 4;
  mapping::ValueConversionTables tables;
  std::map<mapping::SubmapId, io::SubmapSlice> global, local;
  std::ofstream scans(dir / "scans.txt");
  scans.exceptions(std::ios::badbit | std::ios::failbit);
  scans << std::setprecision(12);
  std::ofstream reference(dir / "optimized.txt");
  reference.exceptions(std::ios::badbit | std::ios::failbit);
  reference << std::setprecision(12);
  std::map<int, transform::Rigid3d> nodes;
  for (auto &node : traj.node())
    nodes.emplace(node.node_index(), transform::ToRigid3(node.pose()));
  std::map<int, transform::Rigid3d> poses;
  for (auto &sub : traj.submap())
    poses.emplace(sub.submap_index(), transform::ToRigid3(sub.pose()));
  while (reader.ReadProto(&data)) {
    if (data.has_submap()) {
      auto &sm = data.submap();
      if (!sm.has_submap_2d())
        return 5;
      int i = sm.submap_id().submap_index();
      auto a = transform::ToRigid3(sm.submap_2d().local_pose());
      auto b = poses.at(i);
      io::FillSubmapSlice(a, sm, &local[{0, i}], &tables);
      io::FillSubmapSlice(b, sm, &global[{0, i}], &tables);
      std::cout << "submap " << i << " map_from_local "
                << transform::Project2D(b * a.inverse()) << "\n";
    }
    if (data.has_node()) {
      const auto &n = data.node().node_data();
      auto g = transform::Rigid3d::Rotation(
          transform::ToEigen(n.gravity_alignment()).inverse());
      auto p = transform::Project2D(transform::ToRigid3(n.local_pose()) * g);
      const int id = data.node().node_id().node_index();
      auto opt = transform::Project2D(nodes.at(id) * g);
      reference << opt.translation().x() << " " << opt.translation().y() << " "
                << opt.rotation().angle() << "\n";
      auto cloud =
          sensor::CompressedPointCloud(n.filtered_gravity_aligned_point_cloud())
              .Decompress();
      scans << p.translation().x() << " " << p.translation().y() << " "
            << p.rotation().angle();
      for (auto &v : cloud)
        scans << " " << v.position.x() << " " << v.position.y();
      scans << "\n";
    }
  }
  if (global.empty() || !reader.eof())
    return 6;
  scans.close();
  reference.close();
  auto render = [&](auto &slices, std::string name) {
    auto result = io::PaintSubmapSlices(slices, .05);
    io::Image im(std::move(result.surface));
    std::ofstream pg(dir / (name + ".pgm"), std::ios::binary);
    pg.exceptions(std::ios::badbit | std::ios::failbit);
    pg << "P5\n" << im.width() << " " << im.height() << "\n255\n";
    for (int y = 0; y < im.height(); y++)
      for (int x = 0; x < im.width(); x++)
        pg.put(im.GetPixel(x, y)[0]);
    pg.close();
    std::ofstream yaml(dir / (name + ".yaml"));
    yaml.exceptions(std::ios::badbit | std::ios::failbit);
    yaml << "image: " << name << ".pgm\nresolution: 0.05\norigin: ["
         << -result.origin.x() * .05 << ", "
         << (result.origin.y() - im.height()) * .05
         << ", 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    yaml.close();
  };
  render(global, "global");
  render(local, "local_diagnostic");
}
