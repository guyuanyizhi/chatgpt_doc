// Offline single-trajectory diagnostics only. Never edits the pbstream.
#include "audit.hpp"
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
    const int w = im.width(), h = im.height();
    senad::Overlap audit(w, h);
    // Paint individually with the same world axes. Convert target cell
    // centers through each fractional origin before indexing its raster.
    for (auto it = slices.begin(); it != slices.end();) {
      auto current = it++;
      std::map<mapping::SubmapId, io::SubmapSlice> single;
      single.insert(slices.extract(current));
      auto layer = io::PaintSubmapSlices(single, .05);
      slices.insert(single.extract(single.begin()));
      io::Image texture(std::move(layer.surface));
      int dx = std::floor(.5 + layer.origin.x() - result.origin.x());
      int dy = std::floor(.5 + layer.origin.y() - result.origin.y());
      audit.add(-dx, -dy, texture.width() - dx, texture.height() - dy,
                [&](int x, int y) -> int {
                  x += dx;
                  y += dy;
                  if (x < 0 || x >= texture.width() || y < 0 ||
                      y >= texture.height())
                    return 205;
                  return texture.GetPixel(x, y)[0];
                });
    }
    std::ofstream mask(dir / (name + "_conflict.pgm"), std::ios::binary);
    mask.exceptions(std::ios::badbit | std::ios::failbit);
    mask << "P5\n" << w << " " << h << "\n255\n";
    size_t conflict = 0, overlap = 0;
    for (int i = 0; i < w * h; i++) {
      int v = audit.gray(i);
      mask.put(v);
      conflict += v == 0;
      overlap += v != 205;
    }
    mask.close();
    // Group 8-connected pixels. Report world-frame centers and outer bounds.
    std::ofstream regions(dir / (name + "_regions.csv"));
    regions.exceptions(std::ios::badbit | std::ios::failbit);
    regions << "cells,center_x,center_y,min_x,min_y,max_x,max_y\n";
    std::vector<int> queue;
    for (int start = 0; start < w * h; start++) {
      if (audit.gray(start) != 0)
        continue;
      queue.clear();
      queue.push_back(start);
      audit.flags[start] = 0;
      double sx = 0, sy = 0;
      int xmin = w, xmax = 0, ymin = h, ymax = 0;
      for (size_t i = 0; i < queue.size(); ++i) {
        int x = queue[i] % w, y = queue[i] / w;
        sx += x;
        sy += y;
        xmin = std::min(xmin, x);
        xmax = std::max(xmax, x);
        ymin = std::min(ymin, y);
        ymax = std::max(ymax, y);
        for (int j = std::max(0, y - 1); j <= std::min(h - 1, y + 1); j++)
          for (int k = std::max(0, x - 1); k <= std::min(w - 1, x + 1); k++) {
            int id = j * w + k;
            if (audit.gray(id) != 0)
              continue;
            audit.flags[id] = 0;
            queue.push_back(id);
          }
      }
      auto X = [&](double x) { return .05 * (x - result.origin.x()); };
      auto Y = [&](double y) { return .05 * (result.origin.y() - y); };
      regions << std::setprecision(12) << queue.size() << ','
              << X(sx / queue.size() + .5) << ',' << Y(sy / queue.size() + .5)
              << ',' << X(xmin) << ',' << Y(ymax + 1) << ',' << X(xmax + 1)
              << ',' << Y(ymin) << '\n';
    }
    regions.close();
    std::cout << name << " overlap " << overlap << " conflict " << conflict
              << "\n";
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
    yaml << "conflict_image: " << name << "_conflict.pgm\n";
    yaml.close();
  };
  render(global, "global");
  render(local, "local_diagnostic");
}
