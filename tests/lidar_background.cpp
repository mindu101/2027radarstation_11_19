// EGA 离线基准。输入为小端 uint32 点数 + 连续 XYZ float32，逐帧读取。
#include "../src/lidar/foreground_Kdtree/src/background_index.hpp"
#include <algorithm>
#include <chrono>
#include <et3_radar/voxel.hpp>
#include <iostream>
#include <stdexcept>

using et3::Cloud;

static void checkVoxels() {
  Cloud::Ptr points(new Cloud);
  for (float x : {-0.01f, 0.01f, 0.02f})
    points->push_back(pcl::PointXYZ(x, 0, 0));
  for (int wide = 0; wide <= 1; ++wide) {
    if (wide)
      points->push_back(pcl::PointXYZ(100, 100, 100));
    const auto result = et3::downsamplePointCloud(points, 0.03);
    if (result->size() != 2u + wide || std::abs((*result)[0].x + .01f) > 1e-6 ||
        std::abs((*result)[1].x - .015f) > 1e-6)
      throw std::runtime_error("voxel centroid or negative bin mismatch");
  }
}

static bool readFrame(Cloud &frame) {
  std::uint32_t n;
  if (!std::cin.read(reinterpret_cast<char *>(&n), sizeof(n))) {
    if (std::cin.eof() && !std::cin.gcount())
      return false;
    throw std::runtime_error("truncated frame count");
  }
  if (n > 10000000)
    throw std::runtime_error("invalid frame count");
  std::vector<float> xyz(3 * n);
  if (!std::cin.read(reinterpret_cast<char *>(xyz.data()),
                     xyz.size() * sizeof(float)))
    throw std::runtime_error("truncated XYZ data");
  frame.resize(n);
  for (std::size_t i = 0; i < n; ++i)
    frame[i] = pcl::PointXYZ(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
  return true;
}

int main() {
  checkVoxels();
  Cloud::Ptr raw(new Cloud);
  Cloud frame;
  for (int i = 0; i < 20; ++i) {
    if (!readFrame(frame))
      throw std::runtime_error("need 20 background frames");
    *raw += frame;
  }
  if (raw->empty())
    throw std::runtime_error("empty background");
  const auto background = et3::downsamplePointCloud(raw, .03);
  pcl::KdTreeFLANN<pcl::PointXYZ> tree;
  tree.setInputCloud(background);
  et3::BackgroundIndex cached;
  cached.reset(background, .18);
  std::cout << "Background: " << raw->size() << " -> " << background->size()
            << '\n';

  std::vector<int> index(1);
  std::vector<float> distance(1);
  std::vector<double> times[2];
  std::size_t total = 0, kept = 0;
  while (readFrame(frame)) {
    std::vector<unsigned char> mask[2];
    const int first = times[0].size() % 2;
    for (int pass : {first, 1 - first}) {
      mask[pass].resize(frame.size());
      const auto start = std::chrono::steady_clock::now();
      for (std::size_t i = 0; i < frame.size(); ++i) {
        const auto &p = frame[i];
        mask[pass][i] = pass ? cached.contains(p, index, distance)
                             : tree.nearestKSearch(p, 1, index, distance) > 0 &&
                                   distance[0] <= .18 * .18;
      }
      const auto elapsed = std::chrono::steady_clock::now() - start;
      times[pass].push_back(
          std::chrono::duration<double, std::milli>(elapsed).count());
    }
    if (mask[0] != mask[1])
      throw std::runtime_error("cached and exact foreground masks differ");
    total += frame.size();
    kept += std::count(mask[0].begin(), mask[0].end(), 0);
  }
  if (!total)
    throw std::runtime_error("no query points");
  std::cout << "PASS: " << times[0].size() << " frames, " << total
            << " matching labels, " << kept << " foreground points\n";
  for (int i : {0, 1}) {
    auto &ms = times[i];
    std::sort(ms.begin(), ms.end());
    std::cout << (i ? "Cached" : "KD-tree") << " p50=" << ms[ms.size() / 2]
              << " ms p95=" << ms[ms.size() * 95 / 100] << " ms\n";
  }
}
