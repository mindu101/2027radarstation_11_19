// Standalone PCL registration of a frozen scan against a static PCD map.
// No ROS publishers or changes to the running localization node.
#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/gicp.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <stdexcept>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

Cloud::Ptr load(const char *path, float voxel) {
  Cloud::Ptr cloud(new Cloud), finite(new Cloud);
  if (pcl::io::loadPCDFile(path, *cloud) != 0)
    throw std::runtime_error(std::string("cannot read ") + path);
  for (const auto &p : *cloud)
    if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) finite->push_back(p);
  if (voxel > 0) {
    pcl::VoxelGrid<pcl::PointXYZ> filter;
    filter.setInputCloud(finite);
    filter.setLeafSize(voxel, voxel, voxel);
    Cloud::Ptr result(new Cloud);
    filter.filter(*result);
    finite = result;
  }
  if (finite->size() < 100) throw std::runtime_error("too few points");
  return finite;
}

int main(int argc, char **argv) {
  try {
    if (argc != 12) throw std::runtime_error("usage: gicp_assist map source voxel correspondence evaluate|refine x y z roll pitch yaw");
    const float voxel = std::stof(argv[3]);
    const double distance = std::stod(argv[4]);
    if (!std::isfinite(voxel) || voxel < 0 || !std::isfinite(distance) || distance <= 0)
      throw std::runtime_error("invalid registration parameters");
    const auto map = load(argv[1], voxel), source = load(argv[2], voxel);
    Eigen::Matrix4f pose = Eigen::Matrix4f::Identity();
    constexpr double deg = 3.14159265358979323846 / 180.;
    Eigen::AngleAxisf rx(std::stof(argv[9])*deg, Eigen::Vector3f::UnitX());
    Eigen::AngleAxisf ry(std::stof(argv[10])*deg, Eigen::Vector3f::UnitY());
    Eigen::AngleAxisf rz(std::stof(argv[11])*deg, Eigen::Vector3f::UnitZ());
    pose.block<3,3>(0,0) = (rz*ry*rx).toRotationMatrix();
    pose.block<3,1>(0,3) << std::stof(argv[6]), std::stof(argv[7]), std::stof(argv[8]);
    if (!pose.allFinite()) throw std::runtime_error("invalid pose");
    const std::string mode(argv[5]);
    bool converged = false;
    if (mode == "refine") {
      pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ,pcl::PointXYZ> gicp;
      gicp.setInputTarget(map);
      gicp.setInputSource(source);
      gicp.setMaxCorrespondenceDistance(distance);
      gicp.setMaximumIterations(50);
      Cloud aligned;
      gicp.align(aligned, pose);
      converged = gicp.hasConverged();
      pose = gicp.getFinalTransformation();
    } else if (mode != "evaluate") throw std::runtime_error("invalid mode");
    if (!pose.allFinite()) throw std::runtime_error("non-finite transform");
    Cloud transformed;
    pcl::transformPointCloud(*source, transformed, pose);
    pcl::KdTreeFLANN<pcl::PointXYZ> tree;
    tree.setInputCloud(map);
    double sum = 0., inlier_sum = 0.;
    size_t count = 0, inliers = 0;
    std::vector<int> ids(1);
    std::vector<float> d2(1);
    for (const auto &p : transformed) {
      if (tree.nearestKSearch(p, 1, ids, d2) != 1) continue;
      sum += d2[0]; ++count;
      if (d2[0] <= distance*distance) { inlier_sum += d2[0]; ++inliers; }
    }
    if (!count) throw std::runtime_error("empty score");
    std::cout << std::setprecision(9) << "{\"converged\":" << (converged ? "true" : "false")
              << ",\"fitness\":" << sum/count << ",\"overlap\":" << double(inliers)/count
              << ",\"inlier_rmse\":";
    if (inliers) std::cout << std::sqrt(inlier_sum/inliers); else std::cout << "null";
    std::cout << ",\"source_points\":" << source->size() << ",\"map_points\":" << map->size() << ",\"matrix\":[";
    for (int r=0; r<4; ++r) for (int c=0; c<4; ++c) {
      if (r || c) std::cout << ',';
      std::cout << pose(r,c);
    }
    std::cout << "]}\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
