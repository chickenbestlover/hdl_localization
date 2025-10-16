#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <boost/filesystem.hpp>

#include <Eigen/Geometry>

#include <ros/time.h>

#include <pcl/io/pcd_io.h>
#include <pcl/filters/voxel_grid.h>

#include <hdl_localization/pose_estimator.hpp>
#include <hdl_localization/registration.hpp>

namespace fs = boost::filesystem;

namespace {

struct ProgramOptions {
  std::string map_path;
  std::string scan_directory;
  std::string trajectory_path = "trajectory.csv";

  double init_x = 0.0;
  double init_y = 0.0;
  double init_z = 0.0;
  double init_qw = 1.0;
  double init_qx = 0.0;
  double init_qy = 0.0;
  double init_qz = 0.0;
  bool pose_specified = false;

  double map_downsample_resolution = 0.0;
  double scan_downsample_resolution = 0.0;
  double scan_period = 0.1;
  double start_time = 0.0;
  double cool_time = 0.5;

  hdl_localization::RegistrationConfig registration_config;
};

void print_usage(const char* argv0) {
  std::cout << "Usage: " << argv0 << " --map MAP_PCD --scans SCAN_DIR --init-x X --init-y Y --init-z Z "
            << "--init-qw QW --init-qx QX --init-qy QY --init-qz QZ [options]\n";
  std::cout << "Options:\n"
            << "  --trajectory PATH             Output CSV path (default: trajectory.csv)\n"
            << "  --scan-period SECONDS         Time delta between consecutive scans (default: 0.1)\n"
            << "  --start-time SECONDS          Initial timestamp offset (default: 0.0)\n"
            << "  --cool-time SECONDS           Pose estimator cool time (default: 0.5)\n"
            << "  --map-downsample RESOLUTION   Voxel size for the global map (disabled if <= 0)\n"
            << "  --scan-downsample RESOLUTION  Voxel size for scans (disabled if <= 0)\n"
            << "  --reg-method NAME             Registration method (NDT_OMP, NDT_CUDA_*)\n"
            << "  --ndt-resolution SIZE         NDT grid resolution (default: 1.0)\n"
            << "  --ndt-neighbor METHOD         Neighbor search method (DIRECT1, DIRECT7, KDTREE, DIRECT_RADIUS)\n"
            << "  --ndt-neighbor-radius RADIUS  Radius used with DIRECT_RADIUS (default: 2.0)\n";
}

std::string require_value(const char* flag, int argc, char** argv, int& index) {
  if(index + 1 >= argc) {
    throw std::runtime_error(std::string("missing value for ") + flag);
  }
  return argv[++index];
}

double parse_double(const std::string& value, const char* flag) {
  try {
    return std::stod(value);
  } catch (const std::exception&) {
    throw std::runtime_error(std::string("invalid floating point value for ") + flag + ": " + value);
  }
}

ProgramOptions parse_arguments(int argc, char** argv) {
  ProgramOptions options;

  for(int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if(arg == "--map") {
      options.map_path = require_value("--map", argc, argv, i);
    } else if(arg == "--scans") {
      options.scan_directory = require_value("--scans", argc, argv, i);
    } else if(arg == "--trajectory") {
      options.trajectory_path = require_value("--trajectory", argc, argv, i);
    } else if(arg == "--init-x") {
      options.init_x = parse_double(require_value("--init-x", argc, argv, i), "--init-x");
      options.pose_specified = true;
    } else if(arg == "--init-y") {
      options.init_y = parse_double(require_value("--init-y", argc, argv, i), "--init-y");
      options.pose_specified = true;
    } else if(arg == "--init-z") {
      options.init_z = parse_double(require_value("--init-z", argc, argv, i), "--init-z");
      options.pose_specified = true;
    } else if(arg == "--init-qw") {
      options.init_qw = parse_double(require_value("--init-qw", argc, argv, i), "--init-qw");
      options.pose_specified = true;
    } else if(arg == "--init-qx") {
      options.init_qx = parse_double(require_value("--init-qx", argc, argv, i), "--init-qx");
      options.pose_specified = true;
    } else if(arg == "--init-qy") {
      options.init_qy = parse_double(require_value("--init-qy", argc, argv, i), "--init-qy");
      options.pose_specified = true;
    } else if(arg == "--init-qz") {
      options.init_qz = parse_double(require_value("--init-qz", argc, argv, i), "--init-qz");
      options.pose_specified = true;
    } else if(arg == "--scan-period") {
      options.scan_period = parse_double(require_value("--scan-period", argc, argv, i), "--scan-period");
    } else if(arg == "--start-time") {
      options.start_time = parse_double(require_value("--start-time", argc, argv, i), "--start-time");
    } else if(arg == "--cool-time") {
      options.cool_time = parse_double(require_value("--cool-time", argc, argv, i), "--cool-time");
    } else if(arg == "--map-downsample") {
      options.map_downsample_resolution = parse_double(require_value("--map-downsample", argc, argv, i), "--map-downsample");
    } else if(arg == "--scan-downsample") {
      options.scan_downsample_resolution = parse_double(require_value("--scan-downsample", argc, argv, i), "--scan-downsample");
    } else if(arg == "--reg-method") {
      options.registration_config.method = require_value("--reg-method", argc, argv, i);
    } else if(arg == "--ndt-resolution") {
      options.registration_config.ndt_resolution = parse_double(require_value("--ndt-resolution", argc, argv, i), "--ndt-resolution");
    } else if(arg == "--ndt-neighbor") {
      options.registration_config.neighbor_search_method = require_value("--ndt-neighbor", argc, argv, i);
    } else if(arg == "--ndt-neighbor-radius") {
      options.registration_config.neighbor_search_radius = parse_double(require_value("--ndt-neighbor-radius", argc, argv, i), "--ndt-neighbor-radius");
    } else if(arg == "--help" || arg == "-h") {
      print_usage(argv[0]);
      std::exit(0);
    } else {
      throw std::runtime_error("unknown option: " + arg);
    }
  }

  if(options.map_path.empty() || options.scan_directory.empty()) {
    throw std::runtime_error("--map and --scans are required");
  }

  if(!options.pose_specified) {
    throw std::runtime_error("initial pose must be specified using --init-* flags");
  }

  if(options.scan_period <= 0.0) {
    throw std::runtime_error("--scan-period must be positive");
  }

  if(options.registration_config.method.empty()) {
    options.registration_config.method = "NDT_OMP";
  }

  return options;
}

template <typename PointT>
typename pcl::PointCloud<PointT>::Ptr maybe_downsample(const typename pcl::PointCloud<PointT>::Ptr& cloud, double resolution) {
  if(resolution <= 0.0) {
    return cloud;
  }

  typename pcl::PointCloud<PointT>::Ptr filtered(new pcl::PointCloud<PointT>());
  pcl::VoxelGrid<PointT> voxel;
  voxel.setLeafSize(resolution, resolution, resolution);
  voxel.setInputCloud(cloud);
  voxel.filter(*filtered);
  return filtered;
}

std::vector<fs::path> enumerate_scans(const std::string& directory) {
  if(!fs::exists(directory)) {
    throw std::runtime_error("scan directory does not exist: " + directory);
  }
  if(!fs::is_directory(directory)) {
    throw std::runtime_error("scan path is not a directory: " + directory);
  }

  std::vector<fs::path> files;
  for(fs::directory_iterator it(directory); it != fs::directory_iterator(); ++it) {
    if(fs::is_regular_file(*it) && it->path().extension() == ".pcd") {
      files.push_back(it->path());
    }
  }

  std::sort(files.begin(), files.end());
  if(files.empty()) {
    throw std::runtime_error("no .pcd files found in scan directory: " + directory);
  }

  return files;
}

}  // namespace

int main(int argc, char** argv) {
  ros::Time::init();

  ProgramOptions options;
  try {
    options = parse_arguments(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << "\n\n";
    print_usage(argv[0]);
    return 1;
  }

  using PointT = hdl_localization::PointT;

  pcl::PointCloud<PointT>::Ptr global_map(new pcl::PointCloud<PointT>());
  if(pcl::io::loadPCDFile(options.map_path, *global_map) != 0) {
    std::cerr << "Failed to load map: " << options.map_path << std::endl;
    return 1;
  }

  global_map = maybe_downsample<PointT>(global_map, options.map_downsample_resolution);

  pcl::Registration<PointT, PointT>::Ptr registration;
  try {
    registration = hdl_localization::create_registration(options.registration_config);
  } catch (const std::exception& e) {
    std::cerr << "Failed to create registration: " << e.what() << std::endl;
    return 1;
  }

  registration->setInputTarget(global_map);

  Eigen::Quaternionf init_quat(options.init_qw, options.init_qx, options.init_qy, options.init_qz);
  if(init_quat.norm() == 0.0f) {
    std::cerr << "Initial orientation quaternion has zero length" << std::endl;
    return 1;
  }
  init_quat.normalize();

  Eigen::Vector3f init_pos(options.init_x, options.init_y, options.init_z);

  hdl_localization::PoseEstimator pose_estimator(registration, init_pos, init_quat, options.cool_time);

  std::vector<fs::path> scan_files;
  try {
    scan_files = enumerate_scans(options.scan_directory);
  } catch (const std::exception& e) {
    std::cerr << "Failed to enumerate scans: " << e.what() << std::endl;
    return 1;
  }

  std::ofstream trajectory(options.trajectory_path);
  if(!trajectory.is_open()) {
    std::cerr << "Failed to open trajectory output: " << options.trajectory_path << std::endl;
    return 1;
  }

  trajectory << std::fixed << std::setprecision(9);
  trajectory << "timestamp,x,y,z,qw,qx,qy,qz" << std::endl;

  const double period = options.scan_period;

  for(std::size_t index = 0; index < scan_files.size(); ++index) {
    const auto& scan_path = scan_files[index];

    pcl::PointCloud<PointT>::Ptr scan(new pcl::PointCloud<PointT>());
    if(pcl::io::loadPCDFile(scan_path.string(), *scan) != 0) {
      std::cerr << "Failed to load scan: " << scan_path << std::endl;
      continue;
    }

    scan = maybe_downsample<PointT>(scan, options.scan_downsample_resolution);

    ros::Time stamp(options.start_time + static_cast<double>(index) * period);

    auto aligned = pose_estimator.correct(stamp, scan);
    (void)aligned;

    const Eigen::Matrix4f pose = pose_estimator.matrix();
    Eigen::Quaternionf quat(pose.block<3, 3>(0, 0));
    quat.normalize();
    const Eigen::Vector3f trans = pose.block<3, 1>(0, 3);

    trajectory << stamp.toSec() << ','
               << trans.x() << ',' << trans.y() << ',' << trans.z() << ','
               << quat.w() << ',' << quat.x() << ',' << quat.y() << ',' << quat.z() << std::endl;

    std::cout << "Processed " << scan_path.filename().string() << " -> t = "
              << stamp.toSec() << std::endl;
  }

  std::cout << "Trajectory saved to " << options.trajectory_path << std::endl;
  return 0;
}

