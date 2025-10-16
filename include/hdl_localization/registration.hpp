#pragma once

#include <memory>
#include <string>

#include <pcl/registration/registration.h>
#include <pcl/point_types.h>

namespace hdl_localization {

using PointT = pcl::PointXYZI;

struct RegistrationConfig {
  std::string method = "NDT_OMP";
  std::string neighbor_search_method = "DIRECT7";
  double ndt_resolution = 1.0;
  double neighbor_search_radius = 2.0;
};

pcl::Registration<PointT, PointT>::Ptr create_registration(const RegistrationConfig& config);

}  // namespace hdl_localization

