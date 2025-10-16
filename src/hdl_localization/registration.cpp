#include <hdl_localization/registration.hpp>

#include <stdexcept>

#include <boost/make_shared.hpp>

#include <pclomp/ndt_omp.h>
#include <fast_gicp/ndt/ndt_cuda.hpp>

namespace hdl_localization {

pcl::Registration<PointT, PointT>::Ptr create_registration(const RegistrationConfig& config) {
  if(config.method == "NDT_OMP") {
    auto ndt = boost::make_shared<pclomp::NormalDistributionsTransform<PointT, PointT>>();
    ndt->setTransformationEpsilon(0.01);
    ndt->setResolution(config.ndt_resolution);

    if(config.neighbor_search_method == "DIRECT1") {
      ndt->setNeighborhoodSearchMethod(pclomp::DIRECT1);
    } else if(config.neighbor_search_method == "DIRECT7") {
      ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    } else if(config.neighbor_search_method == "KDTREE") {
      ndt->setNeighborhoodSearchMethod(pclomp::KDTREE);
    } else {
      throw std::invalid_argument("unsupported ndt omp neighbor search method: " + config.neighbor_search_method);
    }

    return ndt;
  }

  if(config.method.find("NDT_CUDA") != std::string::npos) {
    auto ndt = boost::make_shared<fast_gicp::NDTCuda<PointT, PointT>>();
    ndt->setResolution(config.ndt_resolution);

    if(config.method.find("D2D") != std::string::npos) {
      ndt->setDistanceMode(fast_gicp::NDTDistanceMode::D2D);
    } else if(config.method.find("P2D") != std::string::npos) {
      ndt->setDistanceMode(fast_gicp::NDTDistanceMode::P2D);
    }

    if(config.neighbor_search_method == "DIRECT1") {
      ndt->setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT1);
    } else if(config.neighbor_search_method == "DIRECT7") {
      ndt->setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT7);
    } else if(config.neighbor_search_method == "DIRECT_RADIUS") {
      ndt->setNeighborSearchMethod(fast_gicp::NeighborSearchMethod::DIRECT_RADIUS, config.neighbor_search_radius);
    } else {
      throw std::invalid_argument("unsupported ndt cuda neighbor search method: " + config.neighbor_search_method);
    }

    return ndt;
  }

  throw std::invalid_argument("unsupported registration method: " + config.method);
}

}  // namespace hdl_localization

