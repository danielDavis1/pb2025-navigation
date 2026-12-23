#ifndef HDL_GLOBAL_LOCALIZATION_ENGINE_HPP
#define HDL_GLOBAL_LOCALIZATION_ENGINE_HPP

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <hdl_global_localization/global_localization_results.hpp>

namespace hdl_global_localization {

class GlobalLocalizationEngine {
public:
  GlobalLocalizationEngine() {}
  virtual ~GlobalLocalizationEngine() {}

  virtual void set_global_map(pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud) = 0;
  virtual GlobalLocalizationResults query(pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud, int max_num_candidates) = 0;
  virtual void set_search_window(double x, double y, double r) {
    (void)x;
    (void)y;
    (void)r;
  }

};

}

#endif