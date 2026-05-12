#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include <costmap_2d/cost_values.h>
#include <costmap_2d/obstacle_layer.h>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace sentry_nav {

class BlindZoneObstacleLayer : public costmap_2d::ObstacleLayer {
 public:
  BlindZoneObstacleLayer() : blind_clear_radius_(0.0) {}

  void onInitialize() override {
    costmap_2d::ObstacleLayer::onInitialize();
    ros::NodeHandle nh("~/" + name_);
    nh.param("blind_clear_radius", blind_clear_radius_, 0.0);
    blind_clear_radius_ = std::max(0.0, blind_clear_radius_);
    ROS_INFO("[%s] blind_clear_radius=%.3f m", name_.c_str(), blind_clear_radius_);
  }

 protected:
  struct ClearCell {
    explicit ClearCell(unsigned char* map) : map_(map) {}
    inline void operator()(unsigned int offset) const { map_[offset] = costmap_2d::FREE_SPACE; }
    unsigned char* map_;
  };

  void raytraceFreespace(const costmap_2d::Observation& clearing_observation,
                         double* min_x, double* min_y,
                         double* max_x, double* max_y) override {
    if (blind_clear_radius_ <= 1e-6) {
      costmap_2d::ObstacleLayer::raytraceFreespace(clearing_observation, min_x, min_y, max_x, max_y);
      return;
    }

    const double ox = clearing_observation.origin_.x;
    const double oy = clearing_observation.origin_.y;
    const double raytrace_max = std::max(0.0, clearing_observation.raytrace_range_);
    if (raytrace_max <= blind_clear_radius_) return;

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*clearing_observation.cloud_, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*clearing_observation.cloud_, "y");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
      const double wx = static_cast<double>(*iter_x);
      const double wy = static_cast<double>(*iter_y);
      if (!std::isfinite(wx) || !std::isfinite(wy)) continue;

      const double dx = wx - ox;
      const double dy = wy - oy;
      const double full_dist = std::hypot(dx, dy);
      if (full_dist <= 1e-6) continue;

      const double end_r = std::min(full_dist, raytrace_max);
      if (end_r <= blind_clear_radius_) continue;

      const double ux = dx / full_dist;
      const double uy = dy / full_dist;

      const double start_wx = ox + ux * blind_clear_radius_;
      const double start_wy = oy + uy * blind_clear_radius_;
      const double end_wx = ox + ux * end_r;
      const double end_wy = oy + uy * end_r;

      int ex0 = 0, ey0 = 0, ex1 = 0, ey1 = 0;
      worldToMapEnforceBounds(start_wx, start_wy, ex0, ey0);
      worldToMapEnforceBounds(end_wx, end_wy, ex1, ey1);

      if (ex0 == ex1 && ey0 == ey1) continue;

      const unsigned int x0 = static_cast<unsigned int>(ex0);
      const unsigned int y0 = static_cast<unsigned int>(ey0);
      const unsigned int x1 = static_cast<unsigned int>(ex1);
      const unsigned int y1 = static_cast<unsigned int>(ey1);

      double clip_start_wx = 0.0, clip_start_wy = 0.0;
      double clip_end_wx = 0.0, clip_end_wy = 0.0;
      mapToWorld(x0, y0, clip_start_wx, clip_start_wy);
      mapToWorld(x1, y1, clip_end_wx, clip_end_wy);

      ClearCell marker(costmap_);
      const double seg_len = std::hypot(clip_end_wx - clip_start_wx, clip_end_wy - clip_start_wy);
      if (seg_len <= 1e-6) continue;
      raytraceLine(marker, x0, y0, x1, y1, cellDistance(seg_len));
      updateRaytraceBounds(clip_start_wx, clip_start_wy, clip_end_wx, clip_end_wy, seg_len, min_x, min_y, max_x, max_y);
    }
  }

 private:
  double blind_clear_radius_;
};

}  // namespace sentry_nav

PLUGINLIB_EXPORT_CLASS(sentry_nav::BlindZoneObstacleLayer, costmap_2d::Layer)
