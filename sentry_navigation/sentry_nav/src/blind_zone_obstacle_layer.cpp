#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <costmap_2d/cost_values.h>
#include <costmap_2d/obstacle_layer.h>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>

namespace sentry_nav {

class BlindZoneObstacleLayer : public costmap_2d::ObstacleLayer {
 public:
  BlindZoneObstacleLayer()
      : lidar_hold_ring_min_(1.45),
        lidar_hold_ring_max_(1.55),
        ring_camera_clear_timeout_sec_(0.5),
        ring_camera_clear_fov_deg_(80.0),
        ring_camera_yaw_offset_deg_(0.0),
        last_robot_x_(0.0),
        last_robot_y_(0.0),
        last_robot_yaw_(0.0),
        has_robot_pose_(false) {}

  void onInitialize() override {
    costmap_2d::ObstacleLayer::onInitialize();
    ros::NodeHandle nh("~/" + name_);

    nh.param("lidar_hold_ring_min", lidar_hold_ring_min_, -1.0);
    nh.param("lidar_hold_ring_max", lidar_hold_ring_max_, -1.0);
    // 兼容旧命名：old lidar_small -> ring_min, old lidar_blind_clear_radius -> ring_max
    if (lidar_hold_ring_min_ < 0.0) nh.param("lidar_small", lidar_hold_ring_min_, 1.45);
    if (lidar_hold_ring_max_ < 0.0) nh.param("lidar_blind_clear_radius", lidar_hold_ring_max_, 1.55);

    nh.param("ring_camera_clear_timeout_sec", ring_camera_clear_timeout_sec_, -1.0);
    if (ring_camera_clear_timeout_sec_ < 0.0) {
      nh.param("middle_camera_clear_timeout_sec", ring_camera_clear_timeout_sec_, 0.5);
    }
    nh.param("ring_camera_clear_fov_deg", ring_camera_clear_fov_deg_, -1.0);
    if (ring_camera_clear_fov_deg_ < 0.0) {
      nh.param("middle_camera_clear_fov_deg", ring_camera_clear_fov_deg_, 80.0);
    }
    nh.param("ring_camera_yaw_offset_deg", ring_camera_yaw_offset_deg_, -1.0);
    if (ring_camera_yaw_offset_deg_ < 0.0) {
      nh.param("middle_camera_yaw_offset_deg", ring_camera_yaw_offset_deg_, 0.0);
    }

    lidar_hold_ring_min_ = std::max(0.0, lidar_hold_ring_min_);
    lidar_hold_ring_max_ = std::max(lidar_hold_ring_min_, lidar_hold_ring_max_);
    ring_camera_clear_timeout_sec_ = std::max(0.0, ring_camera_clear_timeout_sec_);
    ring_camera_clear_fov_deg_ = std::max(0.0, std::min(360.0, ring_camera_clear_fov_deg_));

    ring_unseen_since_sec_.clear();
    ROS_INFO("[%s] lidar_hold_ring=[%.2f, %.2f] m, ring_camera_clear_timeout_sec=%.2f s, ring_camera_fov=%.1f deg, ring_camera_yaw_offset=%.1f deg",
             name_.c_str(), lidar_hold_ring_min_, lidar_hold_ring_max_,
             ring_camera_clear_timeout_sec_, ring_camera_clear_fov_deg_, ring_camera_yaw_offset_deg_);
  }

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y, double* max_x, double* max_y) override {
    last_robot_x_ = robot_x;
    last_robot_y_ = robot_y;
    last_robot_yaw_ = robot_yaw;
    has_robot_pose_ = true;
    costmap_2d::ObstacleLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
  }

  void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j) override {
    if (ring_camera_clear_timeout_sec_ > 1e-6 && has_robot_pose_) {
      clearHoldRingByCameraEvidence(master_grid, min_i, min_j, max_i, max_j);
    }
    costmap_2d::ObstacleLayer::updateCosts(master_grid, min_i, min_j, max_i, max_j);
  }

  void matchSize() override {
    costmap_2d::ObstacleLayer::matchSize();
    ring_unseen_since_sec_.clear();
  }

  void reset() override {
    costmap_2d::ObstacleLayer::reset();
    ring_unseen_since_sec_.clear();
  }

 protected:
  struct ClearCell {
    explicit ClearCell(unsigned char* map) : map_(map) {}
    inline void operator()(unsigned int offset) const { map_[offset] = costmap_2d::FREE_SPACE; }
    unsigned char* map_;
  };

  static double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  bool inCameraFov(double dx, double dy) const {
    if (ring_camera_clear_fov_deg_ >= 359.9) return true;
    const double yaw_center = last_robot_yaw_ + ring_camera_yaw_offset_deg_ * M_PI / 180.0;
    const double bearing = std::atan2(dy, dx);
    const double d = std::fabs(normalizeAngle(bearing - yaw_center));
    const double half_fov = 0.5 * ring_camera_clear_fov_deg_ * M_PI / 180.0;
    return d <= half_fov;
  }

  void clearHoldRingByCameraEvidence(const costmap_2d::Costmap2D& master_grid,
                                     int min_i, int min_j, int max_i, int max_j) {
    const size_t n = getSizeInCellsX() * getSizeInCellsY();
    if (ring_unseen_since_sec_.size() != n) {
      ring_unseen_since_sec_.assign(n, -1.0);
    }
    const double now = ros::Time::now().toSec();
    const double r0_2 = lidar_hold_ring_min_ * lidar_hold_ring_min_;
    const double r1_2 = lidar_hold_ring_max_ * lidar_hold_ring_max_;

    const int i0 = std::max(0, min_i);
    const int j0 = std::max(0, min_j);
    const int i1 = std::min(static_cast<int>(getSizeInCellsX()), max_i);
    const int j1 = std::min(static_cast<int>(getSizeInCellsY()), max_j);
    if (i0 >= i1 || j0 >= j1) return;

    for (int j = j0; j < j1; ++j) {
      for (int i = i0; i < i1; ++i) {
        double wx = 0.0, wy = 0.0;
        mapToWorld(static_cast<unsigned int>(i), static_cast<unsigned int>(j), wx, wy);
        const double dx = wx - last_robot_x_;
        const double dy = wy - last_robot_y_;
        const double r2 = dx * dx + dy * dy;
        const unsigned int idx = getIndex(static_cast<unsigned int>(i), static_cast<unsigned int>(j));

        // 只在环带 + 相机可见扇区内做“相机看不到超时清除”。
        if (r2 < r0_2 || r2 > r1_2 || !inCameraFov(dx, dy)) {
          ring_unseen_since_sec_[idx] = -1.0;
          continue;
        }

        const bool lidar_occ = (costmap_[idx] >= costmap_2d::LETHAL_OBSTACLE);
        const bool camera_occ = (master_grid.getCost(static_cast<unsigned int>(i),
                                                     static_cast<unsigned int>(j)) >= costmap_2d::LETHAL_OBSTACLE);
        if (!lidar_occ || camera_occ) {
          ring_unseen_since_sec_[idx] = -1.0;
          continue;
        }

        if (ring_unseen_since_sec_[idx] < 0.0) {
          ring_unseen_since_sec_[idx] = now;
          continue;
        }
        if (now - ring_unseen_since_sec_[idx] >= ring_camera_clear_timeout_sec_) {
          costmap_[idx] = costmap_2d::FREE_SPACE;
          ring_unseen_since_sec_[idx] = -1.0;
        }
      }
    }
  }

  void raytraceFreespace(const costmap_2d::Observation& clearing_observation,
                         double* min_x, double* min_y,
                         double* max_x, double* max_y) override {
    // 若环带无效，退回标准清除行为。
    if (lidar_hold_ring_max_ <= lidar_hold_ring_min_ + 1e-6) {
      costmap_2d::ObstacleLayer::raytraceFreespace(clearing_observation, min_x, min_y, max_x, max_y);
      return;
    }

    const double ox = clearing_observation.origin_.x;
    const double oy = clearing_observation.origin_.y;
    const double raytrace_max = std::max(0.0, clearing_observation.raytrace_range_);
    if (raytrace_max <= 1e-6) return;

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
      const double ux = dx / full_dist;
      const double uy = dy / full_dist;

      // 环带内 [ring_min, ring_max] 冻结清除；其余区间正常清除。
      clearSegmentOnRay(ox, oy, ux, uy, 0.0, std::min(end_r, lidar_hold_ring_min_), min_x, min_y, max_x, max_y);
      if (end_r > lidar_hold_ring_max_) {
        clearSegmentOnRay(ox, oy, ux, uy, lidar_hold_ring_max_, end_r, min_x, min_y, max_x, max_y);
      }
    }
  }

  void clearSegmentOnRay(double ox, double oy, double ux, double uy,
                         double r0, double r1,
                         double* min_x, double* min_y, double* max_x, double* max_y) {
    if (r1 <= r0 + 1e-6) return;

    const double start_wx = ox + ux * r0;
    const double start_wy = oy + uy * r0;
    const double end_wx = ox + ux * r1;
    const double end_wy = oy + uy * r1;

    int ex0 = 0, ey0 = 0, ex1 = 0, ey1 = 0;
    worldToMapEnforceBounds(start_wx, start_wy, ex0, ey0);
    worldToMapEnforceBounds(end_wx, end_wy, ex1, ey1);
    if (ex0 == ex1 && ey0 == ey1) return;

    const unsigned int x0 = static_cast<unsigned int>(ex0);
    const unsigned int y0 = static_cast<unsigned int>(ey0);
    const unsigned int x1 = static_cast<unsigned int>(ex1);
    const unsigned int y1 = static_cast<unsigned int>(ey1);

    double clip_start_wx = 0.0, clip_start_wy = 0.0;
    double clip_end_wx = 0.0, clip_end_wy = 0.0;
    mapToWorld(x0, y0, clip_start_wx, clip_start_wy);
    mapToWorld(x1, y1, clip_end_wx, clip_end_wy);

    const double seg_len = std::hypot(clip_end_wx - clip_start_wx, clip_end_wy - clip_start_wy);
    if (seg_len <= 1e-6) return;

    ClearCell marker(costmap_);
    raytraceLine(marker, x0, y0, x1, y1, cellDistance(seg_len));
    updateRaytraceBounds(clip_start_wx, clip_start_wy, clip_end_wx, clip_end_wy,
                         seg_len, min_x, min_y, max_x, max_y);
  }

 private:
  double lidar_hold_ring_min_;
  double lidar_hold_ring_max_;
  double ring_camera_clear_timeout_sec_;
  double ring_camera_clear_fov_deg_;
  double ring_camera_yaw_offset_deg_;
  double last_robot_x_;
  double last_robot_y_;
  double last_robot_yaw_;
  bool has_robot_pose_;
  std::vector<double> ring_unseen_since_sec_;
};

}  // namespace sentry_nav

PLUGINLIB_EXPORT_CLASS(sentry_nav::BlindZoneObstacleLayer, costmap_2d::Layer)
