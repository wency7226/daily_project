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
      : lidar_small_(0.0),
        lidar_blind_clear_radius_(0.0),
        lidar_blind_mark_radius_(0.0),
        last_robot_x_(0.0),
        last_robot_y_(0.0),
        has_robot_pose_(false),
        prev_ready_(false) {}

  void onInitialize() override {
    costmap_2d::ObstacleLayer::onInitialize();
    ros::NodeHandle nh("~/" + name_);
    nh.param("lidar_small", lidar_small_, 0.0);
    nh.param("lidar_blind_clear_radius", lidar_blind_clear_radius_, -1.0);
    nh.param("lidar_blind_mark_radius", lidar_blind_mark_radius_, -1.0);
    // 兼容旧参数名，避免历史配置直接失效。
    if (lidar_blind_clear_radius_ < 0.0) nh.param("blind_clear_radius", lidar_blind_clear_radius_, 0.0);
    if (lidar_blind_mark_radius_ < 0.0) nh.param("blind_mark_radius", lidar_blind_mark_radius_, 0.0);

    lidar_small_ = std::max(0.0, lidar_small_);
    lidar_blind_clear_radius_ = std::max(0.0, lidar_blind_clear_radius_);
    lidar_blind_mark_radius_ = std::max(0.0, lidar_blind_mark_radius_);
    // 约束半径关系，保证 small <= mark <= clear。
    lidar_blind_mark_radius_ = std::max(lidar_blind_mark_radius_, lidar_small_);
    lidar_blind_clear_radius_ = std::max(lidar_blind_clear_radius_, lidar_blind_mark_radius_);

    ROS_INFO("[%s] lidar_small=%.3f m, lidar_blind_mark_radius=%.3f m, lidar_blind_clear_radius=%.3f m",
             name_.c_str(), lidar_small_, lidar_blind_mark_radius_, lidar_blind_clear_radius_);
    prev_ready_ = false;
  }

  void updateBounds(double robot_x, double robot_y, double robot_yaw,
                    double* min_x, double* min_y, double* max_x, double* max_y) override {
    last_robot_x_ = robot_x;
    last_robot_y_ = robot_y;
    has_robot_pose_ = true;
    costmap_2d::ObstacleLayer::updateBounds(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
  }

  void updateCosts(costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j) override {
    if (lidar_blind_mark_radius_ > lidar_small_ + 1e-6 && has_robot_pose_) {
      suppressNewNearFieldMarks(min_i, min_j, max_i, max_j);
    }
    costmap_2d::ObstacleLayer::updateCosts(master_grid, min_i, min_j, max_i, max_j);
    snapshotCurrentCostmap();
  }

  void matchSize() override {
    costmap_2d::ObstacleLayer::matchSize();
    prev_ready_ = false;
    prev_costmap_.clear();
  }

  void reset() override {
    costmap_2d::ObstacleLayer::reset();
    prev_ready_ = false;
    prev_costmap_.clear();
  }

 protected:
  struct ClearCell {
    explicit ClearCell(unsigned char* map) : map_(map) {}
    inline void operator()(unsigned int offset) const { map_[offset] = costmap_2d::FREE_SPACE; }
    unsigned char* map_;
  };

  void suppressNewNearFieldMarks(int min_i, int min_j, int max_i, int max_j) {
    if (!prev_ready_ || prev_costmap_.size() != getSizeInCellsX() * getSizeInCellsY()) return;
    const double r_small2 = lidar_small_ * lidar_small_;
    const double r_mark2 = lidar_blind_mark_radius_ * lidar_blind_mark_radius_;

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
        // 内环正常更新；仅在 (small, mark] 抑制新mark。
        if (r2 <= r_small2 || r2 > r_mark2) continue;

        const unsigned int idx = getIndex(static_cast<unsigned int>(i), static_cast<unsigned int>(j));
        const unsigned char prev = prev_costmap_[idx];
        const unsigned char cur = costmap_[idx];
        const bool prev_occupied = prev >= costmap_2d::LETHAL_OBSTACLE;
        const bool cur_occupied = cur >= costmap_2d::LETHAL_OBSTACLE;
        // 仅抑制盲区内“新写入”的障碍；已存在障碍保留。
        if (cur_occupied && !prev_occupied) {
          costmap_[idx] = prev;
        }
      }
    }
  }

  void snapshotCurrentCostmap() {
    const size_t n = getSizeInCellsX() * getSizeInCellsY();
    prev_costmap_.assign(costmap_, costmap_ + n);
    prev_ready_ = true;
  }

  void raytraceFreespace(const costmap_2d::Observation& clearing_observation,
                         double* min_x, double* min_y,
                         double* max_x, double* max_y) override {
    if (lidar_blind_clear_radius_ <= lidar_small_ + 1e-6) {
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
      // 内环 [0, small] 正常清除。
      clearSegmentOnRay(ox, oy, ux, uy, 0.0, std::min(end_r, lidar_small_), min_x, min_y, max_x, max_y);
      // 外环 (blind_clear, +inf) 正常清除；中环 (small, blind_clear] 冻结清除。
      if (end_r > lidar_blind_clear_radius_) {
        clearSegmentOnRay(ox, oy, ux, uy, lidar_blind_clear_radius_, end_r, min_x, min_y, max_x, max_y);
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
  double lidar_small_;
  double lidar_blind_clear_radius_;
  double lidar_blind_mark_radius_;
  double last_robot_x_;
  double last_robot_y_;
  bool has_robot_pose_;
  std::vector<unsigned char> prev_costmap_;
  bool prev_ready_;
};

}  // namespace sentry_nav

PLUGINLIB_EXPORT_CLASS(sentry_nav::BlindZoneObstacleLayer, costmap_2d::Layer)
