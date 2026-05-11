/**
 * @file terrain_obstacle_gate_node.cpp
 * @brief 门控融合节点：用「地形连通地面」约束 /scan，再与 /terrain/obstacle_cloud 合并为单一障碍点云。
 *
 * 数据流（默认话题）：
 *   /terrain/ground_cloud      -> 建 2.5D 地面栅格（每格 min_z + 点数）
 *   /terrain/obstacle_cloud    -> 缓存一级地形障碍点云
 *   /scan                      -> 投影为 3D 点云后与地面对比，分为 accepted / rejected
 *   输出 /terrain/obstacle_fused = obstacle_cloud + scan_accepted
 *
 * 坐标：统一变换到 robot_base_frame（默认 body_foot），与 move_base 基座一致便于后续接 costmap。
 */
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <laser_geometry/laser_geometry.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_listener.h>

namespace {
/** 栅格单元：存该 (ix,iy) 格内点的最低 z 与点数，用于与 scan 点比高差。 */
struct CellData {
  float min_z = std::numeric_limits<float>::infinity();
  int count = 0;
};

/** 将二维栅格索引编码为 unordered_map 的 key（高 32 位 ix，低 32 位 iy）。 */
inline int64_t makeKey(int ix, int iy) {
  return (static_cast<int64_t>(ix) << 32) ^ static_cast<uint32_t>(iy);
}
}  // namespace

class TerrainObstacleGateNode {
 public:
  /**
   * 构造函数：读私有参数、创建订阅与发布器。
   * - scan / ground / terrain_obstacle 三路异步到达，用互斥锁保护共享栅格与障碍缓存。
   */
  TerrainObstacleGateNode() : nh_(), pnh_("~"), tf_listener_(ros::Duration(10.0)) {
    pnh_.param<std::string>("robot_base_frame", robot_base_frame_, "body_foot");
    pnh_.param<std::string>("scan_topic", scan_topic_, "/scan");
    pnh_.param<std::string>("input_slice_cloud_topic", input_slice_cloud_topic_, "/livox/lidar_filter1");
    pnh_.param<std::string>("ground_cloud_topic", ground_cloud_topic_, "/terrain/ground_cloud");
    pnh_.param<std::string>("terrain_obstacle_topic", terrain_obstacle_topic_, "/terrain/obstacle_cloud");
    pnh_.param<std::string>("fused_obstacle_topic", fused_obstacle_topic_, "/terrain/obstacle_fused");
    pnh_.param<std::string>("scan_accepted_topic", scan_accepted_topic_, "/terrain/scan_accepted");
    pnh_.param<std::string>("scan_rejected_topic", scan_rejected_topic_, "/terrain/scan_rejected");
    pnh_.param<bool>("enable_ab_compare", enable_ab_compare_, false);
    pnh_.param<std::string>("plan1_accepted_topic", plan1_accepted_topic_, "/terrain/plan1_accepted");
    pnh_.param<std::string>("plan1_rejected_topic", plan1_rejected_topic_, "/terrain/plan1_rejected");
    pnh_.param<std::string>("plan2_accepted_topic", plan2_accepted_topic_, "/terrain/plan2_accepted");
    pnh_.param<std::string>("plan2_rejected_topic", plan2_rejected_topic_, "/terrain/plan2_rejected");

    pnh_.param<double>("grid_resolution", grid_resolution_, 0.10);
    // 地面参考高度估计方式：true 用邻域中位数（更抗异常点），false 用最小值（更敏感）。
    pnh_.param<bool>("use_median_ground_z", use_median_ground_z_, true);
    pnh_.param<double>("ground_match_radius", ground_match_radius_, 0.15);
    pnh_.param<double>("max_scan_height_over_ground", max_scan_height_over_ground_, 0.10);
    pnh_.param<double>("min_scan_height_obstacle", min_scan_height_obstacle_, 0.15);
    pnh_.param<double>("scan_slice_z_low", scan_slice_z_low_, -0.05);
    pnh_.param<double>("scan_slice_z_high", scan_slice_z_high_, 1.80);
    pnh_.param<double>("slice_voxel_size", slice_voxel_size_, 0.05);
    pnh_.param<double>("tick_period_sec", tick_period_sec_, 0.05);
    pnh_.param<bool>("use_livox_slice", use_livox_slice_, false);
    pnh_.param<double>("scan_obstacle_z_min", scan_obstacle_z_min_, -1.0);
    pnh_.param<double>("scan_obstacle_z_max", scan_obstacle_z_max_, 2.0);
    pnh_.param<double>("slice_crop_xy_half", slice_crop_xy_half_, 50.0);
    pnh_.param<int>("min_points_per_ground_cell", min_points_per_ground_cell_, 2);
    // 方案一开关：按 (ix,iy) 是否命中地面栅格判 reject（忽略 scan 的 z）。
    // 因 LaserScan 投回 3D 后所有点 z=0，z 比高差不再可用，该开关默认打开。
    pnh_.param<bool>("gate_by_ground_cells", gate_by_ground_cells_, true);
    // 方案一的墙/椅豁免半径：scan 点邻域 (±obstacle_match_radius) 内若有 obstacle_cloud
    // 点，即使在地面格里也强制 accept，避免误 reject 墙根、椅脚。
    pnh_.param<double>("obstacle_match_radius", obstacle_match_radius_, 0.20);
    // 是否把 scan_accepted 加入 /terrain/obstacle_fused：
    //   true  -> fused = terrain_obs + scan_accepted（默认；scan 能补盲）
    //   false -> fused = terrain_obs（避免 LaserScan z=0 在 map 下形成一层幻影障碍）
    // 开关关闭时，scan_accepted / scan_rejected 话题仍正常发布，方便调试。
    pnh_.param<bool>("include_scan_in_fused", include_scan_in_fused_, false);
    // 是否把一级 terrain obstacle 并入 fused。动态人形场景下可关闭以抑制残影。
    pnh_.param<bool>("include_terrain_obs_in_fused", include_terrain_obs_in_fused_, true);
    // obstacle_cloud 每帧更新时是否也发布 fused：开启后 costmap 清 raytrace 将不再依赖 /scan 节拍，
    // 可避免「人走了但 local_costmap 迟迟不更新」。
    pnh_.param<bool>("publish_fused_on_obstacle_cloud", publish_fused_on_obstacle_cloud_, true);
    // 两次 fused 发布之间的最小间隔（秒），减轻 Livox 与 /scan 同周期双发
    pnh_.param<double>("fused_publish_min_interval_sec", fused_publish_min_interval_sec_, 0.02);
    // 未知区策略：当点周围找不到 ground 栅格时，是否按障碍保守接收。
    // true: 未知区 -> accepted（更保守，易出现边缘环形障碍）
    // false: 未知区 -> rejected（更干净，优先抑制“整圈障碍”）
    pnh_.param<bool>("accept_unknown_as_obstacle", accept_unknown_as_obstacle_, true);
    // 未知区近距离补收（米）：即便 accept_unknown_as_obstacle=false，近距离未知点仍可按障碍接收，
    // 避免“人/树进入后偶发不显示”。<=0 表示关闭。
    pnh_.param<double>("accept_unknown_near_radius_m", accept_unknown_near_radius_m_, 0.0);
    // 斜坡抑制：局部地面坡度低于阈值且点高差不大时，按地面处理，减少“连续斜坡被当障碍”。
    pnh_.param<bool>("enable_slope_gate", enable_slope_gate_, false);
    pnh_.param<double>("slope_ground_max_deg", slope_ground_max_deg_, 12.0);
    pnh_.param<double>("slope_ground_max_dz", slope_ground_max_dz_, 0.20);
    // 时间同步容忍：ground / terrain obstacle 相对当前门控输入的最大允许时差（秒）。
    // 超时则视为陈旧数据并丢弃，减少“人走后短暂拖影”。
    pnh_.param<double>("max_ground_grid_age_sec", max_ground_grid_age_sec_, 0.20);
    pnh_.param<double>("max_terrain_obs_age_sec", max_terrain_obs_age_sec_, 0.20);

    if (enable_ab_compare_) {
      scan_sub_ = nh_.subscribe(scan_topic_, 5, &TerrainObstacleGateNode::scanCb, this);
      slice_sub_ = nh_.subscribe(input_slice_cloud_topic_, 2, &TerrainObstacleGateNode::livoxCb, this);
      tick_timer_ = nh_.createTimer(ros::Duration(std::max(0.005, tick_period_sec_)),
                                    &TerrainObstacleGateNode::tickCb, this);
    } else if (use_livox_slice_) {
      slice_sub_ = nh_.subscribe(input_slice_cloud_topic_, 2, &TerrainObstacleGateNode::livoxCb, this);
      tick_timer_ = nh_.createTimer(ros::Duration(std::max(0.005, tick_period_sec_)),
                                    &TerrainObstacleGateNode::tickCb, this);
    } else {
      scan_sub_ = nh_.subscribe(scan_topic_, 5, &TerrainObstacleGateNode::scanCb, this);
    }
    ground_sub_ = nh_.subscribe(ground_cloud_topic_, 2, &TerrainObstacleGateNode::groundCb, this);
    terrain_obs_sub_ = nh_.subscribe(terrain_obstacle_topic_, 2, &TerrainObstacleGateNode::terrainObsCb, this);

    fused_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(fused_obstacle_topic_, 2);
    accepted_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(scan_accepted_topic_, 2);
    rejected_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(scan_rejected_topic_, 2);
    if (enable_ab_compare_) {
      plan1_accepted_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(plan1_accepted_topic_, 2);
      plan1_rejected_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(plan1_rejected_topic_, 2);
      plan2_accepted_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(plan2_accepted_topic_, 2);
      plan2_rejected_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(plan2_rejected_topic_, 2);
    }
    ROS_INFO("terrain_obstacle_gate_node started. use_livox_slice=%s, enable_ab_compare=%s, tick_period_sec=%.3f",
             use_livox_slice_ ? "true" : "false",
             enable_ab_compare_ ? "true" : "false",
             tick_period_sec_);
  }
  /** 方案二输入：缓存最近一帧 livox 点云（变换到 robot_base_frame 后）。 */
  void livoxCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);
    pcl::PointCloud<pcl::PointXYZ> cloud_base;
    if (!toBaseFrame(cloud, msg->header.frame_id, cloud_base)) return;

    pcl::PointCloud<pcl::PointXYZ> cloud_clean;
    std::vector<int> nan_idx;
    pcl::removeNaNFromPointCloud(cloud_base, cloud_clean, nan_idx);
    cloud_base.swap(cloud_clean);
    clipSliceCloudRoi(cloud_base);

    if (slice_voxel_size_ > 1e-6 && !cloud_base.empty()) {
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setInputCloud(cloud_base.makeShared());
      const float lf = static_cast<float>(slice_voxel_size_);
      vg.setLeafSize(lf, lf, lf);
      pcl::PointCloud<pcl::PointXYZ> filtered;
      vg.filter(filtered);
      cloud_base.swap(filtered);
    }

    std::lock_guard<std::mutex> lk(data_mutex_);
    latest_slice_cloud_.reset(new pcl::PointCloud<pcl::PointXYZ>(cloud_base));
    last_slice_stamp_ = msg->header.stamp;
  }

  /** 方案二主节拍：从最近 livox 帧做薄片门控，再与 terrain obstacle 融合。 */
  void tickCb(const ros::TimerEvent&) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr slice(new pcl::PointCloud<pcl::PointXYZ>());
    std::unordered_map<int64_t, CellData> grid_copy;
    pcl::PointCloud<pcl::PointXYZ>::Ptr terrain_obs(new pcl::PointCloud<pcl::PointXYZ>());
    ros::Time slice_stamp;
    ros::Time last_g;
    ros::Time last_o;
    {
      std::lock_guard<std::mutex> lk(data_mutex_);
      if (!latest_slice_cloud_) return;
      *slice = *latest_slice_cloud_;
      grid_copy = ground_grid_;
      if (latest_terrain_obstacles_) *terrain_obs = *latest_terrain_obstacles_;
      slice_stamp = last_slice_stamp_;
      last_g = last_ground_stamp_;
      last_o = last_obs_stamp_;
    }
    if (!isStampFresh(last_g, slice_stamp, max_ground_grid_age_sec_)) {
      grid_copy.clear();
    }
    if (!isStampFresh(last_o, slice_stamp, max_terrain_obs_age_sec_)) {
      terrain_obs->clear();
    }

    pcl::PointCloud<pcl::PointXYZ> accepted, rejected;
    accepted.reserve(slice->size() / 2);
    rejected.reserve(slice->size() / 2);
    gateSlicePoints(*slice, grid_copy, accepted, rejected);

    pcl::PointCloud<pcl::PointXYZ> fused;
    if (include_terrain_obs_in_fused_) {
      fused = *terrain_obs;
    }
    if (include_scan_in_fused_) {
      fused += accepted;
    }

    if (enable_ab_compare_) {
      publishDebugCloud(plan2_accepted_pub_, accepted, slice_stamp);
      publishDebugCloud(plan2_rejected_pub_, rejected, slice_stamp);
    }
    if (use_livox_slice_) {
      publishFusedOutput(fused, accepted, rejected, slice_stamp, last_g, last_o);
    }
    ROS_INFO_THROTTLE(1.0, "[slice] pts=%zu accepted=%zu rejected=%zu terrain_obs=%zu fused=%zu",
                      slice->size(), accepted.size(), rejected.size(), terrain_obs->size(), fused.size());
  }


 private:
  /**
   * 地面点云后续回调：把 ground 点云变到基座系后，按 grid_resolution 建栅格并替换全局 ground_grid_。
   *  scan 门控用该栅格估计「脚下地面高度」。
   */
  void groundCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *cloud);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_base(new pcl::PointCloud<pcl::PointXYZ>());
    if (!toBaseFrame(*cloud, msg->header.frame_id, *cloud_base)) return;

    std::unordered_map<int64_t, CellData> local_grid;
    local_grid.reserve(cloud_base->size() / 3);
    for (const auto& p : cloud_base->points) {
      int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      int iy = static_cast<int>(std::floor(p.y / grid_resolution_));
      int64_t k = makeKey(ix, iy);
      auto& c = local_grid[k];
      c.min_z = std::min(c.min_z, p.z);
      ++c.count;
    }

    std::lock_guard<std::mutex> lk(data_mutex_);
    ground_grid_.swap(local_grid);
    last_ground_stamp_ = msg->header.stamp;
  }

  /**
   * 一级地形障碍回调：缓存 terrain_traversability_node 输出的 obstacle_cloud（已应在基座系）。
   * scan 到来时与 accepted 部分拼成 fused；同时建立 obstacle_grid_，用于方案一的墙/椅豁免。
   */
  void terrainObsCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *cloud);
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_base(new pcl::PointCloud<pcl::PointXYZ>());
    if (!toBaseFrame(*cloud, msg->header.frame_id, *cloud_base)) return;

    std::unordered_set<int64_t> obs_cells;
    obs_cells.reserve(cloud_base->size());
    for (const auto& p : cloud_base->points) {
      int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      int iy = static_cast<int>(std::floor(p.y / grid_resolution_));
      obs_cells.insert(makeKey(ix, iy));
    }

    {
      std::lock_guard<std::mutex> lk(data_mutex_);
      latest_terrain_obstacles_.reset(new pcl::PointCloud<pcl::PointXYZ>(*cloud_base));
      obstacle_cells_.swap(obs_cells);
      last_obs_stamp_ = msg->header.stamp;
    }

    // Livox 障碍每帧都会驱动 fused 发布：否则 fused 只跟 /scan 节拍，人走后 costmap 可能长时间不 raytrace。
    if (publish_fused_on_obstacle_cloud_ && include_terrain_obs_in_fused_) {
      publishFusedFromTerrainObs(msg->header.stamp);
    }
  }

  /**
   * 激光扫描回调（主节拍）：每帧 scan 触发一次融合输出。
   * 步骤：LaserScan -> PointCloud2 -> 变到基座系 -> 用地面栅格门控 -> 与 terrain 障碍合并 -> 发布。
   */
  void scanCb(const sensor_msgs::LaserScanConstPtr& scan) {
    sensor_msgs::PointCloud2 scan_cloud_msg;
    try {
      projector_.projectLaser(*scan, scan_cloud_msg);
    } catch (const std::exception& e) {
      ROS_WARN_THROTTLE(1.0, "projectLaser failed: %s", e.what());
      return;
    }

    pcl::PointCloud<pcl::PointXYZ> scan_cloud;
    pcl::fromROSMsg(scan_cloud_msg, scan_cloud);
    pcl::PointCloud<pcl::PointXYZ> scan_base;
    if (!toBaseFrame(scan_cloud, scan->header.frame_id, scan_base)) return;

    std::unordered_map<int64_t, CellData> grid_copy;
    std::unordered_set<int64_t> obs_cells_copy;
    pcl::PointCloud<pcl::PointXYZ>::Ptr terrain_obs(new pcl::PointCloud<pcl::PointXYZ>());
    ros::Time last_g;
    ros::Time last_o;
    {
      std::lock_guard<std::mutex> lk(data_mutex_);
      grid_copy = ground_grid_;
      obs_cells_copy = obstacle_cells_;
      if (latest_terrain_obstacles_) {
        *terrain_obs = *latest_terrain_obstacles_;
      }
      last_g = last_ground_stamp_;
      last_o = last_obs_stamp_;
    }
    if (!isStampFresh(last_g, scan->header.stamp, max_ground_grid_age_sec_)) {
      grid_copy.clear();
      obs_cells_copy.clear();
    }
    if (!isStampFresh(last_o, scan->header.stamp, max_terrain_obs_age_sec_)) {
      terrain_obs->clear();
      obs_cells_copy.clear();
    }

    pcl::PointCloud<pcl::PointXYZ> accepted, rejected;
    accepted.reserve(scan_base.size() / 2);
    rejected.reserve(scan_base.size() / 2);
    gateScanPoints(scan_base, grid_copy, obs_cells_copy, accepted, rejected);

    pcl::PointCloud<pcl::PointXYZ> fused;
    if (include_terrain_obs_in_fused_) {
      fused = *terrain_obs;
    }
    if (include_scan_in_fused_) {
      fused += accepted;
    }

    if (enable_ab_compare_) {
      publishDebugCloud(plan1_accepted_pub_, accepted, scan->header.stamp);
      publishDebugCloud(plan1_rejected_pub_, rejected, scan->header.stamp);
    }
    if (!use_livox_slice_) {
      publishFusedOutput(fused, accepted, rejected, scan->header.stamp, last_g, last_o);
    }
    ROS_INFO_THROTTLE(1.0, "[gate] scan_pts=%zu accepted=%zu rejected=%zu terrain_obs=%zu fused=%zu",
                      scan_base.size(), accepted.size(), rejected.size(), terrain_obs->size(), fused.size());
  }

  /** obstacle_cloud 到达时补发一次 fused（无 scan 分支；accepted/rejected 发空）。 */
  void publishFusedFromTerrainObs(const ros::Time& obstacle_stamp) {
    pcl::PointCloud<pcl::PointXYZ> empty_acc;
    pcl::PointCloud<pcl::PointXYZ> empty_rej;
    pcl::PointCloud<pcl::PointXYZ> fused;
    ros::Time last_g, last_o;
    {
      std::lock_guard<std::mutex> lk(data_mutex_);
      last_g = last_ground_stamp_;
      last_o = last_obs_stamp_;
      if (latest_terrain_obstacles_) {
        fused = *latest_terrain_obstacles_;
      }
    }
    publishFusedOutput(fused, empty_acc, empty_rej, obstacle_stamp, last_g, last_o);
  }

  /**
   * 统一的发布入口：两条路径（scanCb / terrainObsCb）共用。
   * - 使用 last_fused_pub_ 做最小间隔节流，避免同周期重复发布；
   * - stamp 策略：实车下钳到 ros::Time::now()（或更新的 last_g/last_o），
   *   避免 costmap 因为 stamp 过旧而 TF 失败、整帧丢弃。
   */
  void publishFusedOutput(const pcl::PointCloud<pcl::PointXYZ>& fused,
                          const pcl::PointCloud<pcl::PointXYZ>& accepted,
                          const pcl::PointCloud<pcl::PointXYZ>& rejected,
                          const ros::Time& stamp_hint,
                          const ros::Time& last_g,
                          const ros::Time& last_o) {
    const ros::Time now = ros::Time::now();
    if (!last_fused_pub_.isZero() &&
        (now - last_fused_pub_).toSec() < fused_publish_min_interval_sec_) {
      return;
    }

    sensor_msgs::PointCloud2 fused_msg, acc_msg, rej_msg;
    pcl::toROSMsg(fused, fused_msg);
    pcl::toROSMsg(accepted, acc_msg);
    pcl::toROSMsg(rejected, rej_msg);

    ros::Time fused_stamp = stamp_hint;
    if (fused_stamp.isZero()) fused_stamp = now;
    if (last_o > fused_stamp) fused_stamp = last_o;
    if (last_g > fused_stamp) fused_stamp = last_g;

    bool use_sim = false;
    ros::NodeHandle nh;
    nh.param("/use_sim_time", use_sim, false);
    if (!use_sim) {
      if (fused_stamp < now) fused_stamp = now;
    } else {
      ros::Time tf_latest;
      try {
        std::string tf_err;
        if (tf_listener_.getLatestCommonTime(robot_base_frame_, "map", tf_latest, &tf_err) != 0) {
          tf_latest = ros::Time();
        }
      } catch (const tf::TransformException&) {
        tf_latest = ros::Time();
      }
      if (!tf_latest.isZero() && fused_stamp < tf_latest) {
        fused_stamp = tf_latest;
      }
      // costmap 丢弃条件：stamp + transform_tolerance < now；播包/异步融合时 slice 戳可能落后数十秒。
      const ros::Duration kMaxLag(2.5);  // 略小于 costmap transform_tolerance（默认常配 3s）
      if (!now.isZero() && fused_stamp < now - kMaxLag) {
        fused_stamp = now;
      }
    }

    fused_msg.header.stamp = fused_stamp;
    fused_msg.header.frame_id = robot_base_frame_;
    acc_msg.header = fused_msg.header;
    rej_msg.header = fused_msg.header;
    fused_pub_.publish(fused_msg);
    accepted_pub_.publish(acc_msg);
    rejected_pub_.publish(rej_msg);
    last_fused_pub_ = now;
  }

  /** 发布 A/B 对比调试点云（不参与主 fused 输出）。 */
  void publishDebugCloud(ros::Publisher& pub,
                         const pcl::PointCloud<pcl::PointXYZ>& cloud,
                         const ros::Time& stamp_hint) {
    if (!pub) return;
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.frame_id = robot_base_frame_;
    msg.header.stamp = stamp_hint.isZero() ? ros::Time::now() : stamp_hint;
    pub.publish(msg);
  }

  /**
   * 对投影后的 scan 点逐点门控。
   * @param scan_base   已在 robot_base_frame 下的 scan 点云（LaserScan 投回 3D 后 z≡0）
   * @param grid        地面栅格快照（与当前 scan 时刻可能略有偏差，首版未做时间同步）
   * @param obs_cells   一级地形障碍栅格（墙/椅/桌等在此集合内），用于方案一豁免
   * @param accepted    判为障碍、写入 fused 的点
   * @param rejected    判为贴地/地面回波、不写入 fused 的点（调试用）
   *
   * 两种规则二选一（由 gate_by_ground_cells_ 开关切换）：
   *   [A] 方案一（默认）：(ix,iy) 邻域内有地面格且无障碍格 -> rejected；
   *                      邻域有障碍格 -> accepted（墙/椅豁免）；
   *                      既无地面也无障碍 -> accepted（未知区保安全）。
   *   [B] 旧规则：邻域 ground_match_radius 内找地面 min_z，按 dz 分 accepted/rejected。
   *              （LaserScan z=0 情况下 dz 恒大，基本失效；保留给 3D scan 备用。）
   */
  void gateScanPoints(const pcl::PointCloud<pcl::PointXYZ>& scan_base,
                      const std::unordered_map<int64_t, CellData>& grid,
                      const std::unordered_set<int64_t>& obs_cells,
                      pcl::PointCloud<pcl::PointXYZ>& accepted,
                      pcl::PointCloud<pcl::PointXYZ>& rejected) const {
    const int n_ground = std::max(1, static_cast<int>(std::ceil(ground_match_radius_ / grid_resolution_)));
    const int n_obs = std::max(1, static_cast<int>(std::ceil(obstacle_match_radius_ / grid_resolution_)));
    for (const auto& p : scan_base.points) {
      if (p.z < scan_obstacle_z_min_ || p.z > scan_obstacle_z_max_) continue;
      int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      int iy = static_cast<int>(std::floor(p.y / grid_resolution_));

      if (gate_by_ground_cells_) {
        bool has_obs = false;
        for (int dx = -n_obs; dx <= n_obs && !has_obs; ++dx) {
          for (int dy = -n_obs; dy <= n_obs; ++dy) {
            if (obs_cells.count(makeKey(ix + dx, iy + dy))) { has_obs = true; break; }
          }
        }
        if (has_obs) { accepted.push_back(p); continue; }

        bool has_ground = false;
        for (int dx = -n_ground; dx <= n_ground && !has_ground; ++dx) {
          for (int dy = -n_ground; dy <= n_ground; ++dy) {
            auto it = grid.find(makeKey(ix + dx, iy + dy));
            if (it == grid.end()) continue;
            if (it->second.count < min_points_per_ground_cell_) continue;
            has_ground = true; break;
          }
        }
        if (has_ground) {
          rejected.push_back(p);  // 连通地面上的 2D 回波 -> 地面
        } else {
          if (accept_unknown_as_obstacle_) accepted.push_back(p);
          else rejected.push_back(p);
        }
        continue;
      }

      float best_ground_z = std::numeric_limits<float>::infinity();
      const bool found_ground = estimateGroundZ(ix, iy, n_ground, grid, best_ground_z);

      if (!found_ground) {
        const double r = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
        if (accept_unknown_as_obstacle_ ||
            (accept_unknown_near_radius_m_ > 0.0 && r <= accept_unknown_near_radius_m_)) {
          accepted.push_back(p);
        } else {
          rejected.push_back(p);
        }
        continue;
      }
      const double dz = static_cast<double>(p.z - best_ground_z);
      if (enable_slope_gate_) {
        double slope_deg = 0.0;
        if (estimateLocalSlopeDeg(ix, iy, n_ground, grid, slope_deg) &&
            slope_deg <= slope_ground_max_deg_ && dz <= slope_ground_max_dz_) {
          rejected.push_back(p);
          continue;
        }
      }
      if (dz <= max_scan_height_over_ground_) rejected.push_back(p);
      else if (dz >= min_scan_height_obstacle_) accepted.push_back(p);
      else rejected.push_back(p);  // 中间带按地面处理，抑制小坡与贴地噪点误检
    }
  }

  /**
   * 方案二：直接用 Livox 3D 点云做「相对地面 dz」薄片门控。
   * - dz < scan_slice_z_low_：忽略（贴地）
   * - scan_slice_z_low_ <= dz <= max_scan_height_over_ground_：rejected
   * - max_scan_height_over_ground_ < dz < min_scan_height_obstacle_：accepted
   * - min_scan_height_obstacle_ <= dz <= scan_slice_z_high_：accepted
   * - dz > scan_slice_z_high_：忽略（过高，交给 terrain obstacle）
   */
  void gateSlicePoints(const pcl::PointCloud<pcl::PointXYZ>& slice_base,
                       const std::unordered_map<int64_t, CellData>& grid,
                       pcl::PointCloud<pcl::PointXYZ>& accepted,
                       pcl::PointCloud<pcl::PointXYZ>& rejected) const {
    const int n_ground = std::max(1, static_cast<int>(std::ceil(ground_match_radius_ / grid_resolution_)));
    for (const auto& p : slice_base.points) {
      int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      int iy = static_cast<int>(std::floor(p.y / grid_resolution_));

      float best_ground_z = std::numeric_limits<float>::infinity();
      const bool found_ground = estimateGroundZ(ix, iy, n_ground, grid, best_ground_z);

      if (!found_ground) {
        const double r = std::hypot(static_cast<double>(p.x), static_cast<double>(p.y));
        if (accept_unknown_as_obstacle_ ||
            (accept_unknown_near_radius_m_ > 0.0 && r <= accept_unknown_near_radius_m_)) {
          accepted.push_back(p);  // 未知区保安全 / 近距离补收
        } else {
          rejected.push_back(p);  // 未知区按地面/忽略处理，避免边缘整圈障碍
        }
        continue;
      }

      const double dz = static_cast<double>(p.z - best_ground_z);
      if (dz < scan_slice_z_low_) continue;
      if (dz > scan_slice_z_high_) continue;
      if (enable_slope_gate_) {
        double slope_deg = 0.0;
        if (estimateLocalSlopeDeg(ix, iy, n_ground, grid, slope_deg) &&
            slope_deg <= slope_ground_max_deg_ && dz <= slope_ground_max_dz_) {
          rejected.push_back(p);
          continue;
        }
      }
      if (dz <= max_scan_height_over_ground_) {
        rejected.push_back(p);
      } else if (dz >= min_scan_height_obstacle_) {
        accepted.push_back(p);
      } else {
        rejected.push_back(p);  // 中间带按地面处理，降低小坡/地面起伏误检
      }
    }
  }

  /**
   * 在 (ix, iy) 邻域估计地面高度：使用中位数而非最小值，减少斜坡/坑洼场景的系统性抬高误检。
   */
  bool estimateGroundZ(int ix, int iy, int n_ground,
                       const std::unordered_map<int64_t, CellData>& grid,
                       float& ground_z) const {
    std::vector<float> z_samples;
    z_samples.reserve(static_cast<size_t>((2 * n_ground + 1) * (2 * n_ground + 1)));
    for (int dx = -n_ground; dx <= n_ground; ++dx) {
      for (int dy = -n_ground; dy <= n_ground; ++dy) {
        auto it = grid.find(makeKey(ix + dx, iy + dy));
        if (it == grid.end()) continue;
        if (it->second.count < min_points_per_ground_cell_) continue;
        z_samples.push_back(it->second.min_z);
      }
    }
    if (z_samples.empty()) return false;
    if (use_median_ground_z_) {
      const size_t mid = z_samples.size() / 2;
      std::nth_element(z_samples.begin(), z_samples.begin() + mid, z_samples.end());
      ground_z = z_samples[mid];
    } else {
      ground_z = *std::min_element(z_samples.begin(), z_samples.end());
    }
    return true;
  }

  bool estimateLocalSlopeDeg(int ix, int iy, int n_ground,
                             const std::unordered_map<int64_t, CellData>& grid,
                             double& slope_deg) const {
    float z_min = std::numeric_limits<float>::infinity();
    float z_max = -std::numeric_limits<float>::infinity();
    int valid = 0;
    for (int dx = -n_ground; dx <= n_ground; ++dx) {
      for (int dy = -n_ground; dy <= n_ground; ++dy) {
        auto it = grid.find(makeKey(ix + dx, iy + dy));
        if (it == grid.end()) continue;
        if (it->second.count < min_points_per_ground_cell_) continue;
        z_min = std::min(z_min, it->second.min_z);
        z_max = std::max(z_max, it->second.min_z);
        ++valid;
      }
    }
    if (valid < 3 || !std::isfinite(z_min) || !std::isfinite(z_max)) return false;
    const double span = std::max(1e-3, 2.0 * static_cast<double>(n_ground) * grid_resolution_);
    const double rise = static_cast<double>(z_max - z_min);
    slope_deg = std::atan2(rise, span) * 180.0 / M_PI;
    return true;
  }

  bool isStampFresh(const ros::Time& data_stamp,
                    const ros::Time& ref_stamp,
                    double max_age_sec) const {
    if (max_age_sec <= 0.0) return true;
    if (data_stamp.isZero() || ref_stamp.isZero()) return true;
    const double dt = std::fabs((ref_stamp - data_stamp).toSec());
    return dt <= max_age_sec;
  }

  void clipSliceCloudRoi(pcl::PointCloud<pcl::PointXYZ>& cloud) const {
    pcl::PointCloud<pcl::PointXYZ> out;
    out.reserve(cloud.size());
    const double xy = slice_crop_xy_half_;
    constexpr float kZLo = -500.f;
    constexpr float kZHi = 500.f;
    for (const auto& p : cloud.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const double ax = std::fabs(static_cast<double>(p.x));
      const double ay = std::fabs(static_cast<double>(p.y));
      if (ax > xy || ay > xy) continue;
      if (p.z < kZLo || p.z > kZHi) continue;
      out.push_back(p);
    }
    cloud.swap(out);
  }

  /**
   * 将点云从 src_frame 变换到 robot_base_frame_。
   * @return 成功 true；TF 失败 false，调用方应跳过本帧避免错误融合。
   */
  bool toBaseFrame(const pcl::PointCloud<pcl::PointXYZ>& in,
                   const std::string& src_frame,
                   pcl::PointCloud<pcl::PointXYZ>& out) {
    if (src_frame == robot_base_frame_) {
      out = in;
      return true;
    }
    try {
      pcl_ros::transformPointCloud(robot_base_frame_, in, out, tf_listener_);
      return true;
    } catch (const tf::TransformException& e) {
      ROS_WARN_THROTTLE(1.0, "TF transform failed (%s -> %s): %s",
                        src_frame.c_str(), robot_base_frame_.c_str(), e.what());
      return false;
    }
  }

 private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber scan_sub_;
  ros::Subscriber slice_sub_;
  ros::Subscriber ground_sub_;
  ros::Subscriber terrain_obs_sub_;
  ros::Timer tick_timer_;
  ros::Publisher fused_pub_;
  ros::Publisher accepted_pub_;
  ros::Publisher rejected_pub_;
  ros::Publisher plan1_accepted_pub_;
  ros::Publisher plan1_rejected_pub_;
  ros::Publisher plan2_accepted_pub_;
  ros::Publisher plan2_rejected_pub_;
  tf::TransformListener tf_listener_;
  laser_geometry::LaserProjection projector_;

  std::mutex data_mutex_;
  std::unordered_map<int64_t, CellData> ground_grid_;
  std::unordered_set<int64_t> obstacle_cells_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr latest_terrain_obstacles_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr latest_slice_cloud_;
  ros::Time last_ground_stamp_;
  ros::Time last_obs_stamp_;
  ros::Time last_slice_stamp_;
  ros::Time last_fused_pub_;

  std::string robot_base_frame_;
  std::string scan_topic_;
  std::string input_slice_cloud_topic_;
  std::string ground_cloud_topic_;
  std::string terrain_obstacle_topic_;
  std::string fused_obstacle_topic_;
  std::string scan_accepted_topic_;
  std::string scan_rejected_topic_;
  std::string plan1_accepted_topic_;
  std::string plan1_rejected_topic_;
  std::string plan2_accepted_topic_;
  std::string plan2_rejected_topic_;

  double grid_resolution_;
  bool use_median_ground_z_;
  double ground_match_radius_;
  double obstacle_match_radius_;
  double max_scan_height_over_ground_;
  double min_scan_height_obstacle_;
  double scan_slice_z_low_;
  double scan_slice_z_high_;
  double slice_voxel_size_;
  double tick_period_sec_;
  double slice_crop_xy_half_;
  double scan_obstacle_z_min_;
  double scan_obstacle_z_max_;
  int min_points_per_ground_cell_;
  bool gate_by_ground_cells_;
  bool use_livox_slice_;
  bool enable_ab_compare_;
  bool include_scan_in_fused_;
  bool include_terrain_obs_in_fused_;
  bool publish_fused_on_obstacle_cloud_;
  bool accept_unknown_as_obstacle_;
  double accept_unknown_near_radius_m_;
  bool enable_slope_gate_;
  double slope_ground_max_deg_;
  double slope_ground_max_dz_;
  double max_ground_grid_age_sec_;
  double max_terrain_obs_age_sec_;
  double fused_publish_min_interval_sec_;
};

/** 程序入口：初始化 ROS 节点名并 spin。 */
int main(int argc, char** argv) {
  ros::init(argc, argv, "terrain_obstacle_gate_node");
  TerrainObstacleGateNode node;
  ros::spin();
  return 0;
}

