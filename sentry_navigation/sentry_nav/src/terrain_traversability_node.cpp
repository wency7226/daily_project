/**
 * @file terrain_traversability_node.cpp
 * @brief 一级「连通地形」分割：订阅 /livox/lidar_filter1，在机器人局部窗口内做栅格 + BFS，
 *        输出地面点云与初判障碍点云，供门控节点或 RViz 调试。
 *
 * 默认话题：
 *   订阅：input_cloud_topic（默认 /livox/lidar_filter1）
 *   发布：ground_cloud_topic、obstacle_cloud_topic（默认 /terrain/ground_cloud、/terrain/obstacle_cloud）
 *
 * 坐标：输出 header.frame_id 设为 robot_base_frame（默认 body_foot），与导航基座一致。
 */
#include <cmath>
#include <cstdint>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_listener.h>

#include <pcl/filters/filter.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>

namespace {
/** 栅格单元：记录该平面格内点的 z 最小值与点数，用于种子与连通判据。 */
struct CellData {
  float min_z = std::numeric_limits<float>::infinity();// 最小z值
  int count = 0;
};

/** 平面索引 (ix,iy) -> int64 key，供 unordered_map 使用。 */
inline int64_t makeKey(int ix, int iy) {
  return (static_cast<int64_t>(ix) << 32) ^ static_cast<uint32_t>(iy);
}
}  // namespace

class TerrainTraversabilityNode {
 public:
  /**
   * 构造函数：加载参数、订阅输入点云、创建两个 PointCloud2 发布器。
   */
  TerrainTraversabilityNode() : nh_(), pnh_("~"), tf_listener_(ros::Duration(10.0)) {
    pnh_.param<std::string>("input_cloud_topic", input_cloud_topic_, "/livox/lidar_filter1");
    pnh_.param<std::string>("ground_cloud_topic", ground_cloud_topic_, "/terrain/ground_cloud");
    pnh_.param<std::string>("obstacle_cloud_topic", obstacle_cloud_topic_, "/terrain/obstacle_cloud");
    pnh_.param<std::string>("robot_base_frame", robot_base_frame_, "body_foot");
    pnh_.param<double>("grid_resolution", grid_resolution_, 0.10);
    pnh_.param<double>("local_range_x", local_range_x_, 6.0);
    pnh_.param<double>("local_range_y", local_range_y_, 4.0);
    pnh_.param<double>("seed_radius", seed_radius_, 0.40);
    pnh_.param<double>("seed_radius_fallback", seed_radius_fallback_, 2.50);//这里的意思是种子半径
    pnh_.param<int>("min_points_seed_relaxed", min_points_seed_relaxed_, 1);//这里的意思是种子点数阈值
    pnh_.param<double>("max_slope_deg", max_slope_deg_, 20.0);
    pnh_.param<double>("max_step_height", max_step_height_, 0.18);
    pnh_.param<double>("obstacle_height_from_ground", obstacle_height_from_ground_, 0.12);
    // 连通地面格内：仍高于本格 min_z 的点改判为障碍（墙、座椅、桌沿等与本格地坪同柱问题）
    pnh_.param<double>("ground_cell_column_obstacle_m", ground_cell_column_obstacle_m_, 0.18);
    pnh_.param<bool>("enable_obstacle_cluster_filter", enable_obstacle_cluster_filter_, false);
    pnh_.param<double>("obstacle_cluster_tolerance", obstacle_cluster_tolerance_, 0.12);
    pnh_.param<int>("obstacle_min_cluster_size", obstacle_min_cluster_size_, 8);
    pnh_.param<int>("obstacle_max_cluster_size", obstacle_max_cluster_size_, 100000);
    pnh_.param<double>("clip_z_min", clip_z_min_, -2.0);
    pnh_.param<double>("clip_z_max", clip_z_max_, 2.5);
    pnh_.param<int>("min_points_per_cell", min_points_per_cell_, 2);

    cloud_sub_ = nh_.subscribe(input_cloud_topic_, 2, &TerrainTraversabilityNode::cloudCb, this);
    ground_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(ground_cloud_topic_, 2);
    obstacle_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(obstacle_cloud_topic_, 2);
    ROS_INFO("terrain_traversability_node started. input=%s base_frame=%s",
             input_cloud_topic_.c_str(), robot_base_frame_.c_str());
  }

 private:
  /**
   * 点云主回调：每帧完整流水线。
   * 1) ROS -> PCL；2) 变换到 robot_base_frame；3) 局部裁剪；4) 建栅格；
   * 5) 从车周 seed 做 BFS 得到「可连通地面」格集合；6) 逐点分为 ground / obstacle；7) 发布。
   */
  void cloudCb(const sensor_msgs::PointCloud2ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr in_cloud(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::fromROSMsg(*msg, *in_cloud);
    pcl::PointCloud<pcl::PointXYZ> tmp_clean;
    std::vector<int> nan_idx;
    pcl::removeNaNFromPointCloud(*in_cloud, tmp_clean, nan_idx);
    in_cloud->swap(tmp_clean);
    if (in_cloud->empty()) return;

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_base(new pcl::PointCloud<pcl::PointXYZ>());
    if (msg->header.frame_id != robot_base_frame_) {
      try {
        pcl_ros::transformPointCloud(robot_base_frame_, *in_cloud, *cloud_base, tf_listener_);
      } catch (const tf::TransformException& e) {
        ROS_WARN_THROTTLE(1.0, "TF transform failed (%s -> %s): %s",
                          msg->header.frame_id.c_str(), robot_base_frame_.c_str(), e.what());
        *cloud_base = *in_cloud;
      }
    } else {
      *cloud_base = *in_cloud;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr clipped(new pcl::PointCloud<pcl::PointXYZ>());
    clipCloud(*cloud_base, *clipped);//调用 clipCloud，把 6m×4m×z带外的点扔掉。减小后面的 N，加快栅格化和 BFS；
    if (clipped->empty()) return;

    std::unordered_map<int64_t, CellData> grid;
    grid.reserve(clipped->size() / 3);//这里的意思是预留空间，防止频繁扩容
    buildGrid(*clipped, grid);

    std::unordered_set<int64_t> ground_cells;
    ground_cells.reserve(grid.size() / 2);//这里的意思是预留空间，防止频繁扩容
    growConnectedGround(grid, ground_cells);

    pcl::PointCloud<pcl::PointXYZ> ground, obstacle;
    ground.reserve(clipped->size() / 3);  
    obstacle.reserve(clipped->size() / 2);
    classifyPoints(*clipped, grid, ground_cells, ground, obstacle);
    pcl::PointCloud<pcl::PointXYZ> obstacle_filtered;
    filterObstacleClusters(obstacle, obstacle_filtered);

    sensor_msgs::PointCloud2 ground_msg, obstacle_msg;
    pcl::toROSMsg(ground, ground_msg);
    pcl::toROSMsg(obstacle_filtered, obstacle_msg);
    ground_msg.header = msg->header;
    obstacle_msg.header = msg->header;
    ground_msg.header.frame_id = robot_base_frame_;
    obstacle_msg.header.frame_id = robot_base_frame_;
    // 坐标已在 robot_base_frame_；保留原始 stamp 会导致 RViz 在 Fixed Frame=map 时按旧戳查 TF 失败。
    // 使用当前 ROS 时间（sim 模式下即 /clock），与 localization 发布的 map→body 更易对齐。
    const ros::Time t_out = ros::Time::now();
    ground_msg.header.stamp = t_out;
    obstacle_msg.header.stamp = t_out;
    ground_pub_.publish(ground_msg);
    obstacle_pub_.publish(obstacle_msg);

    ROS_INFO_THROTTLE(1.0,
                      "[terrain] in=%zu clipped=%zu grid=%zu ground_cells=%zu ground_pts=%zu obstacle_raw=%zu obstacle_filtered=%zu",
                      in_cloud->size(), clipped->size(), grid.size(), ground_cells.size(), ground.size(),
                      obstacle.size(), obstacle_filtered.size());
  }

  /**
   * 在机器人基座系下做轴对齐裁剪：限制 x/y 局部范围与 z 高度带，减少计算量并聚焦局部代价地图区域。
   */
  void clipCloud(const pcl::PointCloud<pcl::PointXYZ>& in, pcl::PointCloud<pcl::PointXYZ>& out) const {
    out.clear();
    out.reserve(in.size());
    for (const auto& p : in.points) {
      if (p.x < -local_range_x_ || p.x > local_range_x_) continue;//如果点x坐标不在-6m到6m之间，则跳过
      if (p.y < -local_range_y_ || p.y > local_range_y_) continue;//如果点y坐标不在-4m到4m之间，则跳过
      if (p.z < clip_z_min_ || p.z > clip_z_max_) continue;//如果点z坐标不在-2m到2.5m之间，则跳过
      out.push_back(p);//如果点在范围内，则添加到输出点云中
    }
  }

  /**
   *把刚刚筛选出来的点云压到 2.5D 栅格：每个 (ix,iy) 更新 min_z 与点数。
   */
  void buildGrid(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                 std::unordered_map<int64_t, CellData>& grid) const {
    for (const auto& p : cloud.points) {
      int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      int iy = static_cast<int>(std::floor(p.y / grid_resolution_));
      int64_t k = makeKey(ix, iy);//将点云的x和y坐标转换为栅格索引
      auto& cell = grid[k];
      cell.min_z = std::min(cell.min_z, p.z);//更新栅格的最小z值
      ++cell.count;//更新栅格的点数
    }
  }

  /**
   * 从「车周 seed_radius 内且点数足够的格」出发 BFS/区域增长，得到与机器人脚下连通的地面格集合。
   * 邻格可连通条件：相邻 min_z 高差不超过 max_step_height，或等效坡度不超过 max_slope_deg（二者满足其一即可）。
   */
  void growConnectedGround(const std::unordered_map<int64_t, CellData>& grid,
                           std::unordered_set<int64_t>& ground_cells) const {
    std::queue<std::pair<int, int>> q;//队列，用于存储待处理的栅格
    const double max_slope_rad = max_slope_deg_ * M_PI / 180.0;//将最大坡度转换为弧度

    for (const auto& kv : grid) {
      int ix = static_cast<int>(kv.first >> 32);//将栅格索引转换为x坐标
      int iy = static_cast<int>(static_cast<int32_t>(kv.first & 0xffffffff));//将栅格索引转换为y坐标
      const double cx = (ix + 0.5) * grid_resolution_;//将x坐标转换为栅格中心x坐标
      const double cy = (iy + 0.5) * grid_resolution_;//将y坐标转换为栅格中心y坐标
      if (std::hypot(cx, cy) <= seed_radius_ && kv.second.count >= min_points_per_cell_) {
        ground_cells.insert(kv.first);//将栅格索引添加到地面格集合中
        q.emplace(ix, iy);//将栅格索引添加到队列中
      }
    }

    // Livox 等斜俯视雷达在车身正下方常有盲区，近原点格可能 count 不足，导致上面无种子。
    // 回退：在更大半径内用更宽松的点数阈值补种子，否则 ground_cells 恒为空。
    if (q.empty()) {
      for (const auto& kv : grid) {
        int ix = static_cast<int>(kv.first >> 32);//将栅格索引转换为x坐标
        int iy = static_cast<int>(static_cast<int32_t>(kv.first & 0xffffffff));//将栅格索引转换为y坐标
        const double cx = (ix + 0.5) * grid_resolution_;//将x坐标转换为栅格中心x坐标
        const double cy = (iy + 0.5) * grid_resolution_;//将y坐标转换为栅格中心y坐标
        if (std::hypot(cx, cy) <= seed_radius_fallback_ &&  
            kv.second.count >= min_points_seed_relaxed_) {
          ground_cells.insert(kv.first);//这里的意思是将栅格索引添加到地面格集合中
          q.emplace(ix, iy);
        }
      }
      if (!q.empty()) {
        ROS_WARN_THROTTLE(5.0,
                          "[terrain] no seeds within seed_radius=%.2f m; using fallback "
                          "seed_radius_fallback=%.2f m, min_points_seed_relaxed=%d",
                          seed_radius_, seed_radius_fallback_, min_points_seed_relaxed_);
      }
    }

    const int dirs[8][2] = {{1,0},{-1,0},{0,1},{0,-1},{1,1},{1,-1},{-1,1},{-1,-1}};//8个方向
    while (!q.empty()) {
      auto cur = q.front();//获取队列的第一个元素
      q.pop();
      int64_t cur_k = makeKey(cur.first, cur.second);//将x和y坐标转换为栅格索引
      auto cur_it = grid.find(cur_k);//查找栅格索引
      if (cur_it == grid.end()) continue;
      const float cur_z = cur_it->second.min_z;

      for (const auto& d : dirs) {
        int nx = cur.first + d[0];//获取当前栅格的x坐标
        int ny = cur.second + d[1];//获取当前栅格的y坐标
        int64_t nk = makeKey(nx, ny);//将x和y坐标转换为栅格索引
        if (ground_cells.count(nk)) continue;
        auto n_it = grid.find(nk);
        if (n_it == grid.end() || n_it->second.count < min_points_per_cell_) continue;//如果栅格索引不存在或者栅格的点数小于最小点数阈值，则跳过

        const double dz = std::fabs(static_cast<double>(n_it->second.min_z - cur_z));//计算当前栅格和相邻栅格的z差值
        const double dist = std::hypot(static_cast<double>(d[0]), static_cast<double>(d[1])) * grid_resolution_;//计算当前栅格和相邻栅格的距离
        const double slope = std::atan2(dz, std::max(1e-3, dist));//计算当前栅格和相邻栅格的坡度
        const bool traversable = (dz <= max_step_height_) || (slope <= max_slope_rad);//如果z差值小于最大步高或者坡度小于最大坡度，则认为当前栅格是可连通的
        //如果当前栅格是可连通的，则将栅格索引添加到地面格集合中，并添加到队列中
        //「两格之间若高差 ≤ 18 cm 或者 坡度 ≤ 20°，就认为脚下可以从这一格走到那一格。」
        if (!traversable) continue;//如果当前栅格是不可连通的，则跳过

        ground_cells.insert(nk);
        q.emplace(nx, ny);
      }
    }
  }

  /**
   * 按点所在栅格是否在 ground_cells 内划分：
   * - 在连通地面域内：默认同柱高于 min_z 超过 ground_cell_column_obstacle_m 的仍判为 obstacle；
   * - 否则若该点相对本格 min_z 高出 obstacle_height_from_ground -> obstacle。
   */
  void classifyPoints(const pcl::PointCloud<pcl::PointXYZ>& cloud,
                      const std::unordered_map<int64_t, CellData>& grid,
                      const std::unordered_set<int64_t>& ground_cells,
                      pcl::PointCloud<pcl::PointXYZ>& ground,
                      pcl::PointCloud<pcl::PointXYZ>& obstacle) const {
    for (const auto& p : cloud.points) {
      const int ix = static_cast<int>(std::floor(p.x / grid_resolution_));
      const int iy = static_cast<int>(std::floor(p.y / grid_resolution_));
      const int64_t k = makeKey(ix, iy);
      const auto cell_it = grid.find(k);
      if (cell_it == grid.end()) continue;

      const float dz_cell = p.z - cell_it->second.min_z;

      if (ground_cells.count(k)) {
        if (ground_cell_column_obstacle_m_ > 1e-9 && static_cast<double>(dz_cell) >= ground_cell_column_obstacle_m_) {
          obstacle.push_back(p);
        } else {
          ground.push_back(p);
        }
      } else {
        if (dz_cell >= obstacle_height_from_ground_) {
          obstacle.push_back(p);
        }
      }
    }
  }

  /**
   * 对 obstacle 点云做欧式聚类，滤掉过小离散簇，抑制“稀碎小点”误检。
   */
  void filterObstacleClusters(const pcl::PointCloud<pcl::PointXYZ>& in,
                              pcl::PointCloud<pcl::PointXYZ>& out) const {
    out.clear();
    if (in.empty()) return;
    if (!enable_obstacle_cluster_filter_) {
      out = in;
      return;
    }
    if (obstacle_min_cluster_size_ <= 1) {
      out = in;
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>(in));
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
    tree->setInputCloud(cloud);

    pcl::EuclideanClusterExtraction<pcl::PointXYZ> ec;
    ec.setClusterTolerance(obstacle_cluster_tolerance_);
    ec.setMinClusterSize(obstacle_min_cluster_size_);
    ec.setMaxClusterSize(std::max(obstacle_min_cluster_size_, obstacle_max_cluster_size_));
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    ec.extract(cluster_indices);
    if (cluster_indices.empty()) return;

    out.reserve(in.size());
    for (const auto& indices : cluster_indices) {
      for (int idx : indices.indices) {
        out.push_back(cloud->points[static_cast<size_t>(idx)]);
      }
    }
  }

 private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  ros::Subscriber cloud_sub_;
  ros::Publisher ground_pub_;
  ros::Publisher obstacle_pub_;
  tf::TransformListener tf_listener_;

  std::string input_cloud_topic_;
  std::string ground_cloud_topic_;
  std::string obstacle_cloud_topic_;
  std::string robot_base_frame_;
  double grid_resolution_;
  double local_range_x_;
  double local_range_y_;
  double seed_radius_;
  double seed_radius_fallback_;
  int min_points_seed_relaxed_;
  double max_slope_deg_;
  double max_step_height_;
  double obstacle_height_from_ground_;
  double ground_cell_column_obstacle_m_;
  bool enable_obstacle_cluster_filter_;
  double obstacle_cluster_tolerance_;
  int obstacle_min_cluster_size_;
  int obstacle_max_cluster_size_;
  double clip_z_min_;
  double clip_z_max_;
  int min_points_per_cell_;
};

/** 程序入口。 */
int main(int argc, char** argv) {
  ros::init(argc, argv, "terrain_traversability_node");
  TerrainTraversabilityNode node;
  ros::spin();
  return 0;
}

