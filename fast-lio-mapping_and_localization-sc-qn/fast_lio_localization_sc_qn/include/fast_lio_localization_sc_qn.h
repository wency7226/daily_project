#ifndef FAST_LIO_LOCALIZATION_SC_QN_MAIN_H
#define FAST_LIO_LOCALIZATION_SC_QN_MAIN_H

///// common headers
#include <ctime>
#include <cmath>
#include <chrono> //time check
#include <vector>
#include <mutex>
#include <string>
#include <memory>
#include <utility> // pair, make_pair
///// ROS
#include <ros/ros.h>
#include <rosbag/bag.h>               // load map
#include <rosbag/view.h>              // load map
#include <tf/LinearMath/Quaternion.h> // to Quaternion_to_euler
#include <tf/LinearMath/Matrix3x3.h>  // to Quaternion_to_euler
#include <tf/transform_datatypes.h>   // createQuaternionFromRPY
#include <tf_conversions/tf_eigen.h>  // tf <-> eigen
#include <tf/transform_broadcaster.h> // broadcaster

#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>

#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
///// PCL
#include <pcl/point_types.h>                 //pt
#include <pcl/point_cloud.h>                 //cloud
#include <pcl/common/transforms.h>           //transformPointCloud
#include <pcl/conversions.h>                 //ros<->pcl
#include <pcl_conversions/pcl_conversions.h> //ros<->pcl
#include <pcl/filters/voxel_grid.h>          //voxelgrid
#include <pcl/filters/extract_indices.h>
#include <pcl/registration/icp.h>
///// Nano-GICP
#include <nano_gicp/point_type_nano_gicp.hpp>
#include <nano_gicp/nano_gicp.hpp>
///// Quatro
#include <quatro/quatro_module.h>
///// Eigen
#include <Eigen/Eigen> // whole Eigen library: Sparse(Linearalgebra) + Dense(Core+Geometry+LU+Cholesky+SVD+QR+Eigenvalues)
///// coded headers
#include "utilities.hpp"
#include "pose_pcd.hpp"
#include "map_matcher.h"

using namespace std::chrono;
typedef message_filters::sync_policies::ApproximateTime<nav_msgs::Odometry, sensor_msgs::PointCloud2> odom_pcd_sync_pol;



////////////////////////////////////////////////////////////////////////////////////////////////////
class FastLioLocalizationScQn
{
private:
    ///// basic params
    std::string map_frame_;
    ///// shared data - odom and pcd
    std::mutex keyframes_mutex_, vis_mutex_,pose_mutex_;
    bool is_initialized_ = false;
    int current_keyframe_idx_ = 0;
    PosePcd last_keyframe_;
    std::vector<PosePcdReduced> saved_map_from_bag_;
    Eigen::Matrix4d last_corrected_TF_ = Eigen::Matrix4d::Identity();
    ///// map match
    double keyframe_dist_thr_,temp_keyframe_dist_thr_;
    double voxel_res_;
    ///// visualize
    bool saved_map_vis_switch_ = true;
    tf::TransformBroadcaster broadcaster_;
    nav_msgs::Path raw_odom_path_, corrected_odom_path_;
    std::vector<std::pair<pcl::PointXYZ, pcl::PointXYZ>> matched_pairs_xyz_; // for vis
    pcl::PointCloud<pcl::PointXYZ> raw_odoms_, corrected_odoms_;
    pcl::PointCloud<PointType> saved_map_pcd_; // for vis
    ///// ros
    ros::NodeHandle nh_;
    ros::Publisher corrected_odom_pub_, corrected_path_pub_, odom_pub_, path_pub_;
    ros::Publisher corrected_current_pcd_pub_, realtime_pose_pub_, map_match_pub_,pubMapOdom;
    ros::Publisher saved_map_pub_;
    ros::Publisher debug_src_pub_, debug_dst_pub_, debug_coarse_aligned_pub_, debug_fine_aligned_pub_;
    ros::Subscriber sub_initialpose_ ;
    ros::Timer match_timer_;
    // odom, pcd sync subscriber
    std::shared_ptr<message_filters::Synchronizer<odom_pcd_sync_pol>> sub_odom_pcd_sync_ = nullptr;
    std::shared_ptr<message_filters::Subscriber<nav_msgs::Odometry>> sub_odom_ = nullptr;
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::PointCloud2>> sub_pcd_ = nullptr;
    ///// Map match
    std::shared_ptr<MapMatcher> map_matcher_;
    std::vector<Eigen::Vector3d>  tf_pose_vec;
    Eigen::Matrix4d transform_base_pose;

    Eigen::Matrix4d mat_odom2map_;
    std::mutex lock_mat_odom2map_;
    double failure_count_distance_thr_ = 0.5;  // 失败计数的最小位移阈值（m），避免原地抖动导致快速累积失败
    bool localization_use_double_icp_ = false; // 仅在重定位成功后的定位模式生效：true=双ICP，false=Quatro+ICP
    std::string match_failure_dir_ = "/tmp/match_failures";  // 匹配失败时保存 PCD 的目录
    bool enable_failure_pcd_save_ = true;      // 匹配失败时是否保存调试 PCD
    bool enable_failure_debug_bag_ = false;    // 匹配失败时是否额外录制调试 bag
    pcl::PointCloud<pcl::PointXYZ>::Ptr last_fail_src_cloud_;  // 上次匹配用的当前帧点云（失败时保存）
    pcl::PointCloud<pcl::PointXYZ>::Ptr last_fail_dst_cloud_;  // 上次匹配用的地图点云（失败时保存）
    bool last_fail_has_quatro_icp_ = false;  // 是否来自 Quatro+ICP 流程（有 coarse/final aligned）
    float FOV = 6.28f;        // 视场角 (rad)
    float FOV_FAR = 60.0f;   // 最大距离
    bool is_ring_lidar = true; // 环状激光雷达
    pcl::PointCloud<pcl::PointXYZ>::Ptr saved_map_pcd_xyz;
public:
    void CallbackInitialPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &initialpose);
    std::pair<Eigen::Matrix4d, double> registration_at_scale(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc_scan,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc_map,
    const Eigen::Matrix4d& initial,
    double scale,
    double scan_voxel_size,
    double map_voxel_size);
    pcl::PointCloud<pcl::PointXYZ>::Ptr crop_global_map_in_FOV(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &global_map,
    const Eigen::Matrix4d &pose_estimation,
    const Eigen::Matrix4d &cur_odom);
    explicit FastLioLocalizationScQn(const ros::NodeHandle &n_private);
    ~FastLioLocalizationScQn() {};

    //  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& input_cloud) {
    //     // 将ROS点云转换为PCL点云
    //     pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    //     pcl::fromROSMsg(*input_cloud, *cloud);

    //     // 创建过滤后的点云
    //     pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);

    //     // 使用直通滤波器过滤Z坐标
    //     pcl::PassThrough<pcl::PointXYZ> pass;
    //     pass.setInputCloud(cloud);
    //     pass.setFilterFieldName("z");
    //     pass.setFilterLimits(-0.4, 0.4);  // 关键修改点：调整滤波范围
    //     pass.filter(*filtered_cloud);

    //     // 将过滤后的点云转换回ROS消息
    //     sensor_msgs::PointCloud2 output_cloud;
    //     pcl::toROSMsg(*filtered_cloud, output_cloud);
    //     output_cloud.header = input_cloud->header;

    //     // 发布过滤后的点云
    //     pub_.publish(output_cloud);
    // }

private:
    // methods
    void updateOdomsAndPaths(const PosePcd &pose_pcd_in);
    bool checkIfKeyframe(const PosePcd &pose_pcd_in, const PosePcd &latest_pose_pcd);
    visualization_msgs::Marker getMatchMarker(const std::vector<std::pair<pcl::PointXYZ, pcl::PointXYZ>> &match_xyz_pairs);
    void loadMap(const std::string &saved_map_path);
    // cb
    void odomPcdCallback(const nav_msgs::OdometryConstPtr &odom_msg, const sensor_msgs::PointCloud2ConstPtr &pcd_msg);
    void matchingTimerFunc(const ros::TimerEvent &event);

    pcl::PointCloud<pcl::PointXYZI>::Ptr pose_cloud;
    pcl::KdTreeFLANN<pcl::PointXYZI> kdtree;
    bool first_relocation_success = false;
    bool relocate_success_flag = false;
    nav_msgs::Odometry odomAftMapped;
    ros::Publisher pub_;
   
};

#endif
