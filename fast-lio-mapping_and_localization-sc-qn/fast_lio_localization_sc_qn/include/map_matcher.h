#ifndef FAST_LIO_LOCALIZATION_SC_QN_MAP_MATCHER_H
#define FAST_LIO_LOCALIZATION_SC_QN_MAP_MATCHER_H

///// C++ common headers
#include <tuple>
#include <vector>
#include <memory>
#include <limits>
#include <iostream>
///// PCL
#include <pcl/point_types.h> //pt
#include <pcl/point_cloud.h> //cloud
///// Eigen
#include <Eigen/Eigen>
///// Nano-GICP
#include <nano_gicp/point_type_nano_gicp.hpp>
#include <nano_gicp/nano_gicp.hpp>
///// Quatro
#include <quatro/quatro_module.h>
///// ScanContext
#include <Scancontext.h>
///// coded headers
#include "pose_pcd.hpp"
#include "utilities.hpp"
using PcdPair = std::tuple<pcl::PointCloud<PointType>, pcl::PointCloud<PointType>>;

struct NanoGICPConfig
{
    int nano_thread_number_ = 0;
    int nano_correspondences_number_ = 15;
    int nano_max_iter_ = 32;
    int nano_ransac_max_iter_ = 5;
    double max_corr_dist_ = 2.0;
    double icp_score_thr_ = 10.0;
    double transformation_epsilon_ = 0.01;
    double euclidean_fitness_epsilon_ = 0.01;
    double ransac_outlier_rejection_threshold_ = 1.0;
};

struct QuatroConfig
{
    bool use_optimized_matching_ = true;
    bool use_submap_accum_ = false; // true: Quatro 目标地图使用子图累积；false: 仅使用单关键帧
    bool estimat_scale_ = false;
    int quatro_max_num_corres_ = 350;
    int quatro_max_iter_ = 50;
    double quatro_distance_threshold_ = 30.0;
    double fpfh_normal_radius_ = 0.60; // It should be 2.5 - 3.0 * `voxel_res`
    double fpfh_radius_ = 0.90;        // It should be 5.0 * `voxel_res`
    double noise_bound_ = 0.30;
    double rot_gnc_factor_ = 1.40;
    double rot_cost_diff_thr_ = 0.0001;
};

struct MapMatcherConfig
{
    bool use_location_rviz = false;
    bool enable_quatro_ = true;
    int num_submap_keyframes_ = 10;
    double voxel_res_ = 0.1;
    double scancontext_max_correspondence_distance_;
    // 二次验证门限（用于减少误判和抑制长走廊大跳变）
    double verify_min_corr_ratio_ = 0.60;
    double verify_max_icp_refine_drift_ = 0.80; // m, 仅做硬拒绝
    double verify_max_second_icp_drift_ = 0.10; // m, 双ICP模式下第二次ICP最大允许位移
    double verify_max_final_drift_ = 0.25;      // m, 以最终变换为主门限
    double verify_max_lateral_jump_ = 0.12;     // m, 走廊场景横向约束
    double verify_max_yaw_jump_ = 0.08;         // rad, 约 4.6 deg
    NanoGICPConfig gicp_config_;
    QuatroConfig quatro_config_;
};

struct RegistrationOutput
{
    bool is_valid_ = false;
    bool is_converged_ = false;
    double score_ = std::numeric_limits<double>::max();
    Eigen::Matrix4d pose_between_eig_ = Eigen::Matrix4d::Identity();
    // 二次验证诊断字段
    double quatro_drift_ = 0.0;          // Quatro 粗配准平移量 (m)
    double icp_refine_drift_ = 0.0;      // ICP 在 Quatro 初值基础上的二次修正平移量 (m)
    double final_drift_ = 0.0;           // 最终变换平移量 (m)
    double icp_refine_drift_xy_ = 0.0;   // ICP 二次修正在 XY 平面上的位移量 (m)
    double final_drift_xy_ = 0.0;        // 最终变换在 XY 平面上的位移量 (m)
    double corr_ratio_ = 0.0;            // ICP 匹配比例
    bool suspect_quatro_bias_ = false;   // true 表示偏移更可能来自 Quatro 初值偏差
    // 当前帧位姿诊断（map 坐标系下）
    Eigen::Vector3d cur_map_t_ = Eigen::Vector3d::Zero();     // 当前估计位姿平移
    Eigen::Vector3d new_map_t_ = Eigen::Vector3d::Zero();     // 更新后的位姿平移
    Eigen::Vector3d delta_map_t_ = Eigen::Vector3d::Zero();   // 这次更新导致的位移
    double cur_map_yaw_ = 0.0;
    double new_map_yaw_ = 0.0;
    double delta_map_yaw_ = 0.0;
};

class MapMatcher
{
private:
    SCManager sc_manager_;
    nano_gicp::NanoGICP<PointType, PointType> nano_gicp_;
    std::shared_ptr<quatro<PointType>> quatro_handler_ = nullptr;
    int closest_keyframe_idx_ = -1;
    pcl::PointCloud<PointType>::Ptr src_cloud_;
    pcl::PointCloud<PointType>::Ptr dst_cloud_;
    pcl::PointCloud<PointType> coarse_aligned_;
    pcl::PointCloud<PointType> aligned_;
    

public:
    explicit MapMatcher(const MapMatcherConfig &config);
    ~MapMatcher();
    void updateScancontext(pcl::PointCloud<PointType> cloud);
    int fetchClosestKeyframeIdx(const PosePcd &front_keyframe,
                                const std::vector<PosePcdReduced> &saved_map);
    PcdPair setSrcAndDstCloud(const PosePcd &query_keyframe,
                              const std::vector<PosePcdReduced> &saved_keyframes,
                              const int dst_idx,
                              const int submap_range,
                              const double voxel_res,
                              const bool enable_quatro);
    RegistrationOutput icpAlignment(const pcl::PointCloud<PointType> &src,
                                    const pcl::PointCloud<PointType> &dst);
    RegistrationOutput coarseToFineAlignment(const pcl::PointCloud<PointType> &src,
                                             const pcl::PointCloud<PointType> &dst,
                                             bool use_twice_verify,
                                             const Eigen::Matrix4d* cur_pose_in_map = nullptr);
    RegistrationOutput doubleIcpAlignment(const pcl::PointCloud<PointType> &src,
                                          const pcl::PointCloud<PointType> &dst,
                                          bool use_twice_verify,
                                          const Eigen::Matrix4d* cur_pose_in_map = nullptr);
    RegistrationOutput performMapMatcher(const PosePcd &query_keyframe,
                                         const std::vector<PosePcdReduced> &saved_keyframes,
                                         const int closest_keyframe_idx,
                                         bool use_twice_verify);
    pcl::PointCloud<PointType> getSourceCloud();
    pcl::PointCloud<PointType> getTargetCloud();
    pcl::PointCloud<PointType> getCoarseAlignedCloud();
    pcl::PointCloud<PointType> getFinalAlignedCloud();
    int getClosestKeyframeidx();
    int countCorrespondences(
        const pcl::PointCloud<PointType>& aligned,
        const pcl::PointCloud<PointType>::Ptr& target,
        double max_dist);
    double ratio  = 0.0;
    int valid_corr = 0;
    MapMatcherConfig config_;
};

#endif // FAST_LIO_LOCALIZATION_SC_QN_MAP_MATCHER_H
