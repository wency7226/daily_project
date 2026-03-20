#include "map_matcher.h"
#include <cmath>

MapMatcher::MapMatcher(const MapMatcherConfig &config)
{
    config_ = config;
    const auto &gc = config_.gicp_config_;
    const auto &qc = config_.quatro_config_;
    ////// nano_gicp init
    nano_gicp_.setNumThreads(gc.nano_thread_number_);
    nano_gicp_.setCorrespondenceRandomness(gc.nano_correspondences_number_);
    nano_gicp_.setMaximumIterations(gc.nano_max_iter_);
    nano_gicp_.setRANSACIterations(gc.nano_ransac_max_iter_);
    nano_gicp_.setMaxCorrespondenceDistance(gc.max_corr_dist_);
    nano_gicp_.setTransformationEpsilon(gc.transformation_epsilon_);
    nano_gicp_.setEuclideanFitnessEpsilon(gc.euclidean_fitness_epsilon_);
    nano_gicp_.setRANSACOutlierRejectionThreshold(gc.ransac_outlier_rejection_threshold_);
    ////// quatro init
    quatro_handler_ = std::make_shared<quatro<PointType>>(qc.fpfh_normal_radius_,
                                                          qc.fpfh_radius_,
                                                          qc.noise_bound_,
                                                          qc.rot_gnc_factor_,
                                                          qc.rot_cost_diff_thr_,
                                                          qc.quatro_max_iter_,
                                                          qc.estimat_scale_,
                                                          qc.use_optimized_matching_,
                                                          qc.quatro_distance_threshold_,
                                                          qc.quatro_max_num_corres_);
    src_cloud_.reset(new pcl::PointCloud<PointType>);
    dst_cloud_.reset(new pcl::PointCloud<PointType>);
}

MapMatcher::~MapMatcher() {}

void MapMatcher::updateScancontext(pcl::PointCloud<PointType> cloud)
{
    sc_manager_.makeAndSaveScancontextAndKeys(cloud);
}

int MapMatcher::fetchClosestKeyframeIdx(const PosePcd &front_keyframe,
                                        const std::vector<PosePcdReduced> &saved_map)
{
    // from ScanContext, get the loop candidate
    std::pair<int, float> sc_detected_ = sc_manager_.detectLoopClosureIDGivenScan(front_keyframe.pcd_); // int: nearest node index,
                                                                                                        // float: relative yaw
    int candidate_keyframe_idx = sc_detected_.first;
    if (candidate_keyframe_idx >= 0) // if exists
    {
        // if close enough
        // if ((saved_map[candidate_keyframe_idx].pose_eig_.block<3, 1>(0, 3) - front_keyframe.pose_corrected_eig_.block<3, 1>(0, 3))
        //         .norm() < config_.scancontext_max_correspondence_distance_)
        {
            return candidate_keyframe_idx;
        }
    }
    return -1;
}

PcdPair MapMatcher::setSrcAndDstCloud(const PosePcd &query_keyframe,
                                      const std::vector<PosePcdReduced> &saved_keyframes,
                                      const int dst_idx,
                                      const int submap_range,
                                      const double voxel_res,
                                      const bool enable_quatro)
{
    pcl::PointCloud<PointType> dst_accum, src_out;
    int num_approx = saved_keyframes[dst_idx].pcd_.size() * 2 * submap_range;
    dst_accum.reserve(num_approx);

    src_out = transformPcd(query_keyframe.pcd_, query_keyframe.pose_corrected_eig_);

    if (enable_quatro)
    {
        if (config_.quatro_config_.use_submap_accum_)
        {
            // Quatro 可选地使用子图累积，提升在重复结构场景下的稳定性
            if(saved_keyframes.size() > 2 * submap_range){
                for (int i = dst_idx - submap_range; i < dst_idx + submap_range + 1; ++i)
                {
                    if (i >= 0 && i < static_cast<int>(saved_keyframes.size() - 1))
                    {
                        dst_accum += transformPcd(saved_keyframes[i].pcd_, saved_keyframes[i].pose_eig_);
                    }
                }
            }else{
                for(int i = 0; i < static_cast<int>(saved_keyframes.size()); i++){
                    if (i >= 0 && i < static_cast<int>(saved_keyframes.size() - 1))
                    {
                        dst_accum += transformPcd(saved_keyframes[i].pcd_, saved_keyframes[i].pose_eig_);
                    }
                }
            }
        }
        else
        {
            // 兼容历史行为：Quatro 仅使用候选关键帧
            dst_accum = transformPcd(saved_keyframes[dst_idx].pcd_, saved_keyframes[dst_idx].pose_eig_);
        }
    }
    else
    {
        // For ICP matching,
        // empirically scan-to-submap matching works better

        if(saved_keyframes.size() > 2 * submap_range){
            for (int i = dst_idx - submap_range; i < dst_idx + submap_range + 1; ++i)
            {
                if (i >= 0 && i < static_cast<int>(saved_keyframes.size() - 1))
                {
                    dst_accum += transformPcd(saved_keyframes[i].pcd_, saved_keyframes[i].pose_eig_);
                }
            }

        }else{

            for(int  i = 0; i < saved_keyframes.size(); i++){
                if (i >= 0 && i < static_cast<int>(saved_keyframes.size() - 1))
                {
                    dst_accum += transformPcd(saved_keyframes[i].pcd_, saved_keyframes[i].pose_eig_);
                }
            }
           
           
        }
    }
    return {*voxelizePcd(src_out, voxel_res), *voxelizePcd(dst_accum, voxel_res)};
}

RegistrationOutput MapMatcher::icpAlignment(const pcl::PointCloud<PointType> &src,
                                            const pcl::PointCloud<PointType> &dst)
{
    RegistrationOutput reg_output;
    aligned_.clear();
    // merge subkeyframes before ICP
    pcl::PointCloud<PointType>::Ptr src_cloud(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr dst_cloud(new pcl::PointCloud<PointType>());
    *src_cloud = src;
    *dst_cloud = dst;
    nano_gicp_.setInputSource(src_cloud);
    nano_gicp_.calculateSourceCovariances();
    nano_gicp_.setInputTarget(dst_cloud);
    nano_gicp_.calculateTargetCovariances();
    nano_gicp_.align(aligned_);
    valid_corr = countCorrespondences(aligned_, dst_cloud, 0.5);

    ratio = double(valid_corr) / aligned_.size();
    // std::cout << "valid correspondences: " << valid_corr << std::endl;
    // std::cout << "ratio: " << ratio << std::endl;
    // handle results
    reg_output.score_ = nano_gicp_.getFitnessScore();
    // if matchness score is lower than threshold, (lower is better)
    if (nano_gicp_.hasConverged() && reg_output.score_ < config_.gicp_config_.icp_score_thr_)
    {
        reg_output.is_valid_ = true;
        reg_output.is_converged_ = true;
        reg_output.pose_between_eig_ = nano_gicp_.getFinalTransformation().cast<double>();
    }
    reg_output.corr_ratio_ = ratio;

    if( ratio < 0.6){
        std::cout<<"valid_corr = "<<valid_corr<<" ; ratio = "<<ratio<<std::endl;
        //std::cout<<"threashold not suitable"<<std::endl;
        reg_output.is_valid_ = false;
    }

    return reg_output;
}


int MapMatcher::countCorrespondences(
        const pcl::PointCloud<PointType>& aligned,
        const pcl::PointCloud<PointType>::Ptr& target,
        double max_dist)
{
    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(target);

    int valid_corr = 0;

    for (const auto& p : aligned)
    {
        std::vector<int> idx(1);
        std::vector<float> dist(1);

        if (kdtree.nearestKSearch(p, 1, idx, dist) > 0)
        {
            if (dist[0] < max_dist * max_dist)
            {
                valid_corr++;
            }
        }
    }

    return valid_corr;
}

RegistrationOutput MapMatcher::coarseToFineAlignment(const pcl::PointCloud<PointType> &src,
                                                     const pcl::PointCloud<PointType> &dst,
                                                     bool use_twice_verify,
                                                     const Eigen::Matrix4d* cur_pose_in_map)
{
    RegistrationOutput reg_output;
    coarse_aligned_.clear();

    reg_output.pose_between_eig_ = (quatro_handler_->align(src, dst, reg_output.is_converged_));
    if (!reg_output.is_converged_)
    {
        return reg_output;
    }
    else // if valid,
    {
        // coarse align with the result of Quatro
        coarse_aligned_ = transformPcd(src, reg_output.pose_between_eig_);
        const auto &fine_output = icpAlignment(coarse_aligned_, dst);
        const auto quatro_tf_ = reg_output.pose_between_eig_;
        reg_output = fine_output;
        reg_output.pose_between_eig_ = fine_output.pose_between_eig_ * quatro_tf_;
        // 二次验证：区分偏移来源（Quatro 初值 vs ICP 二次修正）
        reg_output.quatro_drift_ = quatro_tf_.block<3,1>(0,3).norm();
        reg_output.icp_refine_drift_ = fine_output.pose_between_eig_.block<3,1>(0,3).norm();
        reg_output.final_drift_ = reg_output.pose_between_eig_.block<3,1>(0,3).norm();
        reg_output.icp_refine_drift_xy_ = fine_output.pose_between_eig_.block<2,1>(0,3).norm();
        reg_output.final_drift_xy_ = reg_output.pose_between_eig_.block<2,1>(0,3).norm();
        const double second_matches_drift = reg_output.icp_refine_drift_;
        const double second_matches_drift_xy = reg_output.icp_refine_drift_xy_;
        reg_output.suspect_quatro_bias_ =
            (reg_output.quatro_drift_ > 0.5) &&                       // Quatro 给了较大初值偏移
            (reg_output.icp_refine_drift_ > 0.3) &&                   // ICP 需要较大修正
            (reg_output.icp_refine_drift_ > 0.5 * reg_output.quatro_drift_) && // ICP 修正量占 Quatro 偏移比例高
            (reg_output.corr_ratio_ < 0.75);                          // 同时匹配比例不高，说明粗配准可能不稳

        // std::cout << "[verify] quatro_drift=" << reg_output.quatro_drift_
        //           << " icp_refine_drift=" << reg_output.icp_refine_drift_
        //           << " icp_refine_drift_xy=" << reg_output.icp_refine_drift_xy_
        //           << " final_drift=" << reg_output.final_drift_
        //           << " final_drift_xy=" << reg_output.final_drift_xy_
        //           << " corr_ratio=" << reg_output.corr_ratio_
        //           << " suspect_quatro_bias=" << reg_output.suspect_quatro_bias_
        //           <<" reg_output.is_valid_ = "<<reg_output.is_valid_
        //           <<" points size = "<<src.size()
        //           << std::endl;
        // std::cout<<" quatro_tf_.block<3,1>(0,3) = "<< (quatro_tf_.block<3,1>(0,3)).transpose()<<std::endl;
        // std::cout<<"  fine_output.pose_between_eig_.block<3,1>(0,3) = "<< ( fine_output.pose_between_eig_.block<3,1>(0,3)).transpose()<<std::endl;
        // std::cout<<"  reg_output.pose_between_eig_.block<3,1>(0,3) = "<< ( reg_output.pose_between_eig_.block<3,1>(0,3)).transpose()<<std::endl;

        // 输出当前帧在 map 下的位姿（以及这次更新带来的各轴变化）
        if (cur_pose_in_map != nullptr) {
            reg_output.cur_map_t_ = cur_pose_in_map->block<3,1>(0,3);
            reg_output.new_map_t_ = (reg_output.pose_between_eig_ * (*cur_pose_in_map)).block<3,1>(0,3);
            reg_output.delta_map_t_ = reg_output.new_map_t_ - reg_output.cur_map_t_;

            auto yawFromT = [](const Eigen::Matrix4d& T) {
                return std::atan2(T(1,0), T(0,0));
            };
            reg_output.cur_map_yaw_ = yawFromT(*cur_pose_in_map);
            reg_output.new_map_yaw_ = yawFromT(reg_output.pose_between_eig_ * (*cur_pose_in_map));
            double dyaw = reg_output.new_map_yaw_ - reg_output.cur_map_yaw_;
            while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
            while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
            reg_output.delta_map_yaw_ = dyaw;

            std::cout << "[pose(map)] cur_t=" << reg_output.cur_map_t_.transpose()
                      << " new_t=" << reg_output.new_map_t_.transpose()
                      << " delta_t=" << reg_output.delta_map_t_.transpose()
                      << " cur_yaw=" << reg_output.cur_map_yaw_
                      << " new_yaw=" << reg_output.new_map_yaw_
                      << " delta_yaw=" << reg_output.delta_map_yaw_
                      << std::endl;
        }


        if(use_twice_verify){
            // 用“最终位姿变化”做主判据，避免 Quatro/ICP 互相抵消时被误判；
            // 同时加入侧向约束，抑制长走廊场景横向大跳变。
            bool reject = false;
            std::string reject_reason;
            if (ratio < config_.verify_min_corr_ratio_) {
                reject = true;
                reject_reason = "corr_ratio too low";
            }
            if (!reject && second_matches_drift_xy > config_.verify_max_icp_refine_drift_) {
                reject = true;
                reject_reason = "icp_refine_drift_xy too large (hard gate)";
            }
            if (!reject && reg_output.final_drift_xy_ > config_.verify_max_final_drift_) {
                reject = true;
                reject_reason = "final_drift_xy too large";
            }
            if (!reject && cur_pose_in_map != nullptr) {
                const double yaw = reg_output.cur_map_yaw_;
                const double dx = reg_output.delta_map_t_.x();
                const double dy = reg_output.delta_map_t_.y();
                // 在当前朝向下分解前向/侧向位移
                const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
                if (std::fabs(lateral) > config_.verify_max_lateral_jump_) {
                    reject = true;
                    reject_reason = "lateral jump too large";
                }
                if (!reject && std::fabs(reg_output.delta_map_yaw_) > config_.verify_max_yaw_jump_) {
                    reject = true;
                    reject_reason = "yaw jump too large";
                }
            }

            if (reject) {
                std::cout << "threashold not suitable" << std::endl;
                std::cout << "second_matches_drift = " << second_matches_drift
                          << " ; second_matches_drift_xy = " << second_matches_drift_xy
                          << " ; final_drift = " << reg_output.final_drift_
                          << " ; final_drift_xy = " << reg_output.final_drift_xy_
                          << " ; corr_ratio = " << ratio
                          << " ; reg_output.score = " << reg_output.score_
                          << " ; reason = " << reject_reason << std::endl;
                if (reg_output.suspect_quatro_bias_) {
                    std::cout<<"[verify] reject reason: Quatro coarse init likely biased; ICP refinement too large."<<std::endl;
                }
                reg_output.is_valid_ = false;
            }
        }
        
    }
    return reg_output;
}

RegistrationOutput MapMatcher::doubleIcpAlignment(const pcl::PointCloud<PointType> &src,
                                                  const pcl::PointCloud<PointType> &dst,
                                                  bool use_twice_verify,
                                                  const Eigen::Matrix4d* cur_pose_in_map)
{
    RegistrationOutput reg_output;
    coarse_aligned_.clear();
    aligned_.clear();

    // 第一次 ICP（粗）
    const auto first_output = icpAlignment(src, dst);
    if (!first_output.is_converged_) {
        return first_output;
    }
    const Eigen::Matrix4d first_tf = first_output.pose_between_eig_;
    coarse_aligned_ = aligned_;

    // 第二次 ICP（精）
    const auto second_output = icpAlignment(coarse_aligned_, dst);
    if (!second_output.is_converged_) {
        return second_output;
    }
    // static double nrom_max = 0;
    // if((second_output.pose_between_eig_.block<3,1>(0,3)).norm() > nrom_max){
    //     nrom_max = (second_output.pose_between_eig_.block<3,1>(0,3)).norm();
    // }
    // std::cout<<"second_output.pose_between_eig_ = "<<(second_output.pose_between_eig_.block<3,1>(0,3)).norm()<<std::endl<<" ; norm_max = "<<nrom_max<<std::endl;
    reg_output = second_output;
    reg_output.pose_between_eig_ = second_output.pose_between_eig_ * first_tf;
    reg_output.quatro_drift_ = 0.0;
    reg_output.icp_refine_drift_ = second_output.pose_between_eig_.block<3,1>(0,3).norm();
    reg_output.final_drift_ = reg_output.pose_between_eig_.block<3,1>(0,3).norm();
    reg_output.icp_refine_drift_xy_ = second_output.pose_between_eig_.block<2,1>(0,3).norm();
    reg_output.final_drift_xy_ = reg_output.pose_between_eig_.block<2,1>(0,3).norm();
    reg_output.suspect_quatro_bias_ = false;

    const double second_matches_drift = reg_output.icp_refine_drift_;
    const double second_matches_drift_xy = reg_output.icp_refine_drift_xy_;

    if (cur_pose_in_map != nullptr) {
        reg_output.cur_map_t_ = cur_pose_in_map->block<3,1>(0,3);
        reg_output.new_map_t_ = (reg_output.pose_between_eig_ * (*cur_pose_in_map)).block<3,1>(0,3);
        reg_output.delta_map_t_ = reg_output.new_map_t_ - reg_output.cur_map_t_;

        auto yawFromT = [](const Eigen::Matrix4d& T) {
            return std::atan2(T(1,0), T(0,0));
        };
        reg_output.cur_map_yaw_ = yawFromT(*cur_pose_in_map);
        reg_output.new_map_yaw_ = yawFromT(reg_output.pose_between_eig_ * (*cur_pose_in_map));
        double dyaw = reg_output.new_map_yaw_ - reg_output.cur_map_yaw_;
        while (dyaw > M_PI) dyaw -= 2.0 * M_PI;
        while (dyaw < -M_PI) dyaw += 2.0 * M_PI;
        reg_output.delta_map_yaw_ = dyaw;
    }

    if(use_twice_verify){
        bool reject = false;
        std::string reject_reason;
        if (ratio < config_.verify_min_corr_ratio_) {
            reject = true;
            reject_reason = "corr_ratio too low";
        }
        if (!reject && second_matches_drift > config_.verify_max_second_icp_drift_) {
            reject = true;
            reject_reason = "second_icp_drift too large";
        }
        if (!reject && second_matches_drift_xy > config_.verify_max_icp_refine_drift_) {
            reject = true;
            reject_reason = "icp_refine_drift_xy too large (hard gate)";
        }
        if (!reject && reg_output.final_drift_xy_ > config_.verify_max_final_drift_) {
            reject = true;
            reject_reason = "final_drift_xy too large";
        }
        if (!reject && cur_pose_in_map != nullptr) {
            const double yaw = reg_output.cur_map_yaw_;
            const double dx = reg_output.delta_map_t_.x();
            const double dy = reg_output.delta_map_t_.y();
            const double lateral = -std::sin(yaw) * dx + std::cos(yaw) * dy;
            if (std::fabs(lateral) > config_.verify_max_lateral_jump_) {
                reject = true;
                reject_reason = "lateral jump too large";
            }
            if (!reject && std::fabs(reg_output.delta_map_yaw_) > config_.verify_max_yaw_jump_) {
                reject = true;
                reject_reason = "yaw jump too large";
            }
        }

        if (reject) {
            std::cout << "threashold not suitable" << std::endl;
            std::cout << "second_matches_drift = " << second_matches_drift
                      << " ; second_matches_drift_xy = " << second_matches_drift_xy
                      << " ; final_drift = " << reg_output.final_drift_
                      << " ; final_drift_xy = " << reg_output.final_drift_xy_
                      << " ; corr_ratio = " << ratio
                      << " ; reg_output.score = " << reg_output.score_
                      << " ; reason = " << reject_reason << std::endl;
            reg_output.is_valid_ = false;
        }
    }

    std::cout << "[verify][double_icp] icp1_t=" << first_tf.block<3,1>(0,3).transpose()
              << " icp2_t=" << second_output.pose_between_eig_.block<3,1>(0,3).transpose()
              << " final_t=" << reg_output.pose_between_eig_.block<3,1>(0,3).transpose()
              << " corr_ratio=" << reg_output.corr_ratio_
              << " valid=" << reg_output.is_valid_ << std::endl;
    return reg_output;
}

RegistrationOutput MapMatcher::performMapMatcher(const PosePcd &query_keyframe,
                                                 const std::vector<PosePcdReduced> &saved_keyframes,
                                                 const int closest_keyframe_idx,
                                                 bool use_twice_verify )
{
    RegistrationOutput reg_output;
    closest_keyframe_idx_ = closest_keyframe_idx;
    if (closest_keyframe_idx_ >= 0)
    {
        // Quatro + NANO-GICP to check loop (from front_keyframe to closest
        // keyframe's neighbor)
        const auto &[src_cloud, dst_cloud] = setSrcAndDstCloud(query_keyframe,
                                                               saved_keyframes,
                                                               closest_keyframe_idx_,
                                                               config_.num_submap_keyframes_,
                                                               config_.voxel_res_,
                                                               config_.enable_quatro_);
        // Only for visualization
        *src_cloud_ = src_cloud;
        *dst_cloud_ = dst_cloud;

        if (config_.enable_quatro_)
        {
            std::cout << "\033[1;35mExecute coarse-to-fine alignment: "
                      << src_cloud.size() << " vs " << dst_cloud.size() << "\033[0m\n";
            return coarseToFineAlignment(src_cloud, dst_cloud, use_twice_verify, &query_keyframe.pose_corrected_eig_);
        }
        else
        {
            std::cout << "\033[1;35mExecute GICP: " << src_cloud.size() << " vs "
                      << dst_cloud.size() << "\033[0m\n";
            return icpAlignment(src_cloud, dst_cloud);
        }
    }
    else
    {
        return reg_output; // dummy output whose `is_valid` is false
    }
}

pcl::PointCloud<PointType> MapMatcher::getSourceCloud()
{
    return *src_cloud_;
}

pcl::PointCloud<PointType> MapMatcher::getTargetCloud()
{
    return *dst_cloud_;
}

pcl::PointCloud<PointType> MapMatcher::getCoarseAlignedCloud()
{
    return coarse_aligned_;
}

// NOTE(hlim): To cover ICP-only mode, I just set `Final`, not `Fine`
pcl::PointCloud<PointType> MapMatcher::getFinalAlignedCloud()
{
    return aligned_;
}

int MapMatcher::getClosestKeyframeidx()
{
    return closest_keyframe_idx_;
}