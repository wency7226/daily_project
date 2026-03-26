#include "fast_lio_localization_sc_qn.h"
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <filesystem>


FastLioLocalizationScQn::FastLioLocalizationScQn(const ros::NodeHandle &n_private):
    nh_(n_private)
{
    ////// ROS params
    // temp vars, only used in constructor
    std::string saved_map_path;
    double map_match_hz;
    MapMatcherConfig mm_config;
    auto &gc = mm_config.gicp_config_;
    auto &qc = mm_config.quatro_config_;
    // get params
    /* basic */
    nh_.param<std::string>("/basic/map_frame", map_frame_, "map");
    nh_.param<std::string>("/basic/saved_map", saved_map_path, "/home/mason/kitti.bag");
    nh_.param<double>("/basic/map_match_hz", map_match_hz, 1.0);
    nh_.param<double>("/basic/visualize_voxel_size", voxel_res_, 1.0);
    /* keyframe */
    nh_.param<double>("/keyframe/keyframe_threshold", keyframe_dist_thr_, 1.0);
    nh_.param<int>("/keyframe/num_submap_keyframes", mm_config.num_submap_keyframes_, 5);
    /* match */
    nh_.param<double>("/match/scancontext_max_correspondence_distance",
                      mm_config.scancontext_max_correspondence_distance_,
                      100.0);
    nh_.param<double>("/match/quatro_nano_gicp_voxel_resolution", mm_config.voxel_res_, 0.3);
    nh_.param<double>("/match/verify_min_corr_ratio", mm_config.verify_min_corr_ratio_, 0.60);
    nh_.param<double>("/match/verify_max_icp_refine_drift", mm_config.verify_max_icp_refine_drift_, 0.80);
    nh_.param<double>("/match/verify_max_second_icp_drift", mm_config.verify_max_second_icp_drift_, 0.10);
    nh_.param<double>("/match/verify_max_final_drift", mm_config.verify_max_final_drift_, 0.25);
    nh_.param<double>("/match/verify_max_lateral_jump", mm_config.verify_max_lateral_jump_, 0.12);
    nh_.param<double>("/match/verify_max_yaw_jump", mm_config.verify_max_yaw_jump_, 0.08);
    /* nano */
    nh_.param<int>("/nano_gicp/thread_number", gc.nano_thread_number_, 0);
    nh_.param<double>("/nano_gicp/icp_score_threshold", gc.icp_score_thr_, 10.0);
    nh_.param<int>("/nano_gicp/correspondences_number", gc.nano_correspondences_number_, 15);
    nh_.param<double>("/nano_gicp/max_correspondence_distance", gc.max_corr_dist_, 0.01);
    nh_.param<int>("/nano_gicp/max_iter", gc.nano_max_iter_, 32);
    nh_.param<double>("/nano_gicp/transformation_epsilon", gc.transformation_epsilon_, 0.01);
    nh_.param<double>("/nano_gicp/euclidean_fitness_epsilon", gc.euclidean_fitness_epsilon_, 0.01);
    nh_.param<int>("/nano_gicp/ransac/max_iter", gc.nano_ransac_max_iter_, 5);
    nh_.param<double>("/nano_gicp/ransac/outlier_rejection_threshold", gc.ransac_outlier_rejection_threshold_, 1.0);
    /* quatro */
    nh_.param<bool>("/quatro/enable", mm_config.enable_quatro_, false);
    nh_.param<bool>("/quatro/optimize_matching", qc.use_optimized_matching_, true);
    nh_.param<bool>("/quatro/use_submap_accum", qc.use_submap_accum_, false);
    nh_.param<double>("/quatro/distance_threshold", qc.quatro_distance_threshold_, 30.0);
    nh_.param<int>("/quatro/max_correspondences", qc.quatro_max_num_corres_, 350);
    nh_.param<double>("/quatro/fpfh_normal_radius", qc.fpfh_normal_radius_, 0.6);
    nh_.param<double>("/quatro/fpfh_radius", qc.fpfh_radius_, 0.9);
    nh_.param<bool>("/quatro/estimating_scale", qc.estimat_scale_, false);
    nh_.param<double>("/quatro/noise_bound", qc.noise_bound_, 0.3);
    nh_.param<double>("/quatro/rotation/gnc_factor", qc.rot_gnc_factor_, 1.4);
    nh_.param<double>("/quatro/rotation/rot_cost_diff_threshold", qc.rot_cost_diff_thr_, 0.0001);
    nh_.param<int>("/quatro/rotation/num_max_iter", qc.quatro_max_iter_, 50);

    nh_.param<bool>("/basic/use_location_rviz", mm_config.use_location_rviz, false);
    nh_.param<double>("/match/failure_count_distance_thr", failure_count_distance_thr_, 0.5);
    nh_.param<bool>("/match/localization_use_double_icp", localization_use_double_icp_, false);
    nh_.param<std::string>("/match/match_failure_dir", match_failure_dir_, "/tmp/match_failures");
    nh_.param<bool>("/match/enable_failure_pcd_save", enable_failure_pcd_save_, true);
    nh_.param<bool>("/match/enable_failure_debug_bag", enable_failure_debug_bag_, false);
    temp_keyframe_dist_thr_ = keyframe_dist_thr_ ;
    keyframe_dist_thr_ = 0.1;
    ////// Matching init
    map_matcher_ = std::make_shared<MapMatcher>(mm_config);
    ////// Load map
    loadMap(saved_map_path);

    ////// ROS things
    raw_odom_path_.header.frame_id = map_frame_;
    corrected_odom_path_.header.frame_id = map_frame_;
    // publishers
    odom_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/ori_odom", 10, true);
    path_pub_ = nh_.advertise<nav_msgs::Path>("/ori_path", 10, true);
    corrected_odom_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/corrected_odom", 10, true);
    corrected_path_pub_ = nh_.advertise<nav_msgs::Path>("/corrected_path", 10, true);
    corrected_current_pcd_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/corrected_current_pcd", 10, true);
    map_match_pub_ = nh_.advertise<visualization_msgs::Marker>("/map_match", 10, true);
    realtime_pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/pose_stamped", 10);
    pubMapOdom = nh_.advertise<nav_msgs::Odometry> ("/odom", 10);
    saved_map_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/saved_map", 10, true);
    debug_src_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/src", 10);
    debug_dst_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/dst", 10);
    debug_coarse_aligned_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/coarse_aligned_quatro", 10);
    debug_fine_aligned_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/fine_aligned_nano_gicp", 10);
    // subscribers
    sub_odom_ = std::make_shared<message_filters::Subscriber<nav_msgs::Odometry>>(nh_, "/Odometry", 10);
    sub_pcd_ = std::make_shared<message_filters::Subscriber<sensor_msgs::PointCloud2>>(nh_, "/cloud_registered", 10);
    sub_odom_pcd_sync_ = std::make_shared<message_filters::Synchronizer<odom_pcd_sync_pol>>(odom_pcd_sync_pol(10), *sub_odom_, *sub_pcd_);
    sub_odom_pcd_sync_->registerCallback(boost::bind(&FastLioLocalizationScQn::odomPcdCallback, this, _1, _2));
    // Timers at the end
    match_timer_ = nh_.createTimer(ros::Duration(1 / map_match_hz), &FastLioLocalizationScQn::matchingTimerFunc, this);
    if(mm_config.use_location_rviz){
        sub_initialpose_ = nh_.subscribe("/initialpose", 50, &FastLioLocalizationScQn::CallbackInitialPose, this);
    }
    
    pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/livox/lidar_filter1", 1); 
    ROS_WARN("Main class, starting node...");

     {
        std::vector<double> ext_T;

        nh_.param<std::vector<double>>("/extrinsic/T_imu_to_gravity", ext_T, std::vector<double>(16, 0.0));

        if (ext_T.size() != 16)
        {
            ROS_ERROR("Extrinsic matrix size is not 16!");
            ros::shutdown();
        }

        transform_base_pose = Eigen::Matrix4d::Zero();

        for (int i = 0; i < 16; ++i)
        {
            transform_base_pose(i / 4, i % 4) = ext_T[i];

        }

        std::cout<<transform_base_pose<<std::endl;


    }
}

void FastLioLocalizationScQn::CallbackInitialPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &initialpose){
     std::cout << "mat_odom2map_\n"<< mat_odom2map_ << std::endl;
     first_relocation_success = false;
     relocate_success_flag =false;
     last_corrected_TF_ = Eigen::Matrix4d::Identity();
     if(!first_relocation_success)
     {
         std::cout << "initpose:x y z, x y z w\n"
                  << initialpose->pose.pose.position.x << " "
                  << initialpose->pose.pose.position.y << " "
                  << initialpose->pose.pose.position.z << " "
                  << initialpose->pose.pose.orientation.x << " "
                  << initialpose->pose.pose.orientation.y << " "
                  << initialpose->pose.pose.orientation.z << " "
                  << initialpose->pose.pose.orientation.w << std::endl;
        
        Eigen::Quaterniond rotation_q;
        rotation_q.w() = initialpose->pose.pose.orientation.w;
        rotation_q.x() = initialpose->pose.pose.orientation.x;
        rotation_q.y() = initialpose->pose.pose.orientation.y;
        rotation_q.z() = initialpose->pose.pose.orientation.z;
        Eigen::Matrix4d mat_initialpose_ = Eigen::Matrix4d::Identity();
        mat_initialpose_.block<3, 3>(0, 0) = rotation_q.matrix();
        mat_initialpose_.block<3, 1>(0, 3) = Eigen::Vector3d(initialpose->pose.pose.position.x, initialpose->pose.pose.position.y, initialpose->pose.pose.position.z);
        
        mat_initialpose_ = transform_base_pose.inverse() * mat_initialpose_ * transform_base_pose;
        lock_mat_odom2map_.lock();
        mat_odom2map_ = mat_initialpose_;
        lock_mat_odom2map_.unlock();
        std::cout << "\n\n*** update mat_odom2map_ = " << std::endl;
        
     }
}

void FastLioLocalizationScQn::odomPcdCallback(const nav_msgs::OdometryConstPtr &odom_msg, const sensor_msgs::PointCloud2ConstPtr &pcd_msg)
{
    PosePcd current_frame = PosePcd(*odom_msg, *pcd_msg, current_keyframe_idx_); // to be checked if keyframe or not

    // 1. realtime pose = last TF * odom
    {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        current_frame.pose_corrected_eig_ = last_corrected_TF_ * current_frame.pose_eig_;
    }
    
    auto temp_pose_corrected_eig_ = transform_base_pose * current_frame.pose_corrected_eig_ * transform_base_pose.inverse();
    geometry_msgs::PoseStamped current_pose_stamped_ = poseEigToPoseStamped(temp_pose_corrected_eig_, map_frame_);
    
    realtime_pose_pub_.publish(current_pose_stamped_);
    
    //if(first_relocation_success)
    {
        keyframe_dist_thr_ = temp_keyframe_dist_thr_;
        Eigen::Quaterniond quat(temp_pose_corrected_eig_.block<3, 3>(0, 0));
        tf::Transform transform;
        transform.setOrigin(tf::Vector3(temp_pose_corrected_eig_(0, 3), temp_pose_corrected_eig_(1, 3), 0));
        transform.setRotation(tf::Quaternion(0, 0,quat.z(), quat.w()));

        broadcaster_.sendTransform(tf::StampedTransform(transform,
                                                    odom_msg->header.stamp,
                                                    map_frame_,
                                                    "body"));

        odomAftMapped.pose.pose.position = current_pose_stamped_.pose.position;
        odomAftMapped.pose.pose.orientation = current_pose_stamped_.pose.orientation;
        odomAftMapped.pose.pose.position.z = 0;
        odomAftMapped.pose.pose.orientation.x = 0.00;
        odomAftMapped.pose.pose.orientation.y = 0.00;
        // odomAftMapped.pose.pose.orientation.z = odom.pose.pose.orientation.z;
        // odomAftMapped.pose.pose.orientation.w = odom.pose.pose.orientation.w;
        odomAftMapped.header.stamp = odom_msg->header.stamp;
        odomAftMapped.header.frame_id = map_frame_;
        odomAftMapped.child_frame_id = "body";
        pubMapOdom.publish(odomAftMapped);


        // 创建过滤后的点云
        pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_ptr = current_frame.pcd_.makeShared();
        // change pointscloud to bodylevel frame
        Eigen::Matrix3d R_map_lidar = (transform_base_pose * current_frame.pose_corrected_eig_).block<3, 3>(0, 0);
        double yaw = atan2(R_map_lidar(1, 0), R_map_lidar(0, 0));
        Eigen::Matrix3d R_map_bodylevel = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        Eigen::Matrix4d T_bodylevel_lidar = Eigen::Matrix4d::Identity();
        T_bodylevel_lidar.block<3, 3>(0, 0) = R_map_bodylevel.transpose() * R_map_lidar;
        auto msg = pclToPclRos(transformPcd(*cloud_ptr, T_bodylevel_lidar), "body");
        msg.header.stamp = odom_msg->header.stamp;
        msg.header.frame_id ="body";
        pub_.publish(msg);
    }
    
    // pub current scan in corrected pose frame
    corrected_current_pcd_pub_.publish(pclToPclRos(transformPcd(current_frame.pcd_, transform_base_pose * current_frame.pose_corrected_eig_), map_frame_));

    if (!is_initialized_) //// init only once
    {
        // 1. save first keyframe
        {
            std::lock_guard<std::mutex> lock(keyframes_mutex_);
            last_keyframe_ = current_frame;
        }
        current_keyframe_idx_++;
        //// 2. vis
        // {
        //     std::lock_guard<std::mutex> lock(vis_mutex_);
        //     updateOdomsAndPaths(current_frame);
        // }
        is_initialized_ = true;
    }
    else
    {
        //// 1. check if keyframe
        //if (checkIfKeyframe(current_frame, last_keyframe_))
        {
            // 2. if so, save
            {
                std::lock_guard<std::mutex> lock(keyframes_mutex_);
                last_keyframe_ = current_frame;
            }
            current_keyframe_idx_++;
            //// 3. vis
            // {
            //     std::lock_guard<std::mutex> lock(vis_mutex_);
            //     updateOdomsAndPaths(current_frame);
            // }
        }
    }
    return;
}

void FastLioLocalizationScQn::matchingTimerFunc(const ros::TimerEvent &event)
{
    if (!is_initialized_)
    {
        return;
    }
	
    //// 1. copy not processed keyframes
    high_resolution_clock::time_point t1_ = high_resolution_clock::now();
    PosePcd last_keyframe_copy;
    {
        std::lock_guard<std::mutex> lock(keyframes_mutex_);
        last_keyframe_copy = last_keyframe_;
        last_keyframe_.processed_ = true;
    }
    if (last_keyframe_copy.idx_ == 0 || last_keyframe_copy.processed_)
    {
        return; // already processed or initial keyframe
    }

    static int count_failure = 0;
    const bool need_failure_cloud_cache = (enable_failure_pcd_save_ || enable_failure_debug_bag_);
    RegistrationOutput reg_output;
    if(!first_relocation_success){

        if(!map_matcher_->config_.use_location_rviz){
                //// 2. detect match and calculate TF
        // from last_keyframe_copy keyframe to map (saved keyframes) in threshold radius, get the closest keyframe
            int closest_keyframe_idx = map_matcher_->fetchClosestKeyframeIdx(last_keyframe_copy, saved_map_from_bag_);
            if (closest_keyframe_idx < 0)
            {
                return; // if no matched candidate
            }
            // Quatro + NANO-GICP to check match (from current_keyframe to closest keyframe in saved map)
            reg_output = map_matcher_->performMapMatcher(last_keyframe_copy,
                                                        saved_map_from_bag_,
                                                    closest_keyframe_idx,false);
            if (need_failure_cloud_cache) {
                last_fail_src_cloud_ = convertXYZIToXYZ(map_matcher_->getSourceCloud());
                last_fail_dst_cloud_ = convertXYZIToXYZ(map_matcher_->getTargetCloud());
                last_fail_has_quatro_icp_ = map_matcher_->config_.enable_quatro_;
            }
        }else{
            Eigen::Matrix4d temp_pose = Eigen::Matrix4d::Identity();
            {
                lock_mat_odom2map_.lock();
                temp_pose = mat_odom2map_ ;
                lock_mat_odom2map_.unlock();
            }
         
            pcl::PointCloud<pcl::PointXYZ>::Ptr local_map = crop_global_map_in_FOV(saved_map_pcd_xyz,temp_pose,last_keyframe_copy.pose_eig_);
            std::cout<<"local_map->size() = "<<local_map->size()<<std::endl;
            if (need_failure_cloud_cache) {
                last_fail_src_cloud_ = convertXYZIToXYZ(last_keyframe_copy.pcd_);
                last_fail_dst_cloud_ = local_map;
                last_fail_has_quatro_icp_ = false;
            }

            if(local_map->size()> 1000){
                pcl::PointCloud<pcl::PointXYZ>::Ptr base_pcd = convertXYZIToXYZ(last_keyframe_copy.pcd_);
                auto [result_transform, fitness] = registration_at_scale(base_pcd,local_map,temp_pose,4.0,0.1,0.1);
                std::cout<<"fitness = "<<fitness<<std::endl;
                if(fitness < 2){
                    auto [result_transform_1, fitness_1] = registration_at_scale(base_pcd,local_map,result_transform,1.0,0.1,0.1);
                    if(fitness_1 <  1.5){
                        reg_output.is_valid_ = true;
                        reg_output.pose_between_eig_ = result_transform_1 * last_keyframe_copy.pose_eig_.inverse();;
                    }else{
                    reg_output.is_valid_ = false;
                }
                }else{
                    reg_output.is_valid_ = false;
                }
            }else{
                reg_output.is_valid_ = false;
            }  
            
        }
        
            
    }else{
        
        pcl::PointXYZI search_pt;
        search_pt.x = last_keyframe_copy.pose_corrected_eig_(0,3);
        search_pt.y = last_keyframe_copy.pose_corrected_eig_(1,3);
        search_pt.z = last_keyframe_copy.pose_corrected_eig_(2,3);
        search_pt.intensity = 0.0;
        std::vector<int> nearest_indices;
        std::vector<float> nearest_sqr_dists;
        kdtree.nearestKSearch(search_pt, 1, nearest_indices, nearest_sqr_dists);
        const auto &[src_cloud, dst_cloud] =  map_matcher_->setSrcAndDstCloud(last_keyframe_copy,
                                                               saved_map_from_bag_,
                                                               *nearest_indices.begin(),
                                                                map_matcher_->config_.num_submap_keyframes_,
                                                                map_matcher_->config_.voxel_res_,
                                                                map_matcher_->config_.enable_quatro_);
        
        if (localization_use_double_icp_) {
            reg_output = map_matcher_->doubleIcpAlignment(src_cloud, dst_cloud, true, &last_keyframe_copy.pose_corrected_eig_);
        } else {
            reg_output = map_matcher_->coarseToFineAlignment(src_cloud, dst_cloud, true, &last_keyframe_copy.pose_corrected_eig_);
        }
        if (need_failure_cloud_cache) {
            last_fail_src_cloud_ = convertXYZIToXYZ(src_cloud);
            last_fail_dst_cloud_ = convertXYZIToXYZ(dst_cloud);
            last_fail_has_quatro_icp_ = !localization_use_double_icp_;
        }
        std::cerr<<"-------------------submap matches------------------"<<std::endl;
    }
    
    //// 3. handle corrected results
    if (reg_output.is_valid_ ) // TF the pose with the result of match
    {
        count_failure = 0;
        ROS_INFO("\033[1;32mMap matching accepted. Score: %.3f\033[0m", reg_output.score_);
        
        if(!first_relocation_success){
            tf_pose_vec.push_back(reg_output.pose_between_eig_.block<3,1>(0,3));
        
            if(tf_pose_vec.size() >= 4 ){
                double threashold_distance = 0;
                if(map_matcher_->config_.use_location_rviz){
                    threashold_distance = 1;
                }else{
                    threashold_distance = 0.12;
                }

                double max_pairwise_dist = 0.0;
                for (size_t i = 0; i < tf_pose_vec.size(); ++i) {
                    for (size_t j = i + 1; j < tf_pose_vec.size(); ++j) {
                        max_pairwise_dist = std::max(max_pairwise_dist, (tf_pose_vec[j] - tf_pose_vec[i]).norm());
                    }
                }

                if( threashold_distance > max_pairwise_dist){
                    ROS_INFO("\033[loopclouse success]");
                    relocate_success_flag = true;
                    tf_pose_vec.clear();
                    tf_pose_vec.resize(0);
                    
                }else{
                    ROS_INFO("\033[1;31m[reject loopclouse]\033[0m");
                    tf_pose_vec.erase(tf_pose_vec.begin());
                }
                std::cout<<" max_pairwise_dist = "<< max_pairwise_dist <<std::endl;
            }
        }
        
        if(relocate_success_flag )
        {
            std::lock_guard<std::mutex> lock(pose_mutex_);
            last_corrected_TF_ = reg_output.pose_between_eig_ * last_corrected_TF_; // update TF
            Eigen::Matrix4d TFed_pose = reg_output.pose_between_eig_ * last_keyframe_copy.pose_corrected_eig_;
            first_relocation_success = true; 
            // correct poses in vis data
            {
         
                auto temp_pose_eig_ = transform_base_pose * TFed_pose * transform_base_pose.inverse();
                std::lock_guard<std::mutex> lock(vis_mutex_);
                if(corrected_odoms_.points.size() > 0){
                    pcl::PointXYZ last_point = corrected_odoms_.points.back();
                    if( std::sqrt(std::pow(last_point.x - temp_pose_eig_(0, 3),2) + std::pow(last_point.y - temp_pose_eig_(1, 3),2) +
                        std::pow(last_point.z - temp_pose_eig_(2, 3),2)) > 0.1){
                            corrected_odoms_.points.emplace_back(pcl::PointXYZ(temp_pose_eig_(0, 3), temp_pose_eig_(1, 3), temp_pose_eig_(2, 3)));
                        corrected_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_eig_, map_frame_));
                    }
                }
                else{
                    corrected_odoms_.points.emplace_back(pcl::PointXYZ(temp_pose_eig_(0, 3), temp_pose_eig_(1, 3), temp_pose_eig_(2, 3)));
                    corrected_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_eig_, map_frame_));
                }
                
      
            }  
        }
        
    }else{
        if(count_failure >= 200){
            relocate_success_flag =false;
            first_relocation_success =  false;
            ROS_INFO("\033[1;31m[reset relocation ,use SC matches fuction]\033[0m");
        }
        // 只有移动超过一定距离才累加失败次数，避免原地抖动/短时间连续失败导致快速触发 reset
        static bool has_last_fail_pos = false;
        static Eigen::Vector3d last_fail_pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d cur_pos = last_keyframe_copy.pose_corrected_eig_.block<3,1>(0,3);
        double moved = (!has_last_fail_pos) ? 1e9 : (cur_pos - last_fail_pos).norm();
        if (!has_last_fail_pos || moved > failure_count_distance_thr_) {
            count_failure++;
            last_fail_pos = cur_pos;
            has_last_fail_pos = true;
            ROS_INFO("\033[1;31m[matches failure]\033[0m count_failure=%d (moved=%.3f > thr=%.3f)",
                     count_failure, moved, failure_count_distance_thr_);
        } else {
            ROS_INFO("\033[1;31m[matches failure]\033[0m (no count, moved=%.3f <= thr=%.3f)",
                     moved, failure_count_distance_thr_);
        }
        // 保存失败时的点云，便于离线分析
        static int match_failure_save_idx_ = 0;
        if (need_failure_cloud_cache &&
            last_fail_src_cloud_ && last_fail_dst_cloud_ &&
            !last_fail_src_cloud_->empty() && !last_fail_dst_cloud_->empty()) {
            try {
                namespace fs = std::filesystem;
                fs::create_directories(match_failure_dir_);
                match_failure_save_idx_++;
                char buf[64];
                snprintf(buf, sizeof(buf), "fail_%03d", match_failure_save_idx_);
                std::string prefix = std::string(match_failure_dir_) + "/" + buf;
                const bool need_pcd_save = enable_failure_pcd_save_;
                const bool need_debug_bag = enable_failure_debug_bag_;
                rosbag::Bag debug_bag;
                const ros::Time stamp = ros::Time::now();
                if (need_debug_bag) {
                    debug_bag.open(prefix + "_debug.bag", rosbag::bagmode::Write);
                    debug_bag.write("/match_fail/src_xyz", stamp, pclToPclRos(*last_fail_src_cloud_, map_frame_));
                    debug_bag.write("/match_fail/dst_xyz", stamp, pclToPclRos(*last_fail_dst_cloud_, map_frame_));
                }
                // 额外保存：用“上一次矫正位姿(last_keyframe_copy.pose_corrected_eig_)”变换后的当前帧与地图
                // 用于判断偏差更可能来自 FAST-LIO 初值还是 Quatro/ICP 本身
                auto fastlio_pose_src = convertXYZIToXYZ(transformPcd(last_keyframe_copy.pcd_, last_keyframe_copy.pose_corrected_eig_));
                if (fastlio_pose_src && !fastlio_pose_src->empty()) {
                    auto fastlio_merged = mergePointCloudsWithColors(*fastlio_pose_src, *last_fail_dst_cloud_, 0, 0, 255, 0, 255, 0);
                    if (need_pcd_save) {
                        pcl::io::savePCDFileBinary(prefix + "_fastlio_pose.pcd", *fastlio_merged);
                    }
                    if (need_debug_bag) {
                        debug_bag.write("/match_fail/fastlio_pose_merged", stamp, pclToPclRos(*fastlio_merged, map_frame_));
                    }
                }

                if (last_fail_has_quatro_icp_ && reg_output.is_converged_) {
                    // Quatro+ICP 流程：保存两个 PCD，分别用 Quatro 位姿和 ICP 位姿变换后的 src + 地图，不同颜色区分
                    auto coarse_ptr = convertXYZIToXYZ(map_matcher_->getCoarseAlignedCloud());
                    auto aligned_ptr = convertXYZIToXYZ(map_matcher_->getFinalAlignedCloud());
                    if (coarse_ptr && aligned_ptr && !coarse_ptr->empty() && !aligned_ptr->empty()) {
                        auto quatro_merged = mergePointCloudsWithColors(*coarse_ptr, *last_fail_dst_cloud_, 255, 0, 0, 0, 255, 0);
                        auto icp_merged = mergePointCloudsWithColors(*aligned_ptr, *last_fail_dst_cloud_, 255, 0, 0, 0, 255, 0);
                        if (need_pcd_save) {
                            pcl::io::savePCDFileBinary(prefix + "_quatro.pcd", *quatro_merged);
                            pcl::io::savePCDFileBinary(prefix + "_icp.pcd", *icp_merged);
                        }
                        if (need_debug_bag) {
                            debug_bag.write("/match_fail/quatro_merged", stamp, pclToPclRos(*quatro_merged, map_frame_));
                            debug_bag.write("/match_fail/icp_merged", stamp, pclToPclRos(*icp_merged, map_frame_));
                        }
                        if (need_pcd_save) {
                            ROS_INFO("\033[1;33m[match fail] 已保存 PCD 对 #%03d 到 %s/ (%s_fastlio_pose.pcd 蓝=src, %s_quatro.pcd 红=src, %s_icp.pcd 红=src, 绿=地图)\033[0m",
                                     match_failure_save_idx_, match_failure_dir_.c_str(), buf, buf, buf);
                        }
                    } else {
                        auto src_dst_merged = mergePointCloudsWithColors(*last_fail_src_cloud_, *last_fail_dst_cloud_, 255, 0, 0, 0, 255, 0);
                        if (need_pcd_save) {
                            pcl::io::savePCDFileBinary(prefix + "_src_dst.pcd", *src_dst_merged);
                        }
                        if (need_debug_bag) {
                            debug_bag.write("/match_fail/src_dst_merged", stamp, pclToPclRos(*src_dst_merged, map_frame_));
                        }
                        if (need_pcd_save) {
                            ROS_INFO("\033[1;33m[match fail] 已保存 PCD #%03d 到 %s/ (%s_fastlio_pose.pcd 蓝=src, %s_src_dst.pcd 红=src 绿=地图)\033[0m",
                                     match_failure_save_idx_, match_failure_dir_.c_str(), buf, buf);
                        }
                    }
                } else {
                    // 无 Quatro+ICP 或 Quatro 未收敛：保存 src + dst 合并（红=src 绿=地图）
                    auto src_dst_merged = mergePointCloudsWithColors(*last_fail_src_cloud_, *last_fail_dst_cloud_, 255, 0, 0, 0, 255, 0);
                    if (need_pcd_save) {
                        pcl::io::savePCDFileBinary(prefix + "_src_dst.pcd", *src_dst_merged);
                    }
                    if (need_debug_bag) {
                        debug_bag.write("/match_fail/src_dst_merged", stamp, pclToPclRos(*src_dst_merged, map_frame_));
                    }
                    if (need_pcd_save) {
                        ROS_INFO("\033[1;33m[match fail] 已保存 PCD #%03d 到 %s/ (%s_fastlio_pose.pcd 蓝=src, %s_src_dst.pcd 红=src 绿=地图)\033[0m",
                                 match_failure_save_idx_, match_failure_dir_.c_str(), buf, buf);
                    }
                }
                if (need_debug_bag) {
                    debug_bag.close();
                    ROS_INFO("[match fail] debug bag 已保存: %s_debug.bag", prefix.c_str());
                }
            } catch (const std::exception& e) {
                ROS_WARN("[match fail] 保存 PCD 失败: %s", e.what());
            }
        }
    }
    high_resolution_clock::time_point t2_ = high_resolution_clock::now();

    // publish odoms and paths
    {
        std::lock_guard<std::mutex> lock(vis_mutex_);
        corrected_odom_pub_.publish(pclToPclRos(corrected_odoms_, map_frame_));
        corrected_path_pub_.publish(corrected_odom_path_);
    }
    odom_pub_.publish(pclToPclRos(raw_odoms_, map_frame_));
    path_pub_.publish(raw_odom_path_);
    // publish saved map
    if (saved_map_vis_switch_ && saved_map_pub_.getNumSubscribers() > 0)
    {
        saved_map_pub_.publish(pclToPclRos(transformPcd(saved_map_pcd_,transform_base_pose), map_frame_));
        saved_map_vis_switch_ = false;
    }
    if (!saved_map_vis_switch_ && saved_map_pub_.getNumSubscribers() == 0)
    {
        saved_map_vis_switch_ = true;
    }
    high_resolution_clock::time_point t3_ = high_resolution_clock::now();
    ROS_INFO("Matching: %.1fms, vis: %.1fms",
             duration_cast<microseconds>(t2_ - t1_).count() / 1e3,
             duration_cast<microseconds>(t3_ - t2_).count() / 1e3);

    return;
}

void FastLioLocalizationScQn::updateOdomsAndPaths(const PosePcd &pose_pcd_in)
{
    auto temp_pose_eig_ = transform_base_pose * pose_pcd_in.pose_eig_ * transform_base_pose.inverse();
    auto temp_pose_corrected_eig_ = transform_base_pose * pose_pcd_in.pose_corrected_eig_ * transform_base_pose.inverse();
    raw_odoms_.points.emplace_back(temp_pose_eig_(0, 3),
                               temp_pose_eig_(1, 3),
                               temp_pose_eig_(2, 3));
    corrected_odoms_.points.emplace_back(temp_pose_corrected_eig_(0, 3),
                                         temp_pose_corrected_eig_(1, 3),
                                         temp_pose_corrected_eig_(2, 3));
    raw_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_eig_, map_frame_));
    corrected_odom_path_.poses.emplace_back(poseEigToPoseStamped(temp_pose_corrected_eig_, map_frame_));
    return;
}

visualization_msgs::Marker FastLioLocalizationScQn::getMatchMarker(const std::vector<std::pair<pcl::PointXYZ, pcl::PointXYZ>> &match_xyz_pairs)
{
    visualization_msgs::Marker edges_;
    edges_.type = 5u;
    edges_.scale.x = 0.2f;
    edges_.header.frame_id = map_frame_;
    edges_.pose.orientation.w = 1.0f;
    edges_.color.r = 1.0f;
    edges_.color.g = 1.0f;
    edges_.color.b = 1.0f;
    edges_.color.a = 1.0f;
    for (size_t i = 0; i < match_xyz_pairs.size(); ++i)
    {
        geometry_msgs::Point p_, p2_;
        p_.x = match_xyz_pairs[i].first.x;
        p_.y = match_xyz_pairs[i].first.y;
        p_.z = match_xyz_pairs[i].first.z;
        p2_.x = match_xyz_pairs[i].second.x;
        p2_.y = match_xyz_pairs[i].second.y;
        p2_.z = match_xyz_pairs[i].second.z;
        edges_.points.push_back(p_);
        edges_.points.push_back(p2_);
    }
    return edges_;
}

bool FastLioLocalizationScQn::checkIfKeyframe(const PosePcd &pose_pcd_in, const PosePcd &latest_pose_pcd)
{
    return keyframe_dist_thr_ < (latest_pose_pcd.pose_corrected_eig_.block<3, 1>(0, 3) - pose_pcd_in.pose_corrected_eig_.block<3, 1>(0, 3)).norm();
}

void FastLioLocalizationScQn::loadMap(const std::string &saved_map_path)
{
    rosbag::Bag bag;

    bag.open(saved_map_path, rosbag::bagmode::Read);

    rosbag::View view1(bag, rosbag::TopicQuery("/keyframe_pcd"));
    rosbag::View view2(bag, rosbag::TopicQuery("/keyframe_pose"));
    std::vector<sensor_msgs::PointCloud2> load_pcd_vec;
    std::vector<geometry_msgs::PoseStamped> load_pose_vec;
    for (const rosbag::MessageInstance &pcd_msg : view1)
    {
        sensor_msgs::PointCloud2::ConstPtr pcd_msg_ptr = pcd_msg.instantiate<sensor_msgs::PointCloud2>();
        if (pcd_msg_ptr != nullptr)
        {
            load_pcd_vec.push_back(*pcd_msg_ptr);
        }
    }
    for (const rosbag::MessageInstance &pose_msg : view2)
    {
        geometry_msgs::PoseStamped::ConstPtr pose_msg_ptr = pose_msg.instantiate<geometry_msgs::PoseStamped>();
        if (pose_msg_ptr != nullptr)
        {
            load_pose_vec.push_back(*pose_msg_ptr);
        }
    }
    if (load_pcd_vec.size() != load_pose_vec.size())
    {
        ROS_ERROR("WRONG BAG FILE!!!!!");
    }
    for (size_t i = 0; i < load_pose_vec.size(); ++i)
    {
        saved_map_from_bag_.push_back(PosePcdReduced(load_pose_vec[i], load_pcd_vec[i], i));
        saved_map_pcd_ += transformPcd(saved_map_from_bag_[i].pcd_, saved_map_from_bag_[i].pose_eig_);
        map_matcher_->updateScancontext(saved_map_from_bag_[i].pcd_); // note: update scan context for loop candidate detection
    }

    pose_cloud.reset(new pcl::PointCloud<pcl::PointXYZI>) ;
    for (const auto& item : saved_map_from_bag_) {
        pcl::PointXYZI pt;
        pt.x = item.pose_eig_(0,3);
        pt.y = item.pose_eig_(1,3);
        pt.z = item.pose_eig_(2,3);
        pt.intensity = static_cast<float>(pose_cloud->size());  // 用 intensity 存 index
        pose_cloud->push_back(pt);
    }
    kdtree.setInputCloud(pose_cloud);

    saved_map_pcd_ = *voxelizePcd(saved_map_pcd_, voxel_res_);
    saved_map_pcd_xyz = convertXYZIToXYZ(saved_map_pcd_);  
    bag.close();
    std::cerr<<"load map finisher"<<std::endl;
    return;
}

// 将全局地图裁剪到FOV内
pcl::PointCloud<pcl::PointXYZ>::Ptr FastLioLocalizationScQn::crop_global_map_in_FOV(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr &global_map,
    const Eigen::Matrix4d &pose_estimation,
    const Eigen::Matrix4d &cur_odom)
{
    // 1. 计算位姿变换
    Eigen::Matrix4d T_odom_to_base_link = cur_odom;
    Eigen::Matrix4d T_map_to_base_link = pose_estimation * T_odom_to_base_link ;
    Eigen::Matrix4d T_base_link_to_map = T_map_to_base_link.inverse();

    // 2. 地图点云转换到雷达系
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_in_base(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*global_map, *map_in_base, T_base_link_to_map);

    // 3. 根据FOV过滤点
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
    for (size_t i = 0; i < map_in_base->points.size(); ++i) {
        const auto &p = map_in_base->points[i];

        float dist = std::sqrt(p.x * p.x + p.y * p.y);
        float angle = std::fabs(std::atan2(p.y, p.x)); // [-pi, pi] → [0, pi]

        if (FOV > M_PI) {
            // 环状雷达：仅过滤距离
            if (dist < FOV_FAR && angle < FOV / 2.0f) {
                inliers->indices.push_back(i);
            }
        } else {
            // 非环状雷达：仅保留前方一定范围
            if (p.x > 0 && p.x < FOV_FAR && angle < FOV / 2.0f) {
                inliers->indices.push_back(i);
            }
        }
    }
        // 4. 提取FOV内点
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_in_FOV(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::ExtractIndices<pcl::PointXYZ> extract;
    extract.setInputCloud(map_in_base);
    extract.setIndices(inliers);
    extract.filter(*map_in_FOV);

    pcl::PointCloud<pcl::PointXYZ>::Ptr map_in_FOV_map(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::transformPointCloud(*map_in_FOV, *map_in_FOV_map, T_map_to_base_link);

    return map_in_FOV_map;
}

std::pair<Eigen::Matrix4d, double> FastLioLocalizationScQn::registration_at_scale(
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc_scan,
    const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc_map,
    const Eigen::Matrix4d& initial,
    double scale,
    double scan_voxel_size,
    double map_voxel_size)
{
    // ===== 1. 体素下采样 =====
    pcl::VoxelGrid<pcl::PointXYZ> voxel_filter; 
    pcl::PointCloud<pcl::PointXYZ>::Ptr scan_ds(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr map_ds(new pcl::PointCloud<pcl::PointXYZ>);

    voxel_filter.setLeafSize(scan_voxel_size * scale,
                             scan_voxel_size * scale,
                             scan_voxel_size * scale);
 
    voxel_filter.setInputCloud(pc_scan);
    
    voxel_filter.filter(*scan_ds);
    std::cout<<"scan_ds size = "<<scan_ds->size()<<std::endl;
    voxel_filter.setLeafSize(map_voxel_size * scale,
                             map_voxel_size * scale,
                             map_voxel_size * scale);
    voxel_filter.setInputCloud(pc_map);
    voxel_filter.filter(*map_ds);
    std::cout<<"map_ds size = "<<map_ds->size()<<std::endl;

    // ===== 2. ICP 配置 =====
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(scan_ds);
    icp.setInputTarget(map_ds);
    icp.setMaxCorrespondenceDistance(1.0 * scale);  // 对应 Python 中的 1.0 * scale
    icp.setMaximumIterations(40);
    Eigen::Matrix4f initial_f = initial.cast<float>();
    icp.align(*scan_ds, initial_f);  // initial 初始位姿

    // ===== 3. 返回变换矩阵和 fitness =====
    Eigen::Matrix4f transformation = icp.getFinalTransformation();
    double fitness = icp.getFitnessScore();  // 越小越好
    Eigen::Matrix4d result_transform = transformation.cast<double>();
    if(icp.hasConverged()){
        std::cout<<"fitness = "<<fitness<<std::endl;
        fitness = 0.1;
    }
    return {result_transform, fitness,};
}