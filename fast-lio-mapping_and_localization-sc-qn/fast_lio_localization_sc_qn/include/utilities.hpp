#ifndef FAST_LIO_LOCALIZATION_SC_QN_UTILITIES_HPP
#define FAST_LIO_LOCALIZATION_SC_QN_UTILITIES_HPP

///// common headers
#include <string>
///// ROS
#include <ros/ros.h>
#include <tf/LinearMath/Quaternion.h> // to Quaternion_to_euler
#include <tf/LinearMath/Matrix3x3.h>  // to Quaternion_to_euler
#include <tf/transform_datatypes.h>   // createQuaternionFromRPY
#include <tf_conversions/tf_eigen.h>  // tf <-> eigen
#include <geometry_msgs/PoseStamped.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
///// PCL
#include <pcl/point_types.h>                 //pt
#include <pcl/point_cloud.h>                 //cloud
#include <pcl/conversions.h>                 //ros<->pcl
#include <pcl_conversions/pcl_conversions.h> //ros<->pcl
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h> //voxelgrid
///// Eigen
#include <Eigen/Eigen> // whole Eigen library: Sparse(Linearalgebra) + Dense(Core+Geometry+LU+Cholesky+SVD+QR+Eigenvalues)

using PointType = pcl::PointXYZI;

//////////////////////////////////////////////////////////////////////
///// conversions
inline geometry_msgs::PoseStamped poseEigToPoseStamped(const Eigen::Matrix4d &pose_eig_in,
                                                       std::string frame_id = "map")
{
    double r, p, y;
    tf::Matrix3x3 mat;
    tf::matrixEigenToTF(pose_eig_in.block<3, 3>(0, 0), mat);
    mat.getRPY(r, p, y);
    tf::Quaternion quat = tf::createQuaternionFromRPY(r, p, y);
    geometry_msgs::PoseStamped pose;
    pose.header.frame_id = frame_id;
    pose.pose.position.x = pose_eig_in(0, 3);
    pose.pose.position.y = pose_eig_in(1, 3);
    pose.pose.position.z = pose_eig_in(2, 3);
    pose.pose.orientation.w = quat.getW();
    pose.pose.orientation.x = quat.getX();
    pose.pose.orientation.y = quat.getY();
    pose.pose.orientation.z = quat.getZ();
    return pose;
}

inline tf::Transform poseEigToROSTf(const Eigen::Matrix4d &pose)
{
    Eigen::Quaterniond quat(pose.block<3, 3>(0, 0));
    tf::Transform transform;
    transform.setOrigin(tf::Vector3(pose(0, 3), pose(1, 3), pose(2, 3)));
    transform.setRotation(tf::Quaternion(quat.x(), quat.y(), quat.z(), quat.w()));
    return transform;
}

template<typename T>
inline sensor_msgs::PointCloud2 pclToPclRos(pcl::PointCloud<T> cloud,
                                            std::string frame_id = "map")
{
    sensor_msgs::PointCloud2 cloud_ROS;
    pcl::toROSMsg(cloud, cloud_ROS);
    cloud_ROS.header.frame_id = frame_id;
    return cloud_ROS;
}

///// transformation
template<typename T>
inline pcl::PointCloud<T> transformPcd(const pcl::PointCloud<T> &cloud_in,
                                       const Eigen::Matrix4d &pose_tf)
{
    if (cloud_in.size() == 0)
    {
        return cloud_in;
    }
    pcl::PointCloud<T> pcl_out = cloud_in;
    pcl::transformPointCloud(cloud_in, pcl_out, pose_tf);
    return pcl_out;
}

inline pcl::PointCloud<PointType>::Ptr voxelizePcd(const pcl::PointCloud<PointType> &pcd_in,
                                                   const float voxel_res)
{
    static pcl::VoxelGrid<PointType> voxelgrid;
    voxelgrid.setLeafSize(voxel_res, voxel_res, voxel_res);
    pcl::PointCloud<PointType>::Ptr pcd_in_ptr(new pcl::PointCloud<PointType>);
    pcl::PointCloud<PointType>::Ptr pcd_out(new pcl::PointCloud<PointType>);
    pcd_in_ptr->reserve(pcd_in.size());
    pcd_out->reserve(pcd_in.size());
    *pcd_in_ptr = pcd_in;
    voxelgrid.setInputCloud(pcd_in_ptr);
    voxelgrid.filter(*pcd_out);
    return pcd_out;
}

inline pcl::PointCloud<PointType>::Ptr voxelizePcd(const pcl::PointCloud<PointType>::Ptr &pcd_in,
                                                   const float voxel_res)
{
    static pcl::VoxelGrid<PointType> voxelgrid;
    voxelgrid.setLeafSize(voxel_res, voxel_res, voxel_res);
    pcl::PointCloud<PointType>::Ptr pcd_out(new pcl::PointCloud<PointType>);
    pcd_out->reserve(pcd_in->size());
    voxelgrid.setInputCloud(pcd_in);
    voxelgrid.filter(*pcd_out);
    return pcd_out;
}

/// 将两个点云合并为一个带颜色的点云，用于可视化区分 src(红) 与 dst(绿)
inline pcl::PointCloud<pcl::PointXYZRGB>::Ptr
mergePointCloudsWithColors(const pcl::PointCloud<pcl::PointXYZ> &src,
                           const pcl::PointCloud<pcl::PointXYZ> &dst,
                           uint8_t src_r = 255, uint8_t src_g = 0, uint8_t src_b = 0,
                           uint8_t dst_r = 0, uint8_t dst_g = 255, uint8_t dst_b = 0)
{
    auto out = boost::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    out->reserve(src.size() + dst.size());
    for (const auto &p : src) {
        pcl::PointXYZRGB pt;
        pt.x = p.x; pt.y = p.y; pt.z = p.z;
        pt.r = src_r; pt.g = src_g; pt.b = src_b;
        out->push_back(pt);
    }
    for (const auto &p : dst) {
        pcl::PointXYZRGB pt;
        pt.x = p.x; pt.y = p.y; pt.z = p.z;
        pt.r = dst_r; pt.g = dst_g; pt.b = dst_b;
        out->push_back(pt);
    }
    return out;
}

inline pcl::PointCloud<pcl::PointXYZ>::Ptr
convertXYZIToXYZ(const pcl::PointCloud<pcl::PointXYZI> &cloud_in)
{
    auto cloud_out = boost::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    cloud_out->header   = cloud_in.header; // 直接复制元信息
    cloud_out->is_dense = cloud_in.is_dense;
    cloud_out->width    = cloud_in.width;
    cloud_out->height   = cloud_in.height;
    cloud_out->points.resize(cloud_in.points.size()); // 一次分配

    // 指针访问，减少函数调用开销
    const auto* src = cloud_in.points.data();
    auto* dst = cloud_out->points.data();
    for (size_t i = 0; i < cloud_in.points.size(); ++i)
    {
        dst[i].x = src[i].x;
        dst[i].y = src[i].y;
        dst[i].z = src[i].z;
    }

    return cloud_out;
}


#endif
