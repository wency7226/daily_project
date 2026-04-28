/**
 * @file velocity_calib_node.cpp
 * @brief 对应原 x_fb_z.py：仅仿射前馈，将「期望体速度」映射为 sdk 指令 (linear.x, angular.z)。
 */
#include <string>

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>

#include "velocity_cmd_odom_tracker/affine.h"

class VelocityCalibNode {
 public:
  explicit VelocityCalibNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
    pnh.param("a_lin", lin_.a, 1.12);
    pnh.param("b_lin", lin_.b, -0.012);
    pnh.param("a_lin_rev", lin_rev_.a, 0.5);
    pnh.param("b_lin_rev", lin_rev_.b, 0.045);
    pnh.param("a_ang", ang_.a, 0.9273);
    pnh.param("b_ang", ang_.b, -0.0615);

    pnh.param("cmd_in", cmd_in_, std::string("/cmd_vel"));
    pnh.param("cmd_out", cmd_out_, std::string("/sdk_cmd_vel"));

    std::string mapping;
    pnh.param("mapping", mapping, std::string("odom_from_cmd"));
    vel_cmd_odom::normalizeMappingString(mapping);
    if (mapping != "odom_from_cmd" && mapping != "cmd_from_odom") {
      ROS_WARN("~mapping=%s not recognized, fallback to odom_from_cmd", mapping.c_str());
      mapping = "odom_from_cmd";
    }
    cmd_from_odom_ = (mapping == "cmd_from_odom");

    pnh.param("compensate_cmd", compensate_cmd_, true);
    pnh.param("flip_angular_z", flip_angular_z_, false);

    pub_ = nh.advertise<geometry_msgs::Twist>(cmd_out_, 50);
    sub_ = nh.subscribe(cmd_in_, 50, &VelocityCalibNode::onCmd, this);

    ROS_INFO("velocity_calib_node: %s -> %s | mapping=%s compensate=%s flip_z=%d", cmd_in_.c_str(), cmd_out_.c_str(),
             cmd_from_odom_ ? "cmd_from_odom" : "odom_from_cmd", compensate_cmd_ ? "true" : "false", flip_angular_z_);
    ROS_INFO("calib: lin(a=%.6f,b=%.6f) ang(a=%.6f,b=%.6f)", lin_.a, lin_.b, ang_.a, ang_.b);
  }

 private:
  void onCmd(const geometry_msgs::TwistConstPtr& msg) {
    geometry_msgs::Twist out = *msg;

    if (compensate_cmd_) {
      if (!cmd_from_odom_) {
        if (msg->linear.x < 0.0) {
          out.linear.x = lin_rev_.inv(msg->linear.x);
        } else {
          out.linear.x = lin_.inv(msg->linear.x);
        }
        out.angular.z = ang_.inv(msg->angular.z);
      } else {
        if (msg->linear.x < 0.0) {
          out.linear.x = lin_rev_.fwd(msg->linear.x);
        } else {
          out.linear.x = lin_.fwd(msg->linear.x);
        }
        out.angular.z = ang_.fwd(msg->angular.z);
      }
    }

    if (flip_angular_z_) {
      out.angular.z = -out.angular.z;
    }

    pub_.publish(out);
  }

  ros::Publisher pub_;
  ros::Subscriber sub_;
  std::string cmd_in_, cmd_out_;
  vel_cmd_odom::Affine lin_, lin_rev_, ang_;
  bool cmd_from_odom_{false};
  bool compensate_cmd_{true};
  bool flip_angular_z_{false};
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "velocity_calib_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  VelocityCalibNode node(nh, pnh);
  ros::spin();
  return 0;
}
