/**
 * @file velocity_cmd_odom_tracker_node.cpp
 * @brief 对应原 velocity_cmd_odom_tracker.py：前馈 + PI + odom 低通；可选滑窗回归 odom_x≈a*sdk_x+b。
 */
#include <algorithm>
#include <cmath>
#include <deque>
#include <string>
#include <utility>

#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Float32MultiArray.h>

#include "velocity_cmd_odom_tracker/affine.h"

namespace {

using vel_cmd_odom::Affine;
using vel_cmd_odom::normalizeMappingString;

double clampVal(double x, double lo, double hi) { return std::max(lo, std::min(hi, x)); }

bool linearRegression(const std::deque<std::pair<double, double>>& pts, double& a, double& b, double& rmse) {
  const size_t n = pts.size();
  if (n < 8) return false;
  double sx = 0, sy = 0, sxx = 0, sxy = 0;
  for (const auto& p : pts) {
    const double x = p.first;
    const double y = p.second;
    sx += x;
    sy += y;
    sxx += x * x;
    sxy += x * y;
  }
  const double dn = static_cast<double>(n);
  const double denom = dn * sxx - sx * sx;
  if (std::abs(denom) < 1e-9) return false;
  a = (dn * sxy - sx * sy) / denom;
  b = (sy - a * sx) / dn;
  double err2 = 0.0;
  for (const auto& p : pts) {
    const double e = p.second - (a * p.first + b);
    err2 += e * e;
  }
  rmse = std::sqrt(err2 / dn);
  return std::isfinite(a) && std::isfinite(b);
}

}  // namespace

class VelocityCmdOdomTrackerNode {
 public:
  explicit VelocityCmdOdomTrackerNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
    pnh.param("a_lin", lin_.a, 1.12);
    pnh.param("b_lin", lin_.b, -0.012);
    pnh.param("a_lin_rev", lin_rev_.a, 0.5);
    pnh.param("b_lin_rev", lin_rev_.b, 0.045);
    pnh.param("a_ang", ang_.a, 0.9273);
    pnh.param("b_ang", ang_.b, -0.0615);

    pnh.param("cmd_in", cmd_topic_, std::string("/cmd_vel"));
    pnh.param("odom_topic", odom_topic_, std::string("/odom"));
    pnh.param("cmd_out", out_topic_, std::string("/sdk_cmd_vel"));

    std::string mapping;
    pnh.param("mapping", mapping, std::string("odom_from_cmd"));
    normalizeMappingString(mapping);
    cmd_from_odom_ = (mapping == "cmd_from_odom");

    pnh.param("use_feedforward", use_ff_, true);
    pnh.param("use_pi", use_pi_, true);
    pnh.param("flip_angular_z", flip_wz_, false);

    pnh.param("Kp_lin", kp_lin_, 0.35);
    pnh.param("Ki_lin", ki_lin_, 0.8);
    pnh.param("Kp_ang", kp_ang_, 0.5);
    pnh.param("Ki_ang", ki_ang_, 1.0);
    pnh.param("integral_max_lin", int_max_lin_, 0.5);
    pnh.param("integral_max_ang", int_max_ang_, 1.0);

    pnh.param("control_rate", control_rate_, 20.0);
    pnh.param("odom_lpf_alpha", odom_lpf_alpha_, 0.35);
    odom_lpf_alpha_ = clampVal(odom_lpf_alpha_, 0.01, 1.0);

    pnh.param("cmd_zero_eps", cmd_zero_eps_, 0.01);
    pnh.param("ang_zero_eps", ang_zero_eps_, 0.01);

    pnh.param("publish_regression", publish_regression_, true);
    pnh.param("regression_window", regression_window_, 200);
    pnh.param("identify_min_speed", identify_min_speed_, 0.05);
    pnh.param("regression_topic", regression_topic_, std::string("identified_linear_odom_from_sdk"));

    sub_cmd_ = nh.subscribe(cmd_topic_, 20, &VelocityCmdOdomTrackerNode::onCmd, this);
    sub_odom_ = nh.subscribe(odom_topic_, 20, &VelocityCmdOdomTrackerNode::onOdom, this);
    pub_out_ = nh.advertise<geometry_msgs::Twist>(out_topic_, 50);
    pub_reg_ = pnh.advertise<std_msgs::Float32MultiArray>(regression_topic_, 2, true);

    const double period = 1.0 / std::max(1.0, control_rate_);
    timer_ = nh.createTimer(ros::Duration(period), &VelocityCmdOdomTrackerNode::onControl, this);

    has_cmd_ = false;
    has_odom_ = false;
    last_control_ = ros::Time(0);
    i_lin_ = 0.0;
    i_ang_ = 0.0;
    filt_vx_ = filt_wz_ = 0.0;
    filt_inited_ = false;

    ROS_INFO("velocity_cmd_odom_tracker: des=%s odom=%s out=%s ff=%d pi=%d rate=%.1f", cmd_topic_.c_str(),
             odom_topic_.c_str(), out_topic_.c_str(), use_ff_ ? 1 : 0, use_pi_ ? 1 : 0, control_rate_);
  }

 private:
  void feedforward(const geometry_msgs::Twist& des, double& ux, double& uw) const {
    if (!cmd_from_odom_) {
      if (des.linear.x < 0.0) {
        ux = lin_rev_.inv(des.linear.x);
      } else {
        ux = lin_.inv(des.linear.x);
      }
      uw = ang_.inv(des.angular.z);
    } else {
      if (des.linear.x < 0.0) {
        ux = lin_rev_.fwd(des.linear.x);
      } else {
        ux = lin_.fwd(des.linear.x);
      }
      uw = ang_.fwd(des.angular.z);
    }
    if (flip_wz_) uw = -uw;
  }

  void onCmd(const geometry_msgs::TwistConstPtr& msg) {
    last_cmd_ = *msg;
    has_cmd_ = true;
  }

  void onOdom(const nav_msgs::OdometryConstPtr& msg) {
    const double vx = msg->twist.twist.linear.x;
    const double wz = msg->twist.twist.angular.z;
    if (!filt_inited_) {
      filt_vx_ = vx;
      filt_wz_ = wz;
      filt_inited_ = true;
    } else {
      const double a = odom_lpf_alpha_;
      filt_vx_ = a * vx + (1.0 - a) * filt_vx_;
      filt_wz_ = a * wz + (1.0 - a) * filt_wz_;
    }
    has_odom_ = true;
  }

  void onControl(const ros::TimerEvent& ev) {
    (void)ev;
    const ros::Time now = ros::Time::now();
    if (last_control_.isZero()) {
      last_control_ = now;
      return;
    }
    const double dt = (now - last_control_).toSec();
    if (dt <= 0.0 || dt > 0.5) {
      last_control_ = now;
      return;
    }
    last_control_ = now;

    if (!has_cmd_ || !has_odom_ || !filt_inited_) return;

    const double des_vx = last_cmd_.linear.x;
    const double des_wz = last_cmd_.angular.z;
    const double vx = filt_vx_;
    const double wz = filt_wz_;

    const double e_vx = des_vx - vx;
    const double e_wz = des_wz - wz;

    if (std::abs(des_vx) < cmd_zero_eps_ && std::abs(des_wz) < ang_zero_eps_) {
      i_lin_ = 0.0;
      i_ang_ = 0.0;
    } else {
      i_lin_ = clampVal(i_lin_ + e_vx * dt, -int_max_lin_, int_max_lin_);
      i_ang_ = clampVal(i_ang_ + e_wz * dt, -int_max_ang_, int_max_ang_);
    }

    double ux = 0.0, uw = 0.0;
    if (use_ff_) {
      feedforward(last_cmd_, ux, uw);
    }
    if (use_pi_) {
      ux += kp_lin_ * e_vx + ki_lin_ * i_lin_;
      uw += kp_ang_ * e_wz + ki_ang_ * i_ang_;
    }

    geometry_msgs::Twist out;
    out.linear.x = ux;
    out.angular.z = uw;
    pub_out_.publish(out);

    if (publish_regression_ && regression_window_ >= 8) {
      if (std::abs(ux) >= identify_min_speed_ && std::abs(des_vx) > cmd_zero_eps_) {
        reg_buffer_.push_back({ux, vx});
        if (reg_buffer_.size() > static_cast<size_t>(regression_window_)) {
          reg_buffer_.pop_front();
        }
        double a_reg = 0, b_reg = 0, rmse = 0;
        if (linearRegression(reg_buffer_, a_reg, b_reg, rmse)) {
          std_msgs::Float32MultiArray m;
          m.data.push_back(static_cast<float>(a_reg));
          m.data.push_back(static_cast<float>(b_reg));
          m.data.push_back(static_cast<float>(reg_buffer_.size()));
          m.data.push_back(static_cast<float>(rmse));
          pub_reg_.publish(m);
        }
      }
    }

    ROS_INFO_THROTTLE(0.5, "vel_track evx=%.4f ewz=%.4f | odom_f(vx=%.3f wz=%.3f) | sdk(lin=%.3f ang=%.3f)", e_vx, e_wz, vx, wz,
                      ux, uw);
  }

  ros::Subscriber sub_cmd_, sub_odom_;
  ros::Publisher pub_out_, pub_reg_;
  ros::Timer timer_;

  std::string cmd_topic_, odom_topic_, out_topic_, regression_topic_;

  Affine lin_, lin_rev_, ang_;
  bool cmd_from_odom_{false};
  bool use_ff_{true}, use_pi_{true}, flip_wz_{false};

  double kp_lin_, ki_lin_, kp_ang_, ki_ang_;
  double int_max_lin_, int_max_ang_;
  double control_rate_{20.0};
  double odom_lpf_alpha_{0.35};
  double cmd_zero_eps_{0.01}, ang_zero_eps_{0.01};

  bool publish_regression_{true};
  int regression_window_{200};
  double identify_min_speed_{0.05};

  double i_lin_{0.0}, i_ang_{0.0};

  bool has_cmd_{false}, has_odom_{false};
  bool filt_inited_{false};
  double filt_vx_{0.0}, filt_wz_{0.0};

  geometry_msgs::Twist last_cmd_;
  ros::Time last_control_;
  std::deque<std::pair<double, double>> reg_buffer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "velocity_cmd_odom_tracker");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  VelocityCmdOdomTrackerNode node(nh, pnh);
  ros::spin();
  return 0;
}
