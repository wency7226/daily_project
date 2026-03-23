#include <ros/ros.h>

#include <actionlib/client/simple_action_client.h>
#include <geometry_msgs/PoseStamped.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

struct Waypoint2D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;  // rad
};

static geometry_msgs::PoseStamped toGoal(const Waypoint2D& wp, const std::string& frame_id) {
  geometry_msgs::PoseStamped p;
  p.header.frame_id = frame_id;
  p.pose.position.x = wp.x;
  p.pose.position.y = wp.y;
  p.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, wp.yaw);
  p.pose.orientation = tf2::toMsg(q);
  return p;
}

static bool loadWaypoints(ros::NodeHandle& pnh, std::vector<Waypoint2D>* out) {
  std::vector<double> flat;
  if (!pnh.getParam("waypoints", flat)) {
    ROS_ERROR("Param '~waypoints' not found. Expected flat list: [x1,y1,yaw1, x2,y2,yaw2, ...].");
    return false;
  }
  if (flat.size() < 3 || (flat.size() % 3) != 0) {
    ROS_ERROR("Param '~waypoints' size must be multiple of 3 (x,y,yaw). Got %zu.", flat.size());
    return false;
  }
  out->clear();
  out->reserve(flat.size() / 3);
  for (size_t i = 0; i < flat.size(); i += 3) {
    Waypoint2D wp;
    wp.x = flat[i + 0];
    wp.y = flat[i + 1];
    wp.yaw = flat[i + 2];
    out->push_back(wp);
  }
  return true;
}

static void appendFailure(const std::string& path, size_t idx, const Waypoint2D& wp, int state, double secs) {
  if (path.empty()) return;
  std::ofstream ofs(path, std::ios::app);
  if (!ofs.is_open()) return;
  ofs.setf(std::ios::fixed);
  ofs.precision(6);
  ofs << ros::Time::now().toSec() << ",idx=" << idx << ",x=" << wp.x << ",y=" << wp.y << ",yaw=" << wp.yaw
      << ",state=" << state << ",elapsed=" << secs << "\n";
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_cycle_sender");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string action_name;
  pnh.param<std::string>("move_base_action", action_name, "move_base");

  std::string frame_id;
  pnh.param<std::string>("frame_id", frame_id, "map");

  double server_wait_s;
  pnh.param("server_wait_s", server_wait_s, 10.0);

  double goal_timeout_s;
  pnh.param("goal_timeout_s", goal_timeout_s, 180.0);

  double retry_delay_s;
  pnh.param("retry_delay_s", retry_delay_s, 1.0);

  bool loop_forever;
  pnh.param("loop_forever", loop_forever, true);

  std::string failure_log;
  pnh.param<std::string>("failure_log", failure_log, std::string());

  std::vector<Waypoint2D> waypoints;
  if (!loadWaypoints(pnh, &waypoints)) return 1;
  if (waypoints.empty()) {
    ROS_ERROR("No waypoints.");
    return 1;
  }

  using Client = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
  Client ac(action_name, true);

  ROS_INFO("Waiting for action server '%s' (%.1fs)...", action_name.c_str(), server_wait_s);
  if (!ac.waitForServer(ros::Duration(server_wait_s))) {
    ROS_ERROR("Action server '%s' not available.", action_name.c_str());
    return 2;
  }
  ROS_INFO("Connected to '%s'. Waypoints=%zu, frame_id=%s", action_name.c_str(), waypoints.size(), frame_id.c_str());

  size_t idx = 0;
  while (ros::ok()) {
    const Waypoint2D& wp = waypoints[idx];
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose = toGoal(wp, frame_id);
    goal.target_pose.header.stamp = ros::Time::now();

    ROS_INFO("Send goal idx=%zu: x=%.3f y=%.3f yaw=%.3f(rad)", idx, wp.x, wp.y, wp.yaw);
    ac.sendGoal(goal);

    const ros::Time t0 = ros::Time::now();
    bool finished = ac.waitForResult(ros::Duration(goal_timeout_s));
    const double elapsed = (ros::Time::now() - t0).toSec();

    if (!finished) {
      ROS_WARN("Goal idx=%zu TIMEOUT after %.1fs. Cancel and continue.", idx, elapsed);
      ac.cancelGoal();
      appendFailure(failure_log, idx, wp, static_cast<int>(actionlib::SimpleClientGoalState::LOST), elapsed);
    } else {
      auto state = ac.getState();
      if (state == actionlib::SimpleClientGoalState::SUCCEEDED) {
        ROS_INFO("Goal idx=%zu SUCCEEDED (%.1fs).", idx, elapsed);
      } else {
        ROS_WARN("Goal idx=%zu FAILED state=%s (%.1fs).", idx, state.toString().c_str(), elapsed);
        appendFailure(failure_log, idx, wp, static_cast<int>(state.state_), elapsed);
      }
    }

    idx++;
    if (idx >= waypoints.size()) {
      if (!loop_forever) break;
      idx = 0;
      ROS_INFO("Waypoints cycle complete. Looping.");
    }

    ros::Duration(retry_delay_s).sleep();
    ros::spinOnce();
  }

  ac.cancelAllGoals();
  return 0;
}

