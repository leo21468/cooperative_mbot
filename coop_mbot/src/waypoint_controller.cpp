// waypoint_controller.cpp  (owner: A, package coop_mbot)
//
// Drives one MBot Omni to a goal pose given in the FIELD frame.
//
//   subscribes  odom      nav_msgs/Odometry           (pose_source:=odom)
//   or reads    TF map->base_link                     (pose_source:=map, slam_toolbox)
//   publishes   cmd_vel   geometry_msgs/Twist
//   publishes   status    coop_interfaces/RobotStatus  (field-frame pose, state)
//   service     go_to     coop_interfaces/GoTo         (path of waypoints, map frame)
//
// Shared frame:
//   pose_source:=map   robot localizes (AMCL) on the shared arena map -> map frame IS
//                      the shared frame; leave start_* at 0.
//   pose_source:=odom  fallback without a map: start_x/start_y/start_theta (tape
//                      measure) place this robot's odom origin in the shared frame,
//                      shared = T(start) * odom.
//
// Control law: the proportional controller from our RIX MBot::controller(),
// plus angle wrap, speed clamp and a minimum speed (open-loop wheels under-run).

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "coop_interfaces/msg/robot_status.hpp"
#include "coop_interfaces/msg/waypoint.hpp"
#include "coop_interfaces/srv/go_to.hpp"

#include <cstdio>
#include <cstdlib>
#include <string>

using namespace std::chrono_literals;
using RobotStatus = coop_interfaces::msg::RobotStatus;
using GoTo = coop_interfaces::srv::GoTo;
using Waypoint = coop_interfaces::msg::Waypoint;

namespace {
double wrap(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
double yaw_of(const geometry_msgs::msg::Quaternion &q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class WaypointController : public rclcpp::Node {
public:
  WaypointController()
  : Node("waypoint_controller"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_) {
    robot_id_    = static_cast<uint8_t>(declare_parameter<int>("robot_id", 1));
    pose_source_ = declare_parameter<std::string>("pose_source", "odom");   // odom | map
    map_frame_   = declare_parameter<std::string>("map_frame", "map");
    base_frame_  = declare_parameter<std::string>("base_frame", "base_link");
    start_x_     = declare_parameter<double>("start_x", 0.0);
    start_y_     = declare_parameter<double>("start_y", 0.0);
    start_th_    = declare_parameter<double>("start_theta", 0.0);

    kp_v_    = declare_parameter<double>("kp_v", 0.6);
    kp_t_    = declare_parameter<double>("kp_t", 1.2);
    max_v_   = declare_parameter<double>("max_v", 0.2);
    min_v_   = declare_parameter<double>("min_v", 0.05);   // wheels are open loop: push through stiction
    max_w_   = declare_parameter<double>("max_w", 0.8);
    lin_tol_ = declare_parameter<double>("linear_tolerance", 0.05);
    ang_tol_ = declare_parameter<double>("angular_tolerance", 0.10);
    hold_th_ = declare_parameter<bool>("hold_heading", false);
    timeout_ = declare_parameter<double>("goal_timeout", 60.0);   // s -> FAILED
    wp_tol_  = declare_parameter<double>("waypoint_tolerance", 0.10); // looser for intermediate points
    pose_max_age_ = declare_parameter<double>("pose_max_age", 1.0);   // s; older -> localized=false
    pose_lost_timeout_ = declare_parameter<double>("pose_lost_timeout", 3.0);  // s without pose while MOVING -> FAILED

    // In map mode the map frame already IS the shared frame; applying start_* on top
    // would shift the pose a second time.
    if (pose_source_ == "map" && (start_x_ != 0.0 || start_y_ != 0.0 || start_th_ != 0.0)) {
      RCLCPP_WARN(get_logger(), "pose_source=map: ignoring start_* (%.2f, %.2f, %.2f); "
                  "pass the start pose to localization.launch.py instead", start_x_, start_y_, start_th_);
      start_x_ = start_y_ = start_th_ = 0.0;
    }

    cmd_pub_    = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    status_pub_ = create_publisher<RobotStatus>("status", 10);
    if (pose_source_ == "odom") {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          "odom", 10, std::bind(&WaypointController::odom_cb, this, std::placeholders::_1));
    }
    srv_ = create_service<GoTo>("go_to",
        std::bind(&WaypointController::goto_cb, this, std::placeholders::_1, std::placeholders::_2));

    ctrl_timer_   = create_wall_timer(20ms,  std::bind(&WaypointController::control_loop, this));
    status_timer_ = create_wall_timer(200ms, std::bind(&WaypointController::publish_status, this));

    RCLCPP_INFO(get_logger(), "robot %d ready, pose_source=%s, start=(%.2f, %.2f, %.2f)",
                robot_id_, pose_source_.c_str(), start_x_, start_y_, start_th_);
  }

private:
  // ---------- pose input ----------
  void odom_cb(const nav_msgs::msg::Odometry::SharedPtr m) {
    std::lock_guard<std::mutex> lk(mtx_);
    set_local_pose(m->pose.pose.position.x, m->pose.pose.position.y, yaw_of(m->pose.pose.orientation));
  }

  bool update_pose_from_tf() {
    try {
      auto t = tf_buffer_.lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
      set_local_pose(t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation));
      pose_stamp_ = rclcpp::Time(t.header.stamp, RCL_ROS_TIME);   // age of the TF, not of the lookup
      return true;
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF %s->%s: %s",
                           map_frame_.c_str(), base_frame_.c_str(), e.what());
      return false;
    }
  }

  // local (odom/map) -> field
  void set_local_pose(double lx, double ly, double lth) {
    const double c = std::cos(start_th_), s = std::sin(start_th_);
    x_  = start_x_ + c * lx - s * ly;
    y_  = start_y_ + s * lx + c * ly;
    th_ = wrap(start_th_ + lth);
    have_pose_ = true;
    pose_stamp_ = now();
  }

  // ---------- GoTo service ----------
  void goto_cb(const std::shared_ptr<GoTo::Request> req, std::shared_ptr<GoTo::Response> res) {
    std::lock_guard<std::mutex> lk(mtx_);
    if (!localized()) { res->accepted = false; res->message = "not localized"; return; }
    if (req->path.empty()) { res->accepted = false; res->message = "empty path"; return; }
    path_ = req->path;
    wp_idx_ = 0;
    pose_lost_ = false;
    target_id_ = req->target_id;
    state_ = RobotStatus::MOVING;
    goal_start_ = now();
    res->accepted = true; res->message = "accepted " + std::to_string(path_.size()) + " waypoints";
    RCLCPP_INFO(get_logger(), "robot %d -> target %u, %zu waypoints, last (%.2f, %.2f)",
                robot_id_, target_id_, path_.size(), path_.back().x, path_.back().y);
  }

  bool localized() const {
    return have_pose_ && (now() - pose_stamp_).seconds() < pose_max_age_;
  }

  // ---------- control loop (RIX MBot::controller, in the field frame) ----------
  void control_loop() {
    std::lock_guard<std::mutex> lk(mtx_);
    if (pose_source_ == "map") update_pose_from_tf();
    if (state_ != RobotStatus::MOVING || !have_pose_) return;

    // Never drive on a stale pose: stop and wait for it to come back; give up after
    // pose_lost_timeout so the auctioneer can re-auction the target.
    if (!localized()) {
      stop();
      if (!pose_lost_) {
        pose_lost_ = true;
        pose_lost_since_ = now();
        RCLCPP_WARN(get_logger(), "robot %d: pose stale, stopping", robot_id_);
      } else if ((now() - pose_lost_since_).seconds() > pose_lost_timeout_) {
        state_ = RobotStatus::FAILED;
        pose_lost_ = false;
        RCLCPP_WARN(get_logger(), "robot %d: pose lost for %.1f s, FAILED", robot_id_, pose_lost_timeout_);
      }
      return;
    }
    if (pose_lost_) {
      pose_lost_ = false;
      RCLCPP_INFO(get_logger(), "robot %d: pose back, resuming", robot_id_);
    }

    if ((now() - goal_start_).seconds() > timeout_) {
      stop(); state_ = RobotStatus::FAILED;
      RCLCPP_WARN(get_logger(), "robot %d: goal timeout, FAILED", robot_id_);
      return;
    }

    const bool last = (wp_idx_ + 1 >= path_.size());
    const Waypoint &wp = path_[wp_idx_];
    const double dx = wp.x - x_, dy = wp.y - y_;
    const double dth = (hold_th_ && last) ? wrap(wp.theta - th_) : 0.0;
    const double dist = std::hypot(dx, dy);
    const bool lin_ok = dist < (last ? lin_tol_ : wp_tol_);
    const bool ang_ok = std::fabs(dth) < ang_tol_;

    if (lin_ok && ang_ok) {
      if (!last) { ++wp_idx_; return; }            // next waypoint, keep moving
      stop(); state_ = RobotStatus::REACHED;
      RCLCPP_INFO(get_logger(), "robot %d REACHED target %u (err %.3f m)", robot_id_, target_id_, dist);
      return;
    }

    geometry_msgs::msg::Twist cmd;
    // field-frame error rotated into the body frame (theta is field heading)
    cmd.linear.x  = kp_v_ * ( std::cos(th_) * dx + std::sin(th_) * dy);
    cmd.linear.y  = kp_v_ * (-std::sin(th_) * dx + std::cos(th_) * dy);
    cmd.angular.z = kp_t_ * dth;
    if (lin_ok) { cmd.linear.x = cmd.linear.y = 0.0; }
    if (ang_ok) { cmd.angular.z = 0.0; }

    // clamp + minimum speed
    double v = std::hypot(cmd.linear.x, cmd.linear.y);
    if (v > max_v_) { cmd.linear.x *= max_v_ / v; cmd.linear.y *= max_v_ / v; }
    else if (v > 1e-6 && v < min_v_) { cmd.linear.x *= min_v_ / v; cmd.linear.y *= min_v_ / v; }
    cmd.angular.z = std::max(-max_w_, std::min(max_w_, cmd.angular.z));
    cmd_pub_->publish(cmd);
  }

  void stop() { cmd_pub_->publish(geometry_msgs::msg::Twist()); }

  void publish_status() {
    std::lock_guard<std::mutex> lk(mtx_);
    RobotStatus s;
    s.robot_id = robot_id_; s.state = state_; s.target_id = target_id_;
    s.localized = localized();
    s.x = x_; s.y = y_; s.theta = th_;
    status_pub_->publish(s);
  }

  // ---------- members ----------
  std::mutex mtx_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  uint8_t robot_id_;
  std::string pose_source_, map_frame_, base_frame_;
  double start_x_, start_y_, start_th_;
  double kp_v_, kp_t_, max_v_, min_v_, max_w_, lin_tol_, ang_tol_, timeout_;
  bool hold_th_;

  bool have_pose_ = false;
  double x_ = 0, y_ = 0, th_ = 0;
  std::vector<Waypoint> path_;
  size_t wp_idx_ = 0;
  double wp_tol_, pose_max_age_, pose_lost_timeout_;
  bool pose_lost_ = false;
  rclcpp::Time pose_lost_since_{0, 0, RCL_ROS_TIME};
  rclcpp::Time pose_stamp_{0, 0, RCL_ROS_TIME};
  uint32_t target_id_ = 0;
  uint8_t state_ = RobotStatus::IDLE;
  rclcpp::Time goal_start_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<RobotStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Service<GoTo>::SharedPtr srv_;
  rclcpp::TimerBase::SharedPtr ctrl_timer_, status_timer_;
};

// This node publishes the robot's /cmd_vel, so it must only ever talk to its own robot.
// A terminal with leftover `export ROS_STATIC_PEERS=<other robot>` / SUBNET made the other
// robot's motor driver obey these commands. Cross-robot traffic goes through domain 42 only.
// (Set COOP_ALLOW_REMOTE_DISCOVERY=1 to skip this, e.g. for a deliberate laptop test.)
static void keep_discovery_local() {
  const char *allow = std::getenv("COOP_ALLOW_REMOTE_DISCOVERY");
  if (allow && std::string(allow) == "1") return;
  const char *peers = std::getenv("ROS_STATIC_PEERS");
  const char *range = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  if ((peers && *peers) || !range || std::string(range) != "LOCALHOST") {
    std::fprintf(stderr, "[waypoint_controller] ignoring ROS_STATIC_PEERS='%s' / ROS_AUTOMATIC_DISCOVERY_RANGE='%s': "
                         "using LOCALHOST so /cmd_vel stays on this robot\n", peers ? peers : "", range ? range : "");
    unsetenv("ROS_STATIC_PEERS");
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
  }
}

int main(int argc, char **argv) {
  keep_discovery_local();
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointController>());
  rclcpp::shutdown();
  return 0;
}
