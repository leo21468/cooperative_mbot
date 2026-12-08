// bidder.cpp  (owner: B)  -- one per robot, runs inside /robot<N>.
//
//   subscribes  status             coop_interfaces/RobotStatus   own controller (local)
//   subscribes  map                nav_msgs/OccupancyGrid        shared arena map (local copy)
//   subscribes  /coop/targets      coop_interfaces/TargetObservation
//   publishes   /coop/bids         coop_interfaces/TaskBid
//   subscribes  /coop/assignments  coop_interfaces/TaskAssignment
//   client      go_to              coop_interfaces/GoTo          own controller (local)
//   publishes   /coop/robot_status coop_interfaces/RobotStatus   forwards own status
//
// cost_mode:=euclid  -> bid = straight-line distance, go_to gets one waypoint
// cost_mode:=path    -> bid = A* path length on the map, go_to gets the path
//                       (euclid until the map arrives; no bid when the map has no path)
// Both costs end at the stop point `standoff` before the target (default 0: on the target),
// so they compare fairly.
// Cross-robot traffic is topics only; the GoTo service call never leaves the robot.

#include <cmath>
#include <chrono>
#include <memory>
#include <optional>
#include <set>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "coop_control/auction_core.hpp"
#include "coop_interfaces/msg/robot_status.hpp"
#include "coop_interfaces/msg/target_observation.hpp"
#include "coop_interfaces/msg/task_assignment.hpp"
#include "coop_interfaces/msg/task_bid.hpp"
#include "coop_interfaces/msg/waypoint.hpp"
#include "coop_interfaces/srv/go_to.hpp"
#include "nav_msgs/msg/path.hpp"

using namespace std::chrono_literals;
using coop_interfaces::msg::RobotStatus;
using coop_interfaces::msg::TargetObservation;
using coop_interfaces::msg::TaskAssignment;
using coop_interfaces::msg::TaskBid;
using coop_interfaces::msg::Waypoint;
using coop_interfaces::srv::GoTo;
using coop_control::Point;

class Bidder : public rclcpp::Node {
public:
  Bidder() : Node("bidder") {
    robot_id_  = static_cast<uint8_t>(declare_parameter<int>("robot_id", 1));
    cost_mode_ = declare_parameter<std::string>("cost_mode", "euclid");   // euclid | path
    standoff_  = declare_parameter<double>("standoff", 0.0);   // m short of the target; 0 = on it
    inflate_   = declare_parameter<double>("inflation_radius", 0.20);     // robot radius + margin
    stride_    = declare_parameter<int>("waypoint_stride", 10);           // max cells between waypoints

    auto latched = rclcpp::QoS(10).transient_local().reliable();
    status_sub_ = create_subscription<RobotStatus>("status", 10,
                    std::bind(&Bidder::status_cb, this, std::placeholders::_1));
    map_sub_    = create_subscription<nav_msgs::msg::OccupancyGrid>("map", latched,
                    std::bind(&Bidder::map_cb, this, std::placeholders::_1));
    target_sub_ = create_subscription<TargetObservation>("/coop/targets", latched,
                    std::bind(&Bidder::target_cb, this, std::placeholders::_1));
    assign_sub_ = create_subscription<TaskAssignment>("/coop/assignments", latched,
                    std::bind(&Bidder::assign_cb, this, std::placeholders::_1));
    bid_pub_ = create_publisher<TaskBid>("/coop/bids", 10);
    fwd_pub_ = create_publisher<RobotStatus>("/coop/robot_status", 10);
    goto_client_ = create_client<GoTo>("go_to");
    // The path this robot was sent, for Foxglove (bridged to the shared domain, latched).
    plan_pub_ = create_publisher<nav_msgs::msg::Path>("/coop/robot" + std::to_string(robot_id_) + "/plan", latched);
    RCLCPP_INFO(get_logger(), "bidder robot %u ready, cost_mode=%s", robot_id_, cost_mode_.c_str());
  }

private:
  // ---------- inputs ----------
  void status_cb(const RobotStatus::SharedPtr s) {
    status_ = *s; have_status_ = true;
    fwd_pub_->publish(*s);
    if (current_ != 0 && s->target_id == current_) {
      if (s->state == RobotStatus::REACHED) { done_.insert(current_); current_ = 0; }
      else if (s->state == RobotStatus::FAILED) { current_ = 0; }
    }
  }

  void map_cb(const nav_msgs::msg::OccupancyGrid::SharedPtr m) {
    grid_.w = m->info.width; grid_.h = m->info.height; grid_.res = m->info.resolution;
    grid_.ox = m->info.origin.position.x; grid_.oy = m->info.origin.position.y;
    grid_.data.assign(m->data.begin(), m->data.end());
    have_map_ = true;
    RCLCPP_INFO_ONCE(get_logger(), "map received %dx%d @ %.3f m", grid_.w, grid_.h, grid_.res);
  }

  // ---------- planning helper ----------
  // The waypoints to drive and the cost to bid; both end `standoff` before the target.
  // path mode with a map: A* path length, or nullopt (no bid) when no stop point is reachable.
  // Falling back to the straight line there would let a robot behind a wall underbid everyone.
  // euclid mode, or path mode before the map arrives: straight line to the stop point.
  std::optional<coop_control::PathPlan> plan(const Point &me, const Point &target, uint8_t &type) {
    if (cost_mode_ == "path" && have_map_) {
      type = TaskBid::PATH;
      auto p = coop_control::plan_to_standoff(grid_, me, target, standoff_, inflate_, stride_ * grid_.res);
      if (!p) RCLCPP_WARN(get_logger(), "robot %u: no path to within %.2f m of (%.2f, %.2f)",
                          robot_id_, standoff_, target.x, target.y);
      return p;
    }
    if (cost_mode_ == "path")
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "cost_mode=path but no map yet, using straight line");
    type = TaskBid::EUCLID;
    const Point goal = coop_control::approach_point(me, target, standoff_);
    return coop_control::PathPlan{{goal}, coop_control::distance_cost(me, goal)};
  }

  // ---------- auction ----------
  void target_cb(const TargetObservation::SharedPtr t) {
    if (!have_status_ || !status_.localized) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "robot %u not localized, not bidding", robot_id_);
      return;
    }
    if (status_.state == RobotStatus::MOVING) return;   // busy: the auctioneer would skip us anyway
    if (done_.count(t->target_id)) return;

    const Point me{status_.x, status_.y}, tgt{t->x, t->y};
    uint8_t type; auto p = plan(me, tgt, type);
    if (!p) return;   // cannot get there: no bid
    TaskBid b;
    b.target_id = t->target_id; b.robot_id = robot_id_;
    b.cost_type = type; b.cost = p->cost;
    b.straight_line = coop_control::distance_cost(me, tgt);
    bid_pub_->publish(b);
    bid_on_.insert(t->target_id);
    RCLCPP_INFO(get_logger(), "robot %u bids %.3f (%s, straight %.3f) on target %u", robot_id_, b.cost,
                type == TaskBid::PATH ? "path" : "euclid", b.straight_line, b.target_id);
  }

  void assign_cb(const TaskAssignment::SharedPtr a) {
    if (a->robot_id != robot_id_) return;
    if (done_.count(a->target_id) || current_ == a->target_id) return;
    // Only act on auctions we took part in. /coop/assignments is latched, so a restarted bidder
    // would otherwise receive and drive to old assignments.
    if (!bid_on_.count(a->target_id)) return;
    if (!goto_client_->wait_for_service(1s)) {
      RCLCPP_ERROR(get_logger(), "go_to not available");
      report_failed(a->target_id);
      return;
    }

    const Point me{status_.x, status_.y}, tgt{a->x, a->y};
    uint8_t type; auto p = plan(me, tgt, type);
    if (!p) {   // e.g. the map changed since we bid: report FAILED so the auctioneer re-auctions
      RCLCPP_ERROR(get_logger(), "robot %u won target %u but has no path", robot_id_, a->target_id);
      report_failed(a->target_id);
      return;
    }
    const auto &wps = p->waypoints;
    auto req = std::make_shared<GoTo::Request>();
    req->target_id = a->target_id;
    for (size_t i = 0; i < wps.size(); ++i) {
      Waypoint w; w.x = wps[i].x; w.y = wps[i].y;
      const Point &next = (i + 1 < wps.size()) ? wps[i + 1] : tgt;   // face the next point / the object
      const Point &prev = i > 0 ? wps[i - 1] : me;
      w.theta = coop_control::distance_cost(wps[i], next) > 1e-6
                    ? coop_control::heading_to(wps[i], next)
                    : coop_control::heading_to(prev, wps[i]);   // on the target: keep the last heading
      req->path.push_back(w);
    }
    publish_plan(me, req->path);
    current_ = a->target_id;
    goto_client_->async_send_request(req, [this, id = a->target_id](rclcpp::Client<GoTo>::SharedFuture f) {
      auto r = f.get();
      RCLCPP_INFO(get_logger(), "go_to target %u: %s (%s)", id, r->accepted ? "accepted" : "REJECTED",
                  r->message.c_str());
      if (!r->accepted) { current_ = 0; report_failed(id); }
    });
    RCLCPP_INFO(get_logger(), "robot %u WON target %u, %zu waypoints", robot_id_, a->target_id, wps.size());
  }

  void publish_plan(const Point &me, const std::vector<Waypoint> &path) {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = "map";
    msg.header.stamp = now();
    auto add = [&msg](double x, double y, double th) {
      geometry_msgs::msg::PoseStamped p;
      p.header = msg.header;
      p.pose.position.x = x; p.pose.position.y = y;
      p.pose.orientation.z = std::sin(th / 2); p.pose.orientation.w = std::cos(th / 2);
      msg.poses.push_back(p);
    };
    add(me.x, me.y, status_.theta);
    for (const auto &w : path) add(w.x, w.y, w.theta);
    plan_pub_->publish(msg);
  }

  // Tell the auctioneer we cannot do this target, so it re-auctions it without us.
  void report_failed(uint32_t target_id) {
    RobotStatus s = status_;
    s.robot_id = robot_id_; s.state = RobotStatus::FAILED; s.target_id = target_id;
    fwd_pub_->publish(s);
    RCLCPP_WARN(get_logger(), "robot %u reports FAILED on target %u", robot_id_, target_id);
  }

  uint8_t robot_id_;
  std::string cost_mode_;
  double standoff_, inflate_;
  int stride_;
  bool have_status_ = false, have_map_ = false;
  RobotStatus status_;
  coop_control::Grid grid_;
  uint32_t current_ = 0;
  std::set<uint32_t> done_;
  std::set<uint32_t> bid_on_;   // targets this bidder has bid on

  rclcpp::Subscription<RobotStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<TargetObservation>::SharedPtr target_sub_;
  rclcpp::Subscription<TaskAssignment>::SharedPtr assign_sub_;
  rclcpp::Publisher<TaskBid>::SharedPtr bid_pub_;
  rclcpp::Publisher<RobotStatus>::SharedPtr fwd_pub_;
  rclcpp::Client<GoTo>::SharedPtr goto_client_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Bidder>());
  rclcpp::shutdown();
  return 0;
}
