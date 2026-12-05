// auctioneer.cpp  (owner: B)  -- the one node written entirely from scratch.
//
// Single auctioneer for the whole field. Guarantees each target is assigned to
// exactly one robot at a time and completed once, and that a robot works on one target at a time.
//
//   service     /coop/add_target     coop_interfaces/AddTarget   operator adds a target
//   publishes   /coop/targets        coop_interfaces/TargetObservation  (transient_local)
//   subscribes  /coop/bids           coop_interfaces/TaskBid
//   publishes   /coop/assignments    coop_interfaces/TaskAssignment   (transient_local)
//   subscribes  /coop/robot_status   coop_interfaces/RobotStatus      (forwarded by bidders)
//
// Target life cycle:
//   OPEN ──(bid_timeout, ≥1 eligible bid)──► ASSIGNED ──(REACHED)──► DONE
//    ▲  │                                       │ FAILED or robot silent for status_timeout:
//    │  │ no eligible bid: rebroadcast           │ re-auction without that robot
//    │  │  - some robot busy: just wait (queue)  │
//    │  │  - all robots free: count, DROPPED     │
//    └──┴─────── after max_rebroadcasts ◄───────┘
// Eligible = not busy with another ASSIGNED target and has not failed this target.
// OPEN targets are closed in id order, so the oldest target gets a free robot first. When a
// robot finishes or drops a target, queued targets get a fresh bidding round right away.

#include <chrono>
#include <map>
#include <memory>
#include <set>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "coop_control/auction_core.hpp"
#include "coop_interfaces/msg/robot_status.hpp"
#include "coop_interfaces/msg/target_observation.hpp"
#include "coop_interfaces/msg/task_assignment.hpp"
#include "coop_interfaces/msg/task_bid.hpp"
#include "coop_interfaces/srv/add_target.hpp"

using namespace std::chrono_literals;
using coop_interfaces::msg::RobotStatus;
using coop_interfaces::msg::TargetObservation;
using coop_interfaces::msg::TaskAssignment;
using coop_interfaces::msg::TaskBid;
using coop_interfaces::srv::AddTarget;

class Auctioneer : public rclcpp::Node {
public:
  Auctioneer() : Node("auctioneer") {
    bid_timeout_      = declare_parameter<double>("bid_timeout", 1.0);
    max_rebroadcasts_ = declare_parameter<int>("max_rebroadcasts", 5);     // while every robot is free
    status_timeout_   = declare_parameter<double>("status_timeout", 2.0);  // winner silent -> lost

    // transient_local: a bidder that starts late still receives open targets/assignments
    auto latched = rclcpp::QoS(10).transient_local().reliable();
    target_pub_ = create_publisher<TargetObservation>("/coop/targets", latched);
    assign_pub_ = create_publisher<TaskAssignment>("/coop/assignments", latched);
    bid_sub_    = create_subscription<TaskBid>("/coop/bids", 50,
                    std::bind(&Auctioneer::bid_cb, this, std::placeholders::_1));
    status_sub_ = create_subscription<RobotStatus>("/coop/robot_status", 50,
                    std::bind(&Auctioneer::status_cb, this, std::placeholders::_1));
    add_srv_    = create_service<AddTarget>("/coop/add_target",
                    std::bind(&Auctioneer::add_target_cb, this,
                              std::placeholders::_1, std::placeholders::_2));
    timer_ = create_wall_timer(100ms, std::bind(&Auctioneer::tick, this));
    RCLCPP_INFO(get_logger(), "auctioneer ready (bid_timeout %.1fs)", bid_timeout_);
  }

private:
  enum class Phase { OPEN, ASSIGNED, DONE, DROPPED };
  struct Target {
    double x, y;
    Phase phase = Phase::OPEN;
    rclcpp::Time opened, assigned;
    int rebroadcasts = 0;          // counted only while no robot is busy
    std::vector<coop_control::Bid> bids;
    uint8_t winner = 0;
    std::set<uint8_t> failed_by;   // robots that failed this target: never assigned it again
  };

  // ---- operator adds a target ----
  void add_target_cb(const std::shared_ptr<AddTarget::Request> req,
                     std::shared_ptr<AddTarget::Response> res) {
    const uint32_t id = next_id_++;
    Target t; t.x = req->x; t.y = req->y; t.opened = now();
    targets_[id] = t;
    broadcast(id);
    res->target_id = id;
    RCLCPP_INFO(get_logger(), "target %u added at (%.2f, %.2f)", id, req->x, req->y);
  }

  void broadcast(uint32_t id) {
    auto &t = targets_[id];
    TargetObservation m;
    m.target_id = id; m.x = t.x; m.y = t.y; m.reporter_id = 0;
    target_pub_->publish(m);
    t.opened = now();
    t.bids.clear();
    t.phase = Phase::OPEN;
  }

  // ---- bids ----
  void bid_cb(const TaskBid::SharedPtr b) {
    auto it = targets_.find(b->target_id);
    if (it == targets_.end() || it->second.phase != Phase::OPEN) return;
    auto &bids = it->second.bids;
    for (auto &x : bids) if (x.robot_id == b->robot_id) { x.cost = b->cost; return; }  // update
    bids.push_back({b->robot_id, b->cost});
    RCLCPP_INFO(get_logger(), "bid: robot %u -> target %u, cost %.3f (%s, straight %.3f)", b->robot_id,
                b->target_id, b->cost, b->cost_type == TaskBid::PATH ? "path" : "euclid", b->straight_line);
  }

  std::set<uint8_t> busy_robots() const {
    std::set<uint8_t> busy;
    for (const auto &[id, t] : targets_) if (t.phase == Phase::ASSIGNED) busy.insert(t.winner);
    return busy;
  }

  // Take the target away from its winner and auction it again without that robot.
  void reauction(uint32_t id, const char *why) {
    auto &t = targets_[id];
    RCLCPP_WARN(get_logger(), "target %u: robot %u %s, re-auction without it", id, t.winner, why);
    t.failed_by.insert(t.winner);
    t.rebroadcasts = 0;
    broadcast(id);
    reopen_queued();
  }

  // A robot just became free: start a new bidding round for every queued target, so it can bid
  // now (robots do not bid while MOVING, so the current round has no bids from it).
  void reopen_queued() {
    for (auto &[id, t] : targets_) if (t.phase == Phase::OPEN) broadcast(id);
  }

  void tick() {
    const auto t_now = now();

    // 1. watch running assignments
    for (auto &[id, t] : targets_) {
      if (t.phase != Phase::ASSIGNED) continue;
      auto seen = last_seen_.find(t.winner);
      const rclcpp::Time last = (seen != last_seen_.end() && seen->second > t.assigned) ? seen->second : t.assigned;
      if ((t_now - last).seconds() > status_timeout_) reauction(id, "went silent");
    }

    // 2. close auctions whose window has passed, oldest target first
    for (auto &[id, t] : targets_) {
      if (t.phase != Phase::OPEN) continue;
      if ((t_now - t.opened).seconds() < bid_timeout_) continue;

      auto busy = busy_robots();
      std::set<uint8_t> excluded = busy;
      excluded.insert(t.failed_by.begin(), t.failed_by.end());
      auto w = coop_control::select_winner(coop_control::eligible_bids(t.bids, excluded));
      if (!w) {
        if (!busy.empty()) {   // a robot will be free later: keep the target queued
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                               "target %u: queued, waiting for a free robot (%zu busy)", id, busy.size());
          broadcast(id);
        } else if (t.rebroadcasts++ < max_rebroadcasts_) {
          RCLCPP_WARN(get_logger(), "target %u: no eligible bids, rebroadcast %d", id, t.rebroadcasts);
          broadcast(id);
        } else {
          RCLCPP_ERROR(get_logger(), "target %u: no robot can take it after %d tries, dropped", id, max_rebroadcasts_);
          t.phase = Phase::DROPPED;
        }
        continue;
      }
      t.phase = Phase::ASSIGNED;
      t.winner = w->robot_id;
      t.assigned = t_now;
      TaskAssignment a;
      a.target_id = id; a.robot_id = w->robot_id; a.x = t.x; a.y = t.y;
      assign_pub_->publish(a);
      RCLCPP_INFO(get_logger(), "ASSIGN target %u -> robot %u (cost %.3f, %zu bids)",
                  id, w->robot_id, w->cost, t.bids.size());
    }
  }

  // ---- execution feedback ----
  void status_cb(const RobotStatus::SharedPtr s) {
    last_seen_[s->robot_id] = now();
    auto it = targets_.find(s->target_id);
    if (it == targets_.end() || it->second.phase != Phase::ASSIGNED) return;
    auto &t = it->second;
    if (t.winner != s->robot_id) return;
    if (s->state == RobotStatus::REACHED) {
      t.phase = Phase::DONE;
      RCLCPP_INFO(get_logger(), "*** target %u DONE by robot %u ***", s->target_id, s->robot_id);
      reopen_queued();
    } else if (s->state == RobotStatus::FAILED) {
      reauction(s->target_id, "FAILED");
    }
  }

  double bid_timeout_;
  int max_rebroadcasts_;
  double status_timeout_;
  std::map<uint8_t, rclcpp::Time> last_seen_;
  uint32_t next_id_ = 1;
  std::map<uint32_t, Target> targets_;

  rclcpp::Publisher<TargetObservation>::SharedPtr target_pub_;
  rclcpp::Publisher<TaskAssignment>::SharedPtr assign_pub_;
  rclcpp::Subscription<TaskBid>::SharedPtr bid_sub_;
  rclcpp::Subscription<RobotStatus>::SharedPtr status_sub_;
  rclcpp::Service<AddTarget>::SharedPtr add_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Auctioneer>());
  rclcpp::shutdown();
  return 0;
}
