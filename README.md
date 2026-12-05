# ROB320 Final Project: Cooperative Target Detection and Navigation

Technical roadmap (shared map + auction version) · 2026-11-30 · Liangzhao Chen, Yan Liang

One MBot first maps the arena with slam_toolbox. Both robots then localize on that same map with AMCL, so the map frame is the common frame. When the operator gives a target, each robot bids the A* path length on its own copy of the map; the auctioneer picks the lowest bid, and the winner follows its path and stops 0.3 m in front of the target. The code has 3 C++ nodes, 5 custom messages, 2 custom services and 17 gtests, covering all 100 rubric points plus the automated-testing extra credit. A owns the robot side (`coop_mbot`), B owns the coordination logic (`coop_control`), and the interface package `coop_interfaces` is frozen.

> For launch commands at a glance, see [docs/QUICKSTART.md](docs/QUICKSTART.md).

## Contents

1. [System overview](#system-overview)
2. [Three-phase workflow](#three-phase-workflow)
3. [What the code implements](#what-the-code-implements)
4. [Custom interfaces](#custom-interfaces-coop_interfaces)
5. [Rubric mapping](#rubric-mapping)
6. [Division of work](#division-of-work)
7. [Risks and fallbacks](#risks-and-fallbacks)

## System overview

![System structure · 3 hand-written C++ nodes, 4 cross-robot topics, 2 on-robot services](docs/system_overview.png)

Each robot runs two of our nodes (bidder, waypoint_controller) plus Nav2's AMCL; there is one auctioneer for the whole arena. Only the 4 `/coop/*` topics cross between robots, and the `go_to` service call stays on the robot, so one robot dropping out never blocks the other. Both robots use the same names for `/odom`, `/tf` and `/map`, so these must stay visible only on their own machine.

```
operator ──AddTarget srv──► auctioneer ──/coop/targets──► bidder(1)  bidder(2)
                                ▲                            │          │  cost = A* path length
                                └────────/coop/bids──────────┴──────────┘
                            auctioneer ──/coop/assignments──► winner's bidder
                                                                   │ GoTo srv (local)
                                                                   ▼
                                                        waypoint_controller ──cmd_vel──► base
                                                                   │ status (local)
                            auctioneer ◄──/coop/robot_status── bidder forwards
```

## Three-phase workflow

The demo goes from an empty arena to the winner stopped next to the target in three steps: ① is done once, ② every time the robots boot, ③ once per target.

| Phase | Who | What runs | Output / acceptance |
| --- | --- | --- | --- |
| ① Mapping (once) | One robot | The guide's lidar launch + `slam_toolbox_online_async_launch.py` + keyboard teleop around the arena; `ros2 run coop_mbot save_map.sh arena`; `scp` to the other robot | `~/maps/arena.yaml + .pgm`. Mark the map origin on the floor with tape (the robot's position and heading when SLAM started); every later start pose is measured from this mark |
| ② Localization (every boot) | Each robot | lidar launch → `localization.launch.py map:=arena.yaml start_x:=… start_y:=… start_theta:=…` (map_server + AMCL; the initial pose comes straight from parameters, no clicking in RViz) → `robot.launch.py robot_id:=N pose_source:=map cost_mode:=path` | `ros2 topic echo /robotN/status` shows `localized: true` and x/y matching the tape measure. Push the robot a few tens of centimeters first so AMCL converges |
| ③ Auction and execution (every target) | Whole arena | `coordinator.launch.py` (auctioneer, on robot1 or a laptop) → `ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.0, y: 0.5}"` | Both robots bid (A* path length if a map is loaded, otherwise straight line) → `ASSIGN target 1 -> robot 2` → winner drives its path to 0.3 m in front of the target → `target 1 DONE`. Repeat from different start poses and the winner changes accordingly |

Demo highlight: put a foam board between one robot and the target. The robot that is closer in a straight line loses because its path is longer. `TaskBid` carries both `cost` and `straight_line`, so after recording a bag we can plot the two kinds of bid against each other.

## What the code implements

The `cooperative_mbot` repo has 4 packages; `coop_perception` is empty for now and only used on Day 6. The first 6 rows below are our own code; the last 4 are integration and tooling.

| File | What it does | Key design decision |
| --- | --- | --- |
| `coop_control/src/auctioneer.cpp` (C++, written from scratch) | `add_target` server: assigns an incrementing `target_id`, stores the target, broadcasts it on `/coop/targets` (transient_local, so late-starting bidders still receive it). Every 100 ms: once bidding has been open for `bid_timeout` (1 s), picks the lowest bid from robots that are not busy with another target and have not failed this one, oldest target first, and publishes `/coop/assignments`. Subscribes to `/coop/robot_status`: winner REACHED → target DONE; winner FAILED or silent for `status_timeout` (2 s) → re-auction without that robot. No eligible bid while some robot is busy → the target stays queued and gets a new round as soon as a robot is free; while every robot is free → rebroadcast up to 5 times, then drop | The single arbiter for the whole arena, so each target goes to one robot at a time, each robot works on one target at a time, and each target is completed once. It needs no map or planner; it only compares numbers |
| `coop_control/src/bidder.cpp` (C++) | Subscribes to the local `status` and `/map`. On a target: no bid if `localized=false` or currently MOVING; with `cost_mode:=path`, runs A* on the local map to the nearest reachable point 0.3 m from the target and bids that path length; no bid if the map has no such path (straight line only until the map arrives, or with `cost_mode:=euclid`). Both kinds of cost are measured to the stop point. On an assignment to itself: puts the A* waypoints (thinned only where the straight segments stay clear of the inflated obstacles) into `GoTo.path` and calls the local `go_to`; if it has no path any more it reports FAILED. Forwards the local `status` to `/coop/robot_status` | Each robot computes its cost from information only it has (its own map, whether it is idle); only topics cross robots, service calls never leave the robot |
| `coop_control/include/coop_control/auction_core.hpp` | Pure functions: `select_winner` (lowest bid, ties go to the smaller id), `distance_cost`, `eligible_bids` (drop busy robots and robots that failed the target), `approach_point`, `heading_to`, `inflate` (inflate obstacles by the robot radius), `plan_to_standoff` (8-connected A*, no corner cutting, unknown cells treated as free, to the nearest reachable point `standoff` from the target, so the stop point is on the side the robot can reach; a robot parked inside the inflation can still leave), `smooth_waypoints` (drop waypoints only while the straight segment stays out of the inflated obstacles) | No ROS dependency; shared by bidder and auctioneer and tested directly by gtest |
| `coop_control/test/test_auction_core.cpp` | 17 gtests: winner selection ×6 (incl. NaN/inf bids ignored, multi-robot ties order-independent), eligible bids ×1, distance ×1, approach point ×2, heading ×1, A* to the stop point ×6 (exact stop point in the open, target behind a board reached from the open side, no reachable stop point, leaving from inside the inflation, already close, driven segments keep the inflation margin) | Runs with one `colcon test` command; this is the evidence for the extra credit |
| `coop_mbot/src/waypoint_controller.cpp` (C++) | `go_to` server: takes `Waypoint[] path` and replies accepted immediately. 50 Hz control loop: P control on the current waypoint (world error rotated into the body frame, kp_v=0.6, kp_t=1.2, same control law as RIX); tolerance 0.10 m for intermediate waypoints, 0.05 m for the last; speed capped at 0.2 m/s, minimum speed 0.05 m/s to overcome the dead zone of the open-loop wheels; not there after 60 s → FAILED. `pose_source:=map` looks up `map→base_link` from TF; `:=odom` subscribes to `/odom` and transforms with the `start_*` parameters. Publishes `status` at 5 Hz; `localized` = pose refreshed within the last 1 s | Serial port, timesync and `messages.hpp` all removed: the Pico already provides `/odom` and `/cmd_vel` through micro-ROS. The control law is ported from our own RIX code; everything else is new |
| `coop_mbot/scripts/fake_base.py` | Virtual base: subscribes to `cmd_vel`, integrates and publishes `odom`; `slip=0.9` simulates wheels undershooting | Lets the whole chain run on one computer without a robot |
| `coop_mbot/launch/robot.launch.py` | Everything for one robot: `robot_id`, `start_*`, `pose_source`, `cost_mode`, `fake`, `use_slam`; nodes go under `/robotN`; on a real robot `odom`/`cmd_vel` are remapped to the global topics, and the bidder's `map` is remapped to `/map` | The same code serves both robots, distinguished only by parameters |
| `coop_mbot/launch/localization.launch.py` + `config/amcl.yaml` | `nav2_map_server` + `nav2_amcl` (omnidirectional motion model `OmniMotionModel`) + lifecycle manager for auto-activation; initial pose from the `start_x/y/theta` parameters | Uses only Nav2's localization, not its navigation stack (the guide says it has not been made to work on this omni base) |
| `coop_mbot/scripts/save_map.sh` | Wraps `map_saver_cli`, saves to `~/maps/<name>` | Last step of phase ① |
| `coop_control/launch/coordinator.launch.py`, `sim.launch.py`, `scripts/mock_controller.py`, `scripts/record_bag.sh`, `scripts/analyze_bag.py` | Starts the auctioneer; starts two fake robots on one computer (`controller:=mock` uses B's mock controller, which can inject failures with `fail_targets`; `:=real` uses A's controller + fake_base; `map:=` adds a map_server); records all `/coop` topics; turns bags into one row per target (winner, bids, re-auctions, time to REACHED) | Each of us can test without hardware and without depending on the other |

## Custom interfaces (coop_interfaces)

Frozen. Changing any field requires agreement from both of us and a separate commit. All coordinates are in the map frame, in meters and radians.

| Name | Type | From → to | Scope |
| --- | --- | --- | --- |
| `/coop/targets` | TargetObservation | auctioneer → all bidders | Cross-robot |
| `/coop/bids` | TaskBid | bidder → auctioneer | Cross-robot |
| `/coop/assignments` | TaskAssignment | auctioneer → all bidders | Cross-robot |
| `/coop/robot_status` | RobotStatus | bidder forwards → auctioneer | Cross-robot |
| `/robotN/status` | RobotStatus | waypoint_controller → this robot's bidder | Local |
| `/robotN/go_to` | GoTo service | this robot's bidder calls waypoint_controller | Local |
| `/coop/add_target` | AddTarget service | operator calls the auctioneer from the command line | Machine running the auctioneer |
| `/map`, `/tf`, `/odom`, `/cmd_vel`, `/scan` | Standard messages | Between map_server, AMCL, base, lidar and controller/bidder | Local |

```
# TargetObservation.msg   a target waiting to be assigned
uint32 target_id
float64 x
float64 y
uint8 reporter_id        # 0 = given manually by the operator

# TaskBid.msg
uint8 EUCLID=0
uint8 PATH=1
uint32 target_id
uint8 robot_id
uint8 cost_type
float64 cost             # meters, lower is better
float64 straight_line    # always filled; used in the report to compare the two kinds of bid

# TaskAssignment.msg
uint32 target_id
uint8 robot_id           # winner
float64 x
float64 y

# RobotStatus.msg
uint8 IDLE=0
uint8 MOVING=1
uint8 REACHED=2
uint8 FAILED=3
uint8 robot_id
uint8 state
bool localized           # when false, the bidder does not bid
uint32 target_id
float64 x
float64 y
float64 theta

# Waypoint.msg
float64 x
float64 y
float64 theta

# GoTo.srv
uint32 target_id
Waypoint[] path          # follow the path, stop at the last point
---
bool accepted
string message

# AddTarget.srv
float64 x
float64 y
---
uint32 target_id
```

## Rubric mapping

All 100 points are covered by files already written; the gtests for extra credit are also in the repo. In the demo video, run through everything in the "How to prove it" column.

| Rubric | Points | What earns it | How to prove it in the demo |
| --- | --- | --- | --- |
| 1. Original package + at least one C++ node written from scratch + launch files | 40 | `coop_control/src/auctioneer.cpp`: auction logic unique to this project that no existing node could be adapted into. Also `bidder.cpp` (A* bidding) and `waypoint_controller.cpp` (path following; control law ported from our own RIX code, stated honestly in the report). Launch: `robot.launch.py`, `coordinator.launch.py`, `sim.launch.py` | `ros2 launch coop_control sim.launch.py` starts everything in one command; `ros2 node list` shows the auctioneer and two bidder/controller pairs |
| 2. Integrate existing ROS 2 packages | 15 | `slam_toolbox` (mapping; `robot.launch.py use_slam:=true` includes its launch); `nav2_map_server` + `nav2_amcl` (`localization.launch.py`, with our own `amcl.yaml` configuring the omni model) | Show the saved `arena.pgm`; in Foxglove, watch the AMCL particle cloud converge and the x/y in `/robotN/status` agree with the tape measure |
| 3. Custom .msg / .srv | 15 | `coop_interfaces`: 5 msgs (TargetObservation, TaskBid, TaskAssignment, RobotStatus, Waypoint) + 2 srvs (GoTo, AddTarget), all actually used between nodes | `ros2 interface show coop_interfaces/msg/TaskBid`; `ros2 topic echo /coop/bids` shows cost_type and both costs |
| 4. Topic publish / subscribe carrying meaningful information | 15 | bidder publishes `/coop/bids`, auctioneer subscribes; auctioneer publishes `/coop/targets` and `/coop/assignments`, bidder subscribes; controller publishes `status`, bidder subscribes and forwards | `ros2 topic echo /coop/assignments`: the winning robot_id changes after changing start poses |
| 5. Service client + server | 15 | **GoTo**: server in `waypoint_controller.cpp`, client in `bidder.cpp` (called after winning). **AddTarget**: server in `auctioneer.cpp`, client is the operator's command line | `ros2 service call /coop/add_target …` triggers the whole chain; the log shows `go_to target 1: accepted` |
| Extra credit: advanced feature (automated tests) | Up to 5 | `test/test_auction_core.cpp`, 17 gtests, wired into colcon with `ament_add_gtest` | `colcon test --packages-select coop_control && colcon test-result --verbose` all green |
| Extra credit: Demo Day | 5 | Depends on whether the department holds one | — |

Our answer in the report to "why an auction instead of computing distances centrally": each robot bids with information only it has (path length on its own map, whether it is localized, whether it is idle); the auctioneer needs no map or planner; adding a third robot requires no change to the auctioneer.

## Division of work

Ownership is split by package: A owns single-robot capability (`coop_mbot`, on the robot every day), B owns multi-robot coordination (`coop_control`, no robot needed before Day 4), and the two sides connect only through `coop_interfaces`. Suggested: Yan takes A and Liangzhao takes B (Yan made the RIX controller port commit); the workloads are similar and swapping is fine. Every node already has a first draft, so the work for both of us is building, reviewing, tuning on the robot and adding error handling, not writing from scratch.

| | A: robot side | B: coordination logic |
| --- | --- | --- |
| Package | `coop_mbot` | `coop_control` |
| Nodes | waypoint_controller, fake_base | auctioneer, bidder, mock_controller |
| Other | robot.launch.py, localization.launch.py + amcl.yaml, save_map.sh, arena map, cross-robot communication setup | auction_core + gtest, coordinator/sim.launch.py, record_bag.sh, data analysis script |
| How to test before the other side is done | Call `ros2 service call /robot1/go_to …` by hand, with fake_base in place of the real robot | `sim.launch.py controller:=mock` uses mock_controller in place of A's controller |
| Hardware | On the robot every day | From Day 4 |

### Together

- [ ] Day 1 morning, 1 hour: `colcon build` all three packages on one robot, get `sim.launch.py controller:=mock` + `add_target` working; freeze the interface package and merge it into main
  - Done 12-02: all three packages build on robot 1, `colcon test` 16/16 green, mock sim + `add_target` works. Still open: merge into main.
- [x] Day 2 evening, 15 minutes: full chain of `sim.launch.py` (A's controller + fake_base) working on one computer
  - Done 12-04 in Docker (B): `sim.launch.py` with A's `waypoint_controller` + `fake_base` and B's bidder/auctioneer. All runs REACHED and DONE: default starts, `r2_x:=-3.0`, three targets in a row (third queued, then done), and `cost_mode:=path` on `maps/board_demo` (4 and 8 waypoints around the board). Every stop was 0.345–0.349 m from the target: within 0.3 ± 0.1, but always about 5 cm short, because the controller stops as soon as it is within `linear_tolerance` (0.05) of the stop point.
  - For A: on the detour around the board the driven track came 0.116 m from the board, although the waypoints keep 0.18 m (`inflation_radius` 0.20). The controller turns toward the next waypoint once within `waypoint_tolerance` (0.10) of the current one and cuts the corner. With `waypoint_tolerance: 0.05` in `controller.yaml` it was 0.149 m. Suggest 0.05, and set `inflation_radius` (bidder, default 0.20) to robot radius + 0.10 m once the radius is measured.
  - A, 12-04: done. `waypoint_tolerance` 0.05 and `linear_tolerance` 0.02 in `controller.yaml` (stops ~0.32 m from the target instead of ~0.35). Sim: 3 targets REACHED with err 0.018–0.020; real robot 1: 3-waypoint `go_to` REACHED with err 0.02, no oscillation. Robot radius measured at 0.10 m, so `inflation_radius` stays at its default 0.20.
- [ ] Day 4: two-robot integration. Acceptance: both robots `localized: true` on the same map; over three sets of start poses, the winner is always the robot with the shorter path and stops 0.3 m ± 0.1 m in front of the target
- [ ] Day 5: final recording. At least 10 trials (3 with the board), record bags, log whether the assignment was correct, stopping position error, completion time, and the difference between the two kinds of bid
- [ ] Day 6: buffer. Only after Day 4 acceptance passes: B does multi-target queuing, A does AprilTag/LiDAR target detection in `coop_perception`
- [ ] Day 7: README (launch commands, rubric table), report, repo cleanup (delete the empty `coop_perception`), code freeze

### A's tasks

- [x] Day 1: on the robot, confirm `/odom`, `/cmd_vel` and `/scan` are publishing; run `ros2 run tf2_tools view_frames` and note the base frame name (`base_link` or `base_footprint`); if it is wrong, fix `amcl.yaml` and `controller.yaml`; confirm AMCL is installed with `ros2 pkg list | grep nav2_amcl`
  - Result: all three topics publish. The firmware publishes `odom → base_footprint`; the bringup launch adds `base_footprint → base_link → lidar_link`, so `base_link` is correct as long as bringup runs first. `nav2_amcl`, `nav2_map_server`, `slam_toolbox` are installed.
- [x] Day 1: cross-robot communication test: run `demo_nodes_cpp` talker/listener between the two robots, try `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` + the same `ROS_DOMAIN_ID`; settle on an approach the same day and ask the TA
  - Result: the campus Wi-Fi blocks multicast (`ros2 multicast send/receive` fails), so automatic discovery does not work. What works: `SUBNET` + `ROS_DOMAIN_ID=42` + `ROS_STATIC_PEERS=<other robot's IP>` on both robots (tested with a `/chat` topic). IPs come from DHCP and can change; check with `hostname -I`.
- [ ] Day 2: with `pose_source:=odom`, drive the real robot through 3 waypoints via `go_to`. Acceptance: each error ≤ 5 cm, no oscillation; tune `kp_v`, `max_v`, `min_v`
  - In progress: measured on robot 1 that 0.12 m/s does not move the wheels and 0.15 m/s does (all directions), so `min_v` 0.16 and `max_v` 0.25. With the old `min_v` the robot stalled short of the goal, stayed MOVING, and so ignored new targets. Re-measure after charging, and on robot 2.
  - 12-04: with the new tolerances the 3-waypoint run reaches with err 0.02 and no oscillation. Still to do: confirm the final position with a tape measure (≤ 5 cm).
- [ ] Day 2: phase ①: map the arena, `save_map.sh arena`, tape the origin, copy the map to the other robot
  - 12-04: arena mapped automatically with `ros2 launch coop_mbot fast_explore.launch.py` (slam_toolbox + `fast_explorer.py` + our `waypoint_controller`, no Nav2): it mapped the whole arena and drove back to the start; saved as `~/maps/arena.{yaml,pgm}` on robot 1. Same algorithm as the course's frontier exploration (cluster frontiers, middle point, drop goals too close to walls, shortest collision-free path to the nearest, repeat); see the header of `fast_explorer.py`. Keeps 0.20 m from walls (robot radius 0.10), stops the robot if it makes no progress for 8 s. Still to do: copy the map to robot 2. Teleop mapping still works as a fallback.
- [ ] Day 3: phase ②: get `localization.launch.py` working, and `go_to` still reaches points accurately with `pose_source:=map`. Acceptance: `localized: true`; starting from two known points on the map and driving to the same target, the stopping positions differ by ≤ 10 cm
- [ ] Day 3: set up cross-robot communication using the chosen approach; `echo /coop/robot_status` works on the other robot
- [ ] Day 3: two-robot view: a small node in `coop_mbot` that turns `/coop/robot_status`, `/coop/targets` and `/coop/assignments` into Foxglove markers (one arrow per robot, a dot per target, a line from winner to target), so one Foxglove window shows robot 1's map and lidar with both robots and the auction on top. Build and test it in `sim.launch.py` first; on hardware it only uses the `/coop/*` topics
- [ ] Day 4 (before integration): ROS domains. The MBot driver is the micro-ROS agent (`mbot-microros-agent.service`, systemd), and the Pico firmware sets its domain, so it stays in domain 0 and can't easily be moved. If the `robot.launch.py` terminal uses `ROS_DOMAIN_ID=42`, the controller can't reach the driver's `/cmd_vel` and `/odom`. Planned fix: run everything on each robot in domain 0 with `LOCALHOST` (as in single-robot tests), and run `domain_bridge` (`sudo apt install ros-jazzy-domain-bridge`) on each robot to copy only the four `/coop/*` topics between local domain 0 and domain 42, which uses `SUBNET` + `ROS_STATIC_PEERS`. That matches the "only `/coop/*` crosses" rule, and one Foxglove bridge in domain 0 then sees the map and both robots' `/coop/*` traffic. Test it in sim first
  - Tested 12-04 in Docker (B) with `coop_control/config/coop_bridge.yaml` (the same file on both robots: bids and robot_status go local → 42, targets and assignments 42 → local): two fake robots in separate local domains, auctioneer in domain 42. Domain 42 carried only the four `/coop/*` topics and neither robot saw the other's `/odom`, `/cmd_vel` or status; auctions crossed fine (each robot won the target it was closer to, both DONE). Killing robot 2's bridge mid-drive made the auctioneer re-auction to robot 1 after 2 s, but robot 2 still finished the target on its own, so both robots went there: a robot that loses the network cannot be stopped (known limitation). Not testable in Docker: the cross-Pi part (bridge process with `SUBNET` + `ROS_STATIC_PEERS`, `robot.launch.py` terminals with `LOCALHOST`). `click_to_target.py` calls `/coop/add_target`, so it must run in domain 42 and `/clicked_point` would need bridging from domain 0 too.
  - Two-robot view, tested 12-04 in Docker (B): with `coop_viz` in robot 1's local domain the markers showed only robot 1, and target 1 stayed "-> R2" after robot 2 finished it, because robot 2's `/coop/robot_status` and bids only go local → 42. Fix: run `coop_viz` in domain 42, where all four topics meet; `coop_bridge.yaml` now also copies `/coop/markers` 42 → local, so a Foxglove in either robot's domain 0 shows both robots and every target.
  - Map sharing, tested 12-04 in Docker (B): robot 2 runs no map_server and gets robot 1's map over ROS 2 instead of `scp`. Robot 1 runs a second bridge with `coop_map_share.yaml` (local `/map` → `/coop/map` in 42), robot 2 with `coop_map_receive.yaml` (`/coop/map` → its local `/map`); the two files must not both run on one robot, or the map loops back. `/map` stays transient_local through both bridges. Results on `maps/board_demo`: robot 2 bid the path cost (1.805, beating robot 1's 2.786) whether it started before robot 1 (it waited 10 s with no map, then got it the moment robot 1 came up) or after; once delivered, robot 2's bridge keeps a copy, so killing everything on robot 1 and restarting robot 2's nodes still gave robot 2 the map. Not tested: AMCL on robot 2 waiting for the bridged `/map` (no AMCL in the sim). For A: `localization.launch.py` needs an option to start AMCL without map_server on robot 2.
- [x] Extra: `click_to_target.py`: click a point (`/clicked_point`) or pose (`/goal_pose`) in Foxglove or RViz to call `/coop/add_target`. Clicks outside the `map` frame are ignored (`-p frame:=odom` for testing before there is a map)

### B's tasks

- [x] Day 1: `colcon test` all green; understand `auction_core.hpp` and `auctioneer.cpp`; add 2 edge-case tests of your own for `select_winner`
  - Done 12-04 (Docker, Jazzy): `colcon test` 18/18 green. Added `IgnoresNonFiniteCosts` and `MultiRobotTieIsOrderIndependent`. The first one caught a bug: a NaN bid (e.g. from a broken AMCL/TF pose) that arrived first won the auction, because every comparison with NaN is false. `select_winner` now skips non-finite costs; if every bid is invalid there is no winner and the auctioneer rebroadcasts as usual.
- [x] Day 2: `sim.launch.py controller:=mock`: the winner changes with start pose, ties go to the smaller id, 3 targets added in a row all complete
  - Done 12-04 (Docker): default starts → robot 2, `r2_x:=-3.0` → robot 1, target (1, 0) ties at 0.700 → robot 1, three targets 0.3 s apart all DONE. The third one only completed because mock robots arrive in 3 s; it got no bids for two rebroadcasts while both robots were MOVING (see Day 3).
- [x] Day 2: start `nav2_map_server` with any map and check that `cost_mode:=path` A* bids and the waypoints in `GoTo.path` are reasonable; tune `inflation_radius`, `waypoint_stride`
  - Done 12-04 in sim with `maps/board_demo` (`sim.launch.py ... cost_mode:=path map:=...`, see QUICKSTART). Robot 1 at (0, 0), robot 2 at (3.6, 0.6), target (1.6, 0) behind the board: euclid → robot 1 (1.300 vs 1.788), path → robot 2 (1.805 vs 2.786).
  - Two bugs found and fixed. (1) Target right behind the board: the stop point on robot 1's straight line fell inside the inflated board, A* failed, the bidder fell back to the straight line and won with 1.000 against a real path of 2.507, then drove into the board. A* now plans to the nearest reachable point 0.3 m from the target, and with a map there is no straight-line fallback (no path → no bid). (2) Fixed-stride downsampling cut the corner of the board: the driven segment passed 0.10 m from it with `inflation_radius` 0.20. Waypoints are now dropped only while the segment stays out of the inflated cells; the closest segment is now about 0.18 m. Also: euclid and path costs are both measured to the stop point, and the last waypoint is the exact stop point, not a cell centre.
  - Kept `inflation_radius` 0.20 and `waypoint_stride` 10 (now the maximum spacing, 0.5 m). Re-check on the real arena map on Day 3: if the robot brushes walls, raise `inflation_radius` to robot radius + 0.10 m.
- [x] Day 3: test failure paths: kill a bidder and watch the rebroadcast; make mock report FAILED and watch the re-auction; add a target while both robots are MOVING and watch the queuing behavior
  - Seen on robot 1 (12-02): a target added while the only robot is MOVING gets no bids (`bid_when_busy` is false), and the auctioneer gives up after 5 rebroadcasts (~6 s), so the target is lost rather than queued. Also, a target that FAILED is re-auctioned with no limit and can go back to the same robot that just failed it
  - Done 12-04 in sim (mock robots). Fixed in `auctioneer.cpp`: a target with no bids while a robot is busy stays queued (re-auctioned as soon as a robot is free) instead of being dropped; a robot that FAILED a target is never given it again, and if every robot failed it the target is dropped after 5 rebroadcasts; a robot is never assigned two targets at once (before, two targets in one window could both go to the cheapest robot and one stayed ASSIGNED forever); a winner silent for 2 s loses the target. In `bidder.cpp`: it only acts on assignments for targets it bid on (a restarted bidder used to re-run old latched assignments) and reports FAILED when `go_to` is missing or rejects.
  - Results: 10 s per target, 3 targets in a row → the third waits in the queue and is done; robot 2 fails → robot 1 takes it; both fail → dropped after 5 tries; robot 2's bidder killed while driving → robot 1 takes it after 2 s; two targets in the same window with robot 1 cheapest for both → one each.
- [x] Day 3: write `analyze_bag.py`: read `/coop/bids` and `/coop/assignments` from a bag and output, per trial, the winner, both costs, and the time from add_target to REACHED
  - Done 12-04: `ros2 run coop_control analyze_bag.py trial_01 [trial_02 ...] [--csv out.csv]`, one row per target, also flags re-auctions, which robots failed, and whether the path bid overruled the straight line. Checked on sim bags (board demo → robot 2 wins on path, flagged).
- [ ] From Day 4: responsible for logging and recording bags during integration

### Decoupling rules

- Directory = ownership: A only edits `coop_mbot/`, B only edits `coop_control/`.
- Changes to `coop_interfaces` need agreement from both of us and a separate commit.
- At the end of each day, main must build and `sim.launch.py` must run.
- Three fixed meetings: Day 1 morning, Day 2 evening, Day 4 integration.
- No new features after Day 4 unless the required parts are already recorded.

## Risks and fallbacks

Every risk has a fallback that changes only parameters, not code; even if all of them trigger, we still get full rubric points.

| Risk | When we find out | Fallback |
| --- | --- | --- |
| Cross-robot communication doesn't work (the guide says ROS on the robot only talks to itself by default). Update 12-02: multicast is blocked on campus Wi-Fi, but `ROS_STATIC_PEERS` works | Day 1 | One real robot + `robot.launch.py robot_id:=2 fake:=true` on the same Pi; auction logic, services and messages are all demonstrated as usual |
| AMCL doesn't converge or drifts (omni base, 7 Hz lidar, open-loop odometry) | Day 3 | `pose_source:=odom` + tape-measured `start_x/y/theta`; the map is used only for display and A* (A* on odom poses still works over short distances) |
| Frame name is not `base_link` | Day 1 | Change `base_frame_id` in `amcl.yaml` and `base_frame` in `controller.yaml` |
| `nav2_amcl` not installed or doesn't work well | Day 1 | `slam_toolbox` in localization mode loading the saved serialized map, which also publishes `map→odom`; failing that, the row above |
| Two Pis running lidar + AMCL drain the battery; low voltage drops data | Day 4 | Start with fully charged batteries; don't open Foxglove before the demo; reduce AMCL particles to 300–800 |
| Open-loop wheels are inaccurate, oscillation at the goal | Day 2 | Relax `linear_tolerance` to 0.08, lower `kp_v`, raise `min_v` |
| A* paths hug walls | Day 2 | Increase `inflation_radius` (robot radius + 10 cm) |
| Camera unreliable (the guide says so itself) | — | Targets are given by the operator via `add_target` by default; automatic detection only on Day 6 if there is time |

Minimum deliverable (all of the above triggered): one real robot + one virtual robot, odom localization, straight-line bids, targets given by hand. That still has 3 C++ nodes, 7 custom interfaces, topics, services, a map built with slam_toolbox, and gtests.
