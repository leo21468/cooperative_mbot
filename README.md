# Robot Taxi Dispatch: two MBots bid for each target

ROB 320 Final Project · Group 4 · Yan Liang, Liangzhao Chen

Two MBot Omni robots share one map of the arena. When the operator clicks a target on the map, each robot plans a path to it with A* and bids the path length. An auctioneer gives the target to the lowest bid, and the winner drives there. A robot that is closer in a straight line but behind a wall loses to the one with the shorter route.

The repository holds three ROS 2 (Jazzy) packages that we wrote: 3 C++ nodes, 5 Python nodes, 5 custom messages, 2 custom services and 7 launch files.

## Contents

- [System overview](#system-overview)
- [Repository layout](#repository-layout)
- [How the code meets each requirement](#how-the-code-meets-each-requirement)
  - [1. Original ROS 2 package](#1-original-ros-2-package)
  - [2. ROS 2 package integration](#2-ros-2-package-integration)
  - [3. Custom interface types](#3-custom-interface-types)
  - [4. Topic communication](#4-topic-communication)
  - [5. ROS 2 services](#5-ros-2-services)
- [Node reference](#node-reference)
- [Running on the robots](#running-on-the-robots)

## System overview

The demo has two stages. Robot 1 first maps the arena on its own and sends the map to robot 2. Then both robots localize on that map and take part in the auction.

### Stage 1: mapping

![How the nodes talk during mapping](docs/arch_mapping.png)

Robot 1 explores the arena without an operator. `slam_toolbox` builds the map from the lidar. Our [`fast_explorer`](coop_mbot/scripts/fast_explorer.py) picks the next unexplored frontier on that map and sends a path to our [`waypoint_controller`](coop_mbot/src/waypoint_controller.cpp) through the `go_to` service. When no frontier is left, the map is saved to a file and [`map_share`](coop_mbot/scripts/map_share.py) publishes it on `/coop/map` for robot 2, which saves its own copy.

### Stage 2: auction

![How the nodes talk during the auction](docs/arch_auction.png)

Both robots localize on the shared map with Nav2 AMCL, so a pose means the same place on either robot. One round goes like this:

1. The operator clicks a point in Foxglove. [`click_to_target`](coop_mbot/scripts/click_to_target.py) calls the `/coop/add_target` service.
2. The [`auctioneer`](coop_control/src/auctioneer.cpp) gives the target an id and publishes it on `/coop/targets`.
3. Each [`bidder`](coop_control/src/bidder.cpp) runs A* on its map and publishes the path length on `/coop/bids`.
4. After 1 s the auctioneer picks the lowest bid and publishes the winner on `/coop/assignments`.
5. The winning bidder calls `go_to` on its own [`waypoint_controller`](coop_mbot/src/waypoint_controller.cpp), which drives the path.
6. The controller reports `REACHED` or `FAILED`. The bidder forwards it on `/coop/robot_status`, and the auctioneer marks the target done or auctions it again without that robot.

### What we wrote and what we reused

| We wrote | Role |
| --- | --- |
| `auctioneer` (C++) | Runs the auction and tracks every target until it is done |
| `bidder` + A* (C++) | Computes one robot's bid and turns a win into a path |
| `waypoint_controller` (C++) | Drives the omni base along a path |
| `fast_explorer` (Python) | Frontier exploration for automatic mapping |
| `map_share` (Python) | Sends the finished map from robot 1 to robot 2 |
| `localize_wander` (Python) | Small moves that help AMCL find the robot without an initial pose |
| `click_to_target`, `coop_viz` (Python) | Operator station: click a target, see robots and bids as markers |

| We reused | Role |
| --- | --- |
| `slam_toolbox` | Builds the map during stage 1 |
| Nav2 `map_server` + `amcl` | Localizes each robot on the shared map |
| `domain_bridge` | Lets only the `/coop/*` topics cross between the robots |
| `foxglove_bridge` | Shows the map and takes the operator's clicks |
| MBot lidar and motor drivers | `/scan`, `/odom`, `/cmd_vel` |

### Two ROS domains

Both robots use the same topic names (`/cmd_vel`, `/odom`, `/map`, `/tf`). To keep one robot's controller from driving the other robot's motors, each robot's own nodes run in domain 0 with discovery limited to localhost. The auction runs in a separate shared domain 42. A `domain_bridge` on each robot copies only the topics listed in [coop_bridge.yaml](coop_control/config/coop_bridge.yaml) between the two domains. Services are not bridged: `go_to` always stays on the robot.

## Repository layout

```
cooperative_mbot/
├── coop_interfaces/     custom messages and services, used by both other packages
├── coop_control/        the auction: who gets which target
├── coop_mbot/           the robot: mapping, localization, driving, operator station
└── docs/                diagrams and the robot runbook
```

### [coop_interfaces/](coop_interfaces/)

| File | Contents |
| --- | --- |
| [msg/TargetObservation.msg](coop_interfaces/msg/TargetObservation.msg) | A target waiting to be assigned |
| [msg/TaskBid.msg](coop_interfaces/msg/TaskBid.msg) | One robot's bid on one target |
| [msg/TaskAssignment.msg](coop_interfaces/msg/TaskAssignment.msg) | The winner of a target |
| [msg/RobotStatus.msg](coop_interfaces/msg/RobotStatus.msg) | A robot's state, pose and current target |
| [msg/Waypoint.msg](coop_interfaces/msg/Waypoint.msg) | One pose on a path |
| [srv/AddTarget.srv](coop_interfaces/srv/AddTarget.srv) | Operator adds a target, gets its id back |
| [srv/GoTo.srv](coop_interfaces/srv/GoTo.srv) | Drive along a path of waypoints |

### [coop_control/](coop_control/)

| File | Contents |
| --- | --- |
| [src/auctioneer.cpp](coop_control/src/auctioneer.cpp) | C++ node: the auction and the life cycle of each target |
| [src/bidder.cpp](coop_control/src/bidder.cpp) | C++ node: bids for one robot, sends the winning path to the controller |
| [include/coop_control/auction_core.hpp](coop_control/include/coop_control/auction_core.hpp) | Winner selection, A* on an occupancy grid, waypoint smoothing (no ROS inside) |
| [launch/coop.launch.py](coop_control/launch/coop.launch.py) | Everything for one robot in the auction stage |
| [launch/coordinator.launch.py](coop_control/launch/coordinator.launch.py) | The auctioneer alone |
| [config/coop_bridge.yaml](coop_control/config/coop_bridge.yaml) | Which topics cross between the robots |
| [scripts/add_target.sh](coop_control/scripts/add_target.sh) | Add a target from the command line |
| [scripts/record_bag.sh](coop_control/scripts/record_bag.sh), [scripts/analyze_bag.py](coop_control/scripts/analyze_bag.py) | Record an auction and print one row per target |
| [scripts/pose_sample.py](coop_control/scripts/pose_sample.py) | Average the robot's map pose, to check localization against a tape measure |

### [coop_mbot/](coop_mbot/)

| File | Contents |
| --- | --- |
| [src/waypoint_controller.cpp](coop_mbot/src/waypoint_controller.cpp) | C++ node: path follower for the omni base |
| [scripts/fast_explorer.py](coop_mbot/scripts/fast_explorer.py) | Node: frontier exploration |
| [scripts/map_share.py](coop_mbot/scripts/map_share.py) | Node: send or receive the saved map |
| [scripts/localize_wander.py](coop_mbot/scripts/localize_wander.py) | Node: spin and step until AMCL converges |
| [scripts/click_to_target.py](coop_mbot/scripts/click_to_target.py) | Node: Foxglove click to `add_target` call |
| [scripts/coop_viz.py](coop_mbot/scripts/coop_viz.py) | Node: markers for robots, targets, bids and winners |
| [scripts/coop.sh](coop_mbot/scripts/coop.sh) | One command per machine for the whole demo |
| [scripts/save_map.sh](coop_mbot/scripts/save_map.sh) | Save the current SLAM map by hand |
| [launch/fast_explore.launch.py](coop_mbot/launch/fast_explore.launch.py) | Stage 1 on robot 1: SLAM + controller + explorer + map sender |
| [launch/map_receive.launch.py](coop_mbot/launch/map_receive.launch.py) | Stage 1 on robot 2: receive and save the map |
| [launch/localization.launch.py](coop_mbot/launch/localization.launch.py) | Nav2 map_server + AMCL on the shared map |
| [launch/robot.launch.py](coop_mbot/launch/robot.launch.py) | One robot's controller and bidder under `/robot<N>` |
| [launch/station.launch.py](coop_mbot/launch/station.launch.py) | Operator station: auctioneer, click node, markers, Foxglove bridge |
| [config/controller.yaml](coop_mbot/config/controller.yaml) | Controller gains, speed limits and tolerances |
| [config/amcl.yaml](coop_mbot/config/amcl.yaml) | AMCL parameters for the omni base |

## How the code meets each requirement

### 1. Original ROS 2 package

We wrote three packages. Two of them contain C++ nodes written from scratch.

**C++ nodes**

| Node | Package | What it does | Where to look |
| --- | --- | --- | --- |
| `auctioneer` | `coop_control` | Takes targets from the operator, collects bids for 1 s, assigns each target to the lowest eligible bid, and follows it until a robot reports it reached. | [whole file](coop_control/src/auctioneer.cpp) · [auction loop `tick()`](coop_control/src/auctioneer.cpp#L110-L153) |
| `bidder` | `coop_control` | One per robot. Plans a path to each new target and bids its length. On a win it sends the path to the controller. | [whole file](coop_control/src/bidder.cpp) · [bidding](coop_control/src/bidder.cpp#L91-L110) · [winning](coop_control/src/bidder.cpp#L112-L151) |
| `waypoint_controller` | `coop_mbot` | Follows a list of waypoints in the map frame with a proportional controller and reports its state. | [whole file](coop_mbot/src/waypoint_controller.cpp) · [control loop](coop_mbot/src/waypoint_controller.cpp#L135-L195) |

Project-specific logic inside these nodes:

- **Target life cycle** in the auctioneer: a target is `OPEN`, `ASSIGNED`, `DONE` or `DROPPED` ([state](coop_control/src/auctioneer.cpp#L45-L54)). A robot never holds two targets at once. A target that arrives while every robot is busy waits in a queue ([queueing](coop_control/src/auctioneer.cpp#L130-L143)). If the winner reports `FAILED` or goes silent for 2 s, the target is auctioned again without that robot ([`reauction()`](coop_control/src/auctioneer.cpp#L95-L102)).
- **Winner selection**: lowest cost wins, ties go to the smaller robot id, and NaN or infinite bids are ignored ([`select_winner()`](coop_control/include/coop_control/auction_core.hpp#L25-L36)).
- **A\* path planning** on the occupancy grid: walls are inflated by the robot radius plus a margin ([`inflate()`](coop_control/include/coop_control/auction_core.hpp#L79-L95)), the search is 8-connected and does not cut corners ([`astar()`](coop_control/include/coop_control/auction_core.hpp#L98-L138)), and the cell path is reduced to a few waypoints that still keep the wall margin ([`smooth_waypoints()`](coop_control/include/coop_control/auction_core.hpp#L170-L190)). [`plan_path()`](coop_control/include/coop_control/auction_core.hpp#L197-L229) ties these together and returns both the waypoints and the cost to bid.
- **No path, no bid**: when the map shows no route to the target, the bidder stays silent, so a robot behind a wall cannot win with a short straight line ([`plan()`](coop_control/src/bidder.cpp#L77-L88)).
- **Omni control law**: the position error in the map frame is rotated into the robot's body frame, then clamped to a maximum speed and raised to a minimum speed, because the wheels do not turn below about 0.15 m/s ([control law](coop_mbot/src/waypoint_controller.cpp#L181-L194)).
- **Stale pose safety**: the controller stops when its pose is older than 1 s and reports `FAILED` after 3 s, so the auctioneer can give the target to the other robot ([pose check](coop_mbot/src/waypoint_controller.cpp#L140-L158)).

**Launch files**

| Launch file | Starts |
| --- | --- |
| [coop.launch.py](coop_control/launch/coop.launch.py) | One robot for the auction: lidar bringup, [localization](coop_control/launch/coop.launch.py#L63-L67), [controller + bidder](coop_control/launch/coop.launch.py#L68-L70), [domain_bridge](coop_control/launch/coop.launch.py#L73-L76), and on robot 1 the [auctioneer](coop_control/launch/coop.launch.py#L77-L78) and operator station |
| [robot.launch.py](coop_mbot/launch/robot.launch.py) | [`waypoint_controller` and `bidder`](coop_mbot/launch/robot.launch.py#L26-L32) in the `/robot<N>` namespace |
| [fast_explore.launch.py](coop_mbot/launch/fast_explore.launch.py) | Mapping on robot 1: slam_toolbox, `waypoint_controller`, `fast_explorer`, `map_share` |
| [localization.launch.py](coop_mbot/launch/localization.launch.py) | Nav2 `map_server`, `amcl` and their lifecycle manager |
| [station.launch.py](coop_mbot/launch/station.launch.py) | `auctioneer`, `click_to_target`, `coop_viz`, `foxglove_bridge` |
| [map_receive.launch.py](coop_mbot/launch/map_receive.launch.py) | `map_share` in receive mode on robot 2 |
| [coordinator.launch.py](coop_control/launch/coordinator.launch.py) | The `auctioneer` alone |

Build rules: [coop_control/CMakeLists.txt](coop_control/CMakeLists.txt), [coop_mbot/CMakeLists.txt](coop_mbot/CMakeLists.txt).

### 2. ROS 2 package integration

| Existing package | How we use it | Where |
| --- | --- | --- |
| **slam_toolbox** | Builds the arena map while robot 1 explores. Our explorer reads its `/map`, and our controller drives on its `map → base_link` transform. | Included in [fast_explore.launch.py](coop_mbot/launch/fast_explore.launch.py#L31-L32); `/map` consumed in [fast_explorer.py](coop_mbot/scripts/fast_explorer.py#L169) |
| **Nav2 `map_server`** | Loads the saved arena map and publishes `/map` for the bidder's A*. | [localization.launch.py](coop_mbot/launch/localization.launch.py#L17-L18); consumed in [bidder.cpp](coop_control/src/bidder.cpp#L64-L70) |
| **Nav2 `amcl`** | Localizes each robot on the shared map. We configure it for the omni motion model and call its global localization service when the start pose is unknown. | [localization.launch.py](coop_mbot/launch/localization.launch.py#L19-L24) · [amcl.yaml](coop_mbot/config/amcl.yaml) · TF read in [waypoint_controller.cpp](coop_mbot/src/waypoint_controller.cpp#L91-L102) · global localization in [coop.sh](coop_mbot/scripts/coop.sh#L187-L204) with [localize_wander.py](coop_mbot/scripts/localize_wander.py) |
| **Nav2 `lifecycle_manager`** | Configures and activates `map_server` and `amcl`. | [localization.launch.py](coop_mbot/launch/localization.launch.py#L25-L27) |
| **domain_bridge** | Copies only the `/coop/*` topics between each robot's local domain 0 and the shared domain 42. | [coop.launch.py](coop_control/launch/coop.launch.py#L73-L76) · [coop_bridge.yaml](coop_control/config/coop_bridge.yaml) |
| **foxglove_bridge** | Operator view: shows the map and markers, and publishes the clicked point. | [station.launch.py](coop_mbot/launch/station.launch.py#L29-L30) |

### 3. Custom interface types

All seven types live in [coop_interfaces/](coop_interfaces/) and are generated in its [CMakeLists.txt](coop_interfaces/CMakeLists.txt#L7-L15).

| Type | Fields | Sent by | Received by |
| --- | --- | --- | --- |
| [TargetObservation.msg](coop_interfaces/msg/TargetObservation.msg) | `target_id`, `x`, `y`, `reporter_id` | [auctioneer](coop_control/src/auctioneer.cpp#L67-L75) | [bidder](coop_control/src/bidder.cpp#L91-L110) |
| [TaskBid.msg](coop_interfaces/msg/TaskBid.msg) | `target_id`, `robot_id`, `cost_type`, `cost`, `straight_line` | [bidder](coop_control/src/bidder.cpp#L102-L106) | [auctioneer](coop_control/src/auctioneer.cpp#L78-L86) |
| [TaskAssignment.msg](coop_interfaces/msg/TaskAssignment.msg) | `target_id`, `robot_id`, `x`, `y` | [auctioneer](coop_control/src/auctioneer.cpp#L147-L149) | [bidder](coop_control/src/bidder.cpp#L112-L151) |
| [RobotStatus.msg](coop_interfaces/msg/RobotStatus.msg) | `robot_id`, `state` (IDLE, MOVING, REACHED, FAILED), `localized`, `target_id`, `x`, `y`, `theta` | [waypoint_controller](coop_mbot/src/waypoint_controller.cpp#L199-L206) | [bidder](coop_control/src/bidder.cpp#L55-L62), [auctioneer](coop_control/src/auctioneer.cpp#L156-L169), [fast_explorer](coop_mbot/scripts/fast_explorer.py#L177) |
| [Waypoint.msg](coop_interfaces/msg/Waypoint.msg) | `x`, `y`, `theta` | Used as `Waypoint[] path` inside `GoTo.srv` | |
| [AddTarget.srv](coop_interfaces/srv/AddTarget.srv) | request `x`, `y` → response `target_id` | [click_to_target](coop_mbot/scripts/click_to_target.py#L15) | [auctioneer](coop_control/src/auctioneer.cpp#L57-L65) |
| [GoTo.srv](coop_interfaces/srv/GoTo.srv) | request `target_id`, `path` → response `accepted`, `message` | [bidder](coop_control/src/bidder.cpp#L132-L149), [fast_explorer](coop_mbot/scripts/fast_explorer.py#L407-L427) | [waypoint_controller](coop_mbot/src/waypoint_controller.cpp#L115-L128) |

`TaskBid` carries both the path cost and the straight-line distance, so a recorded bag shows when the path bid overruled the straight line ([analyze_bag.py](coop_control/scripts/analyze_bag.py)).

### 4. Topic communication

The auction runs on four topics that cross between the robots. Each link below goes to the line that creates the publisher or subscription.

| Topic | Type | Publisher | Subscriber | Information |
| --- | --- | --- | --- | --- |
| `/coop/targets` | `TargetObservation` | [auctioneer](coop_control/src/auctioneer.cpp#L31) | [bidder](coop_control/src/bidder.cpp#L41-L42) | A target is open for bids |
| `/coop/bids` | `TaskBid` | [bidder](coop_control/src/bidder.cpp#L45) | [auctioneer](coop_control/src/auctioneer.cpp#L33-L34) | A robot's cost to reach a target |
| `/coop/assignments` | `TaskAssignment` | [auctioneer](coop_control/src/auctioneer.cpp#L32) | [bidder](coop_control/src/bidder.cpp#L43-L44) | Which robot won |
| `/coop/robot_status` | `RobotStatus` | [bidder](coop_control/src/bidder.cpp#L46) | [auctioneer](coop_control/src/auctioneer.cpp#L35-L36) | Progress of the winner: MOVING, REACHED or FAILED |

`/coop/targets` and `/coop/assignments` use transient-local QoS, so a bidder that starts late still receives the open targets ([QoS](coop_control/src/auctioneer.cpp#L29-L32)).

Other topics in the system:

| Topic | Type | Publisher | Subscriber | Information |
| --- | --- | --- | --- | --- |
| `/robot<N>/status` | `RobotStatus` | [waypoint_controller](coop_mbot/src/waypoint_controller.cpp#L69) | [bidder](coop_control/src/bidder.cpp#L37-L38), [fast_explorer](coop_mbot/scripts/fast_explorer.py#L170) | The robot's own pose and state, on the robot only |
| `/cmd_vel` | `geometry_msgs/Twist` | [waypoint_controller](coop_mbot/src/waypoint_controller.cpp#L68) | MBot motor driver | Velocity command |
| `/map` | `nav_msgs/OccupancyGrid` | slam_toolbox or Nav2 map_server | [bidder](coop_control/src/bidder.cpp#L39-L40), [fast_explorer](coop_mbot/scripts/fast_explorer.py#L169) | The arena map |
| `/coop/map` | `nav_msgs/OccupancyGrid` | [map_share send](coop_mbot/scripts/map_share.py#L93) | [map_share receive](coop_mbot/scripts/map_share.py#L98) | The finished map, from robot 1 to robot 2 |
| `/coop/robot<N>/plan` | `nav_msgs/Path` | [bidder](coop_control/src/bidder.cpp#L49) | Foxglove | The path the winner is driving |
| `/coop/markers` | `visualization_msgs/MarkerArray` | [coop_viz](coop_mbot/scripts/coop_viz.py#L37) | Foxglove | Robots, targets, bids and winners |
| `/clicked_point` | `geometry_msgs/PointStamped` | Foxglove | [click_to_target](coop_mbot/scripts/click_to_target.py#L16) | The operator's click |

### 5. ROS 2 services

| Service | Type | Server | Client | Request and response |
| --- | --- | --- | --- | --- |
| `/coop/add_target` | [AddTarget](coop_interfaces/srv/AddTarget.srv) | `auctioneer`: [created](coop_control/src/auctioneer.cpp#L37-L39), [handler](coop_control/src/auctioneer.cpp#L57-L65) | `click_to_target`: [created](coop_mbot/scripts/click_to_target.py#L15), [call](coop_mbot/scripts/click_to_target.py#L24-L50). Also [add_target.sh](coop_control/scripts/add_target.sh) from the command line | The operator sends a point. The auctioneer stores it, opens the auction and returns the new `target_id`. |
| `/robot<N>/go_to` | [GoTo](coop_interfaces/srv/GoTo.srv) | `waypoint_controller`: [created](coop_mbot/src/waypoint_controller.cpp#L74-L75), [handler](coop_mbot/src/waypoint_controller.cpp#L115-L128) | `bidder`: [created](coop_control/src/bidder.cpp#L47), [call](coop_control/src/bidder.cpp#L132-L149). `fast_explorer`: [created](coop_mbot/scripts/fast_explorer.py#L171), [call](coop_mbot/scripts/fast_explorer.py#L407-L427) | The client sends a path of waypoints. The controller answers at once with `accepted` or a reason for refusing (not localized, empty path). Progress then comes on the `status` topic. |

The same `go_to` server is used in both stages: by `fast_explorer` during mapping and by `bidder` during the auction. If the server refuses or is missing, the bidder reports `FAILED` so the target is auctioned again ([handling](coop_control/src/bidder.cpp#L118-L122)).

We also call one service of an existing package: AMCL's `/reinitialize_global_localization`, to start localization without an initial pose ([coop.sh](coop_mbot/scripts/coop.sh#L193-L194)).

## Node reference

One entry per node we wrote. Topic and service names without a leading `/` are inside the robot's namespace `/robot<N>`.

### [auctioneer](coop_control/src/auctioneer.cpp)

One for the whole arena. Runs in the shared domain.

| | Name | Type |
| --- | --- | --- |
| Service server | `/coop/add_target` | `AddTarget` |
| Publishes | `/coop/targets`, `/coop/assignments` | `TargetObservation`, `TaskAssignment` |
| Subscribes | `/coop/bids`, `/coop/robot_status` | `TaskBid`, `RobotStatus` |
| Parameters | `bid_timeout` (1.0 s), `max_rebroadcasts` (5), `status_timeout` (2.0 s) | |

### [bidder](coop_control/src/bidder.cpp)

One per robot.

| | Name | Type |
| --- | --- | --- |
| Subscribes | `status`, `map`, `/coop/targets`, `/coop/assignments` | `RobotStatus`, `OccupancyGrid`, `TargetObservation`, `TaskAssignment` |
| Publishes | `/coop/bids`, `/coop/robot_status`, `/coop/robot<N>/plan` | `TaskBid`, `RobotStatus`, `Path` |
| Service client | `go_to` | `GoTo` |
| Parameters | `robot_id`, `cost_mode` (`euclid` or `path`), `inflation_radius` (0.20 m), `waypoint_stride` (10 cells) | |

### [waypoint_controller](coop_mbot/src/waypoint_controller.cpp)

One per robot.

| | Name | Type |
| --- | --- | --- |
| Service server | `go_to` | `GoTo` |
| Publishes | `cmd_vel`, `status` | `Twist`, `RobotStatus` |
| Reads | TF `map → base_link` (`pose_source:=map`) or `odom` (`pose_source:=odom`) | |
| Parameters | [controller.yaml](coop_mbot/config/controller.yaml): gains, `max_v`, `min_v`, tolerances, timeouts | |

### [fast_explorer](coop_mbot/scripts/fast_explorer.py)

Robot 1, mapping stage only. On every new `/map` it coarsens the grid to 5 cm cells, runs one Dijkstra from the robot, groups frontier cells into clusters, picks the cluster with the best cost ([`choose_frontier()`](coop_mbot/scripts/fast_explorer.py#L355-L391)) and sends a simplified path. When no frontier is left it drives home and saves the map ([`finish()`](coop_mbot/scripts/fast_explorer.py#L225-L245)).

| | Name | Type |
| --- | --- | --- |
| Subscribes | `/map`, `/robot<N>/status` | `OccupancyGrid`, `RobotStatus` |
| Service client | `/robot<N>/go_to` | `GoTo` |
| Publishes | `/explore/path`, `/explore/goal` | `Path`, `Marker` |

### [map_share](coop_mbot/scripts/map_share.py)

`mode:=send` on robot 1 watches the saved map file and publishes it on `/coop/map`. `mode:=receive` on robot 2 writes that message to the `.yaml` and `.pgm` files that Nav2 `map_server` loads.

### [localize_wander](coop_mbot/scripts/localize_wander.py)

Helps AMCL global localization. Spinning in place was not enough because the arena looks the same from several spots, so this node alternates a spin with a short step in a direction the lidar shows is free ([`run()`](coop_mbot/scripts/localize_wander.py#L211-L236)), and stops when AMCL's particle spread is small.

### [click_to_target](coop_mbot/scripts/click_to_target.py) and [coop_viz](coop_mbot/scripts/coop_viz.py)

The operator station. `click_to_target` turns a Foxglove click into an `AddTarget` call. `coop_viz` listens to the four `/coop/*` topics and draws both robots, their trails, the targets, the bids and the winners as markers.

## Running on the robots

Build the three packages in a ROS 2 Jazzy workspace on each robot:

```bash
colcon build --packages-select coop_interfaces coop_control coop_mbot
source install/setup.bash
```

[coop.sh](coop_mbot/scripts/coop.sh) runs the whole demo with one command per machine:

```bash
# Robot 1: lidar, automatic mapping, send the map, localize, bidder + auctioneer + click station
ros2 run coop_mbot coop.sh robot1 <robot2-ip>

# Robot 2: wait for the map, localize with AMCL global localization, bidder
ros2 run coop_mbot coop.sh robot2 <robot1-ip> --global
```

Then open Foxglove at `ws://<robot1-ip>:8766`, show `/coop/map` and `/coop/markers` in a 3D panel, and publish a point on `/clicked_point` to add a target. `ros2 run coop_mbot coop.sh --help` lists every option.

The step-by-step commands, including setup and accuracy checks, are in [docs/ROBOT_RUNBOOK.md](docs/ROBOT_RUNBOOK.md).
