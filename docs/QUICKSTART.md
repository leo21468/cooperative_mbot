# Quick start — build & run commands

On the real robots, follow [ROBOT_RUNBOOK.md](ROBOT_RUNBOOK.md): setup, mapping, localization, accuracy checks and the auction, step by step.

| package | owner | contents | rubric |
|---|---|---|---|
| `coop_interfaces` | both (frozen Day 1) | 5 msg + 2 srv | 3. custom interface (15) |
| `coop_mbot` | A | `waypoint_controller` (C++, path follower), `fake_base.py`, `robot.launch.py`, `localization.launch.py` (map_server + AMCL), `save_map.sh` | 1. C++ node + launch, 2. slam_toolbox / Nav2 AMCL (15), 5. service **server** |
| `coop_control` | B | `auctioneer` (C++, from scratch), `bidder` (C++, A* path bids), `auction_core.hpp` (winner, costs, A*) + gtest, `mock_controller.py`, `coordinator.launch.py`, `sim.launch.py` | 1. **core C++ node (40)**, 4. topics (15), 5. service **client**, EC: tests |
| `coop_perception` | — | empty; detector later (publishes `TargetObservation`) | — |

## Data flow

```
operator ──AddTarget srv──► auctioneer ──/coop/targets──► bidder(1)  bidder(2)
                                ▲                            │          │  cost = distance
                                └────────/coop/bids──────────┴──────────┘
                            auctioneer ──/coop/assignments──► winner's bidder
                                                                   │ GoTo srv (local)
                                                                   ▼
                                                        waypoint_controller ──cmd_vel──► base
                                                                   │ status (local)
                            auctioneer ◄──/coop/robot_status── bidder forwards
```
Cross-robot: only the four `/coop/*` topics. Services stay on the robot.
All coordinates are in the **map frame** of the shared arena map (both robots run AMCL on the same
map). Fallback without a map: odom + tape-measured `start_x/start_y/start_theta`.

## Build

```bash
cd ~/mbot_ros2_ws/src && git clone <repo>            # or scp the folder
cd ~/mbot_ros2_ws
colcon build --packages-select coop_interfaces        # interfaces first, once
source install/setup.bash
colcon build --packages-select coop_mbot coop_control
source install/setup.bash
```
Laptop without ROS: `docker run -it --rm -v $PWD:/ws/src ros:jazzy bash`, then
`apt update && rosdep install --from-paths /ws/src -y --ignore-src`, then the same colcon commands in `/ws`.

Tests (extra credit): `colcon test --packages-select coop_control && colcon test-result --verbose`

## Run — three phases

### Phase 1: map the arena (one robot, standard tools)
```bash
ros2 launch ~/mbot_launch/mbot_omni_bringup.launch.py                      # lidar
ros2 launch mbot_navigation slam_toolbox_online_async_launch.py            # SLAM
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.6
ros2 run coop_mbot save_map.sh arena                                       # -> ~/maps/arena.yaml
scp ~/maps/arena.* mbot@<other-robot-ip>:~/maps/
```
Mark the map origin on the floor with tape (where the robot was when SLAM started, facing +x).
Every later start pose is measured from that mark.

### Phase 2: localize both robots on the shared map
On each robot (lidar launch running):
```bash
ros2 launch coop_mbot localization.launch.py map:=/home/mbot/maps/arena.yaml \
     start_x:=<x> start_y:=<y> start_theta:=<yaw>        # this robot's pose w.r.t. the tape mark
ros2 launch coop_mbot robot.launch.py robot_id:=<1|2> pose_source:=map cost_mode:=path
```
Check: `ros2 topic echo /robot1/status` shows `localized: true` and x/y that match the tape measure.
Nudge the robot a bit so AMCL converges before adding targets.

### Phase 3: auction
```bash
ros2 launch coop_control coordinator.launch.py                                  # on one machine
ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.0, y: 0.5}"   # map coords
```
Both bid (`path` cost if the map is loaded, else `euclid`), the auctioneer assigns, the winner
drives its A* path and reports REACHED. Put a foam-board wall between one robot and the target to
show the path bid overruling the straight-line distance.

### Two real robots, one command each (`coop.launch.py`)
Replaces the separate robot / bridge / auctioneer / bag terminals. The robot's own nodes stay on
LOCALHOST in domain 0; only the bridge, auctioneer and bag recorder join domain 42 with `peer`.
```bash
# robot 1: also runs the auctioneer and records ~/bags/real_01
ros2 launch coop_control coop.launch.py robot_id:=1 peer:=<robot2-ip> coordinator:=true bag:=real_01
# robot 2
ros2 launch coop_control coop.launch.py robot_id:=2 peer:=<robot1-ip> start_y:=2.06 start_theta:=-1.57
# targets, on robot 1 (metres)
ros2 run coop_control add_target.sh 0.6 0.4
# afterwards
cd ~/bags && ros2 run coop_control analyze_bag.py real_01
```
`start_*` is the robot's pose in the shared frame (m, rad, CCW from +x); with the default
`pose_source:=odom`, `/odom` must read ~0 there. With a map, add
`pose_source:=map cost_mode:=path map:=/home/mbot/maps/arena.yaml`: the launch also starts the lidar
bringup and `localization.launch.py`, and `start_*` becomes AMCL's initial pose.

### Fallbacks
* No AMCL / no map: `pose_source:=odom` with tape-measured `start_*` (shared frame by hand), `cost_mode:=euclid`.
* One robot only: second robot with `fake:=true` on the same Pi.
* Simulation, one computer, no hardware:
  ```bash
  ros2 launch coop_control sim.launch.py r2_x:=2.0           # or controller:=mock
  ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.5, y: 0.0}"
  ```
  A* bids in sim, on the test arena with one board (robot 1 is closer in a straight line, robot 2 wins on path length):
  ```bash
  ros2 launch coop_control sim.launch.py controller:=mock cost_mode:=path \
    map:=$(ros2 pkg prefix coop_control)/share/coop_control/maps/board_demo.yaml \
    r1_x:=0.0 r1_y:=0.0 r2_x:=3.6 r2_y:=0.6
  ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.6, y: 0.0}"
  ```
  `map:=` accepts any saved map yaml; `inflation_radius:=` and `waypoint_stride:=` tune the mock bidders.

### Cross-robot discovery (Day 1 test)
The robot's ROS only talks to itself by default. In the terminals that run `robot.launch.py` and
`coordinator.launch.py` on both robots:
```bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_DOMAIN_ID=<same number on both>
```
Verify with `ros2 topic echo /coop/robot_status` on the other robot. Keep lidar/SLAM/AMCL/driver
terminals at the default (localhost) so the two robots' /map, /tf, /odom never collide.

## Useful checks
```bash
ros2 topic echo /coop/assignments
ros2 topic echo /robot1/status
ros2 service call /robot1/go_to coop_interfaces/srv/GoTo "{target_id: 99, path: [{x: 0.5, y: 0.0, theta: 0.0}]}"
ros2 topic info -v /cmd_vel          # make sure teleop is NOT also publishing
ros2 run coop_control record_bag.sh trial_01
ros2 run coop_control analyze_bag.py trial_01 trial_02 --csv results.csv   # one row per target
```

## Tuning
`coop_mbot/config/controller.yaml`: `kp_v`, `max_v`, `min_v`, tolerances, `goal_timeout`.
`bidder`: `cost_mode` (euclid|path), `standoff` (0 m: stop on the target; > 0 stops that far short), `inflation_radius` (0.20 m), `waypoint_stride`.
`auctioneer`: `bid_timeout` (1.0 s), `max_rebroadcasts`. `amcl.yaml`: `base_frame_id` — verify the robot's frame name.
