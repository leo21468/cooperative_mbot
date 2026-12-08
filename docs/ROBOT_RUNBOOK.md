# Robot runbook: setup, mapping, localization, auction

Step-by-step commands for the two real MBots, in the order we run them. Steps marked
*(not yet run on the robots)* were only tested in Docker, or not at all. For the design and the
simulation commands see [QUICKSTART.md](QUICKSTART.md).

Units everywhere: metres and radians. Angles are yaw about +z, counter-clockwise from +x
(0 = facing +x, 1.57 = +y, 3.14 = −x, −1.57 = −y). `pose_sample.py` prints yaw in degrees.

## 0. The robots

| | Robot 1 | Robot 2 |
|---|---|---|
| Role | maps the arena, runs the auctioneer | receives the map |
| Hostname | `mbot-5cbb` | `mbot-a4ee` |
| Mac SSH alias | `bot38` | `bot24` |
| Workspace | `~/mbot_ros2_ws` (course packages + this repo) | `~/final_proj/ws` (this repo only; course packages in `~/mbot_ros2_ws`) |
| IP on 12-07 | 67.194.44.233 | 67.194.45.125 |

IPs come from DHCP and can change: check with `hostname -I` on the robot or on its OLED screen,
then update `~/.ssh/config` and every `peer:=` below.

Domains: each robot's own nodes (driver, lidar, SLAM/AMCL, controller, bidder) stay in **domain 0
with `LOCALHOST`**, so `/odom`, `/cmd_vel`, `/tf` and `/map` never cross robots. Only the
domain_bridge, the auctioneer, the bag recorder and `map_share.py` join **domain 42** with
`SUBNET` + `ROS_STATIC_PEERS=<other robot>`. The launch files below set this per process: never
`export ROS_STATIC_PEERS` in a robot terminal (it once made robot 2 drive with robot 1's
`/cmd_vel`; `waypoint_controller` now refuses it).

## Shortcut: one command per machine (`coop.sh`)

*(Not yet run on the robots. Tested on one Pi with two fake robots: click → bids → the
closer robot wins, drives and reports DONE; map, markers and the winner's path reach
Foxglove; Ctrl+C stops everything.)* It runs sections 3, 4 and 6 in order; do steps 1–2 first.

```bash
# robot 2 first (OUTSIDE the arena): waits for the map, then asks you to place it and press Enter;
# --global: put it anywhere, it spins until AMCL global localization converges, you confirm
ros2 run coop_mbot coop.sh robot2 <robot1-ip> --global      # or: ... robot2 <robot1-ip> <x> <y> <theta>
# robot 1 on the origin, facing +x: lidar -> mapping -> save + send map -> AMCL from where it
# stopped (~/maps/arena.pose) -> bidder + auctioneer + click station
ros2 run coop_mbot coop.sh robot1 <robot2-ip> [--bag NAME]
```
Foxglove: `ws://<robot1-ip>:8766` (shared domain: 3D panel, frame `map`, topics `/coop/map`,
`/coop/markers`, `/coop/robot1/plan`, `/coop/robot2/plan`; Publish → Point and click a free
spot), and `ws://<robot-ip>:8765` for one robot's own `/map` + `/scan` (mapping, localization).
Options: `--skip-map` (use the existing map; robot 1 then starts at `--pose X Y TH`, default
0 0 0), `--euclid`, `--laptop <ip>` (station on a laptop with ROS: `coop.sh laptop <r1> <r2>`),
`coop.sh stop` (zero `/cmd_vel`). Background logs: `~/.ros/coop_logs/`.

## 1. One-time setup per robot

**Shell.** End of `~/.bashrc` (robot 2 shown; on robot 1 the course and repo are one workspace):
```bash
source /opt/ros/jazzy/setup.bash
source /home/mbot/mbot_ros2_ws/install/local_setup.bash   # course packages (mbot_bringup, ...)
source ~/final_proj/ws/install/local_setup.bash          # this repo, after the course line
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

**Dependencies.**
```bash
sudo apt update
sudo apt install -y ros-jazzy-domain-bridge ros-jazzy-nav2-map-server ros-jazzy-nav2-amcl \
  ros-jazzy-nav2-lifecycle-manager ros-jazzy-slam-toolbox ros-jazzy-rosbag2-py ros-jazzy-ros2bag \
  ros-jazzy-teleop-twist-keyboard ros-jazzy-foxglove-bridge python3-scipy python3-yaml
```

**Code.** The repo is private, so `git pull` on a robot uses the Mac's GitHub key through SSH
agent forwarding (`ssh -A`, or `ForwardAgent yes` for the robot in the Mac's `~/.ssh/config`).
Check with `ssh -T git@github.com` on the robot. Ignore any prompt for the robot's own
`~/.ssh/id_ed25519` passphrase (press Enter): that key is not on GitHub.

**Update and build.** `git pull` inside the repo, `colcon build` at the workspace root, then
re-source (or open a new terminal):
```bash
cd <workspace>/src/cooperative_mbot && git pull
cd <workspace> && MAKEFLAGS=-j2 colcon build --packages-select coop_interfaces coop_mbot coop_control
source install/setup.bash
git -C src/cooperative_mbot log -1 --oneline     # same commit on both robots
```
Building inside `src/cooperative_mbot` creates a second `build/ install/ log/` there and the
launch files are not updated: delete those three folders and build at the root.

## 2. Floor marks (before mapping)

1. Origin: a tape cross where robot 1 starts mapping.
2. +x: a tape line from the origin along robot 1's heading (≥ 1 m). +y: perpendicular, to the
   robot's **left** (3-4-5 triangle: 30 cm, 40 cm, 50 cm).
3. Test points along the axes, e.g. (1.0, 0) and (1.0, 1.0).
4. A cross on top of each robot at its centre, and an arrow at its front. The front is
   `base_link` +x: `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.16}}"`
   for 1–2 s (Ctrl+C, then publish `"{}"` once); the side it drives towards is the front.

The map frame is fixed when SLAM starts: origin = robot 1's centre, +x = its heading, **provided
`/odom` reads ~0 at that moment** (odometry resets when the robot powers on). Check:
```bash
ros2 topic echo /odom --once --field pose.pose      # x, y within ~1 cm, orientation ~(0, 0, 0, 1)
```
If not, power-cycle the robot. After power-on you may **lift** the robot onto the mark (the wheels
do not turn, odometry stays 0), but do not push it.

## 3. Map the arena and send the map to robot 2

1. Back up old maps on both robots: `mkdir -p ~/maps/old && cp ~/maps/arena.* ~/maps/old/`.
2. Robot 2, **outside the arena** (else it is mapped as an obstacle), waits for the map and
   saves it to `~/maps/arena.yaml/.pgm`:
   ```bash
   ros2 launch coop_mbot map_receive.launch.py peer:=<robot1-ip>
   ```
3. Robot 1 on the origin, facing +x, `/odom` ~0, arena empty, people out of lidar view:
   ```bash
   ros2 launch ~/mbot_launch/mbot_omni_bringup.launch.py                     # terminal 1
   ros2 launch coop_mbot fast_explore.launch.py share_to:=<robot2-ip>        # terminal 2
   ```
   It explores, returns near the start, saves `~/maps/arena` and sends it. Stop: Ctrl+C, then
   `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`.
4. Check on both robots: `grep -E "resolution|origin" ~/maps/arena.yaml` must match exactly, and
   robot 2's `ls -la ~/maps/` shows a fresh time. (`origin` in the yaml is the lower-left pixel of
   the image, not the map frame's origin.)

## 4. Localize each robot on the map

**Robot 1 right after mapping (not moved)** *(not yet run on the robots)*: while SLAM is still
running, read its pose:
```bash
ros2 run tf2_ros tf2_echo map base_link     # Translation [x, y, 0] and "RPY (radian)" [0, 0, theta]
```
Then stop `fast_explore` and the separate bringup, do not touch the robot, and pass that pose as
`start_x/y/theta` in step 5. A robot placed on the origin facing +x uses start 0, 0, 0.

**A robot placed anywhere (robot 2):** global localization.
```bash
ros2 launch ~/mbot_launch/mbot_omni_bringup.launch.py                       # terminal 1
ros2 launch coop_mbot localization.launch.py map:=/home/mbot/maps/arena.yaml   # terminal 2
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty "{}"
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.5}}"    # ~15 s, Ctrl+C
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```
If the lifecycle manager dies with `symbol lookup error ... diagnostic_updater`, the apt nav2 and
`diagnostic_updater` versions differ. Activate the two nodes by hand:
```bash
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate
ros2 lifecycle set /amcl configure && ros2 lifecycle set /amcl activate
```
(Probable fix, not yet tried: `sudo apt install --only-upgrade ros-jazzy-diagnostic-updater`.)

**Check it in Foxglove.** On the robot:
`ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765`. On the Mac: Open connection →
Foxglove WebSocket → `ws://<robot-ip>:8765` (one window per robot). 3D panel, **switch to 2D**,
display frame `map`, topics `/map`, `/scan`, `/amcl_pose`.
- Laser points lie on the walls while the robot turns: localized. (In the tilted 3D view the
  points look offset because the lidar sits above the floor; judge only in 2D.)
- Same shape but shifted or rotated: converged to the wrong place. Use the Publish tool,
  type *Pose estimate* on `/initialpose`: press on the robot's real position, drag towards its
  front, then turn the robot a little.

Once localized, **push** the robot (wheels on the floor); lifting it breaks AMCL, and recovery is
off in `amcl.yaml`, so it will not find itself again without a new pose estimate.

## 5. Measure localization accuracy

On the robot (localization running):
```bash
ros2 run coop_control pose_sample.py       # mean x, y, yaw over 5 s and their spread
```
*(The script is tested in Docker; the measurement itself is not yet done on the robots.)*
Push the robot onto the origin facing +x (truth 0, 0, 0°), then onto each test point, and fill in:

| Robot | Point | Truth (x, y, yaw) | Reading | Position error | Yaw error |
|---|---|---|---|---|---|
| | origin | 0, 0, 0° | | | |
| | (1.0, 0) | 1.0, 0, 0° | | | |
| | (1.0, 1.0) | 1.0, 1.0, 0° | | | |

Pass: position ≤ 0.10 m, yaw ≤ 5°, and the spread about 1 cm. Errors that grow with distance from
the origin point to a heading error. Without axis marks, compare tape-measured distances between
points with distances between readings, and put both robots on the same point in turn (use a box
corner as a jig so both sit identically).

## 6. Run the auction

One command per robot with `coop.launch.py`: the robot's nodes, the domain_bridge, and on robot 1
the auctioneer and a bag in `~/bags/<bag>`. Ctrl+C stops everything and closes the bag. Every
coordinate is a command-line argument; nothing needs editing in the files:

| Argument | Default | Meaning |
|---|---|---|
| `robot_id` | (required) | 1 or 2 |
| `peer` | (required) | the other robot's IP |
| `start_x`, `start_y`, `start_theta` | 0, 0, 0 | start pose in the shared frame (m, m, rad). Odom mode: where the robot stands when `/odom` reads 0. Map mode: AMCL's initial pose |
| `pose_source` | `odom` | `odom` (tape-measured start pose) or `map` (also starts lidar + `localization.launch.py`) |
| `cost_mode` | `euclid` | `euclid` (straight line) or `path` (A* on the map) |
| `map` | `/home/mbot/maps/arena.yaml` | map file for `pose_source:=map` |
| `coordinator` | `false` | `true` on the one robot that runs the auctioneer |
| `bag` | (none) | record the auction to `~/bags/<bag>` (coordinator only) |

Targets are command-line arguments too: `ros2 run coop_control add_target.sh <x> <y>`.

**With the map** (both robots localized as in step 4) *(not yet run on the robots)*:
```bash
# robot 1: starts lidar + localization itself; start_* = its pose on the map
ros2 launch coop_control coop.launch.py robot_id:=1 peer:=<robot2-ip> coordinator:=true \
  pose_source:=map cost_mode:=path bag:=map_01 start_x:=<x> start_y:=<y> start_theta:=<rad>
```
For robot 2, whose bringup and localization are already running from step 4, do not start them
twice; add only the robot nodes and the bridge:
```bash
ros2 launch coop_mbot robot.launch.py robot_id:=2 pose_source:=map cost_mode:=path
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_STATIC_PEERS=<robot1-ip> ros2 run domain_bridge domain_bridge \
  $(ros2 pkg prefix coop_control)/share/coop_control/config/coop_bridge.yaml
```
(Starting robot 2 fresh instead: the same `coop.launch.py` line as robot 1 with `robot_id:=2`,
`peer:=<robot1-ip>`, no `coordinator`/`bag`, and its pose as `start_*`.)

**Without a map** (odometry, straight-line bids): tape both start poses in one frame, check
`/odom` ~0 on each, then (`coop.launch.py` itself ran only in Docker; the same nodes started in
separate terminals ran on the robots, and robot 1 reached its target):
```bash
ros2 launch coop_control coop.launch.py robot_id:=1 peer:=<robot2-ip> coordinator:=true bag:=real_01
ros2 launch coop_control coop.launch.py robot_id:=2 peer:=<robot1-ip> start_y:=2.06 start_theta:=-1.57
```

**Before adding targets:**
```bash
ros2 topic echo /robot1/status --once        # on each robot: localized: true, x/y where it really is
ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ros2 topic echo /coop/robot_status --field robot_id
                                             # on robot 1: both 1 and 2 appear
```

**Add a target** (on robot 1, any terminal; x then y, metres):
```bash
ros2 run coop_control add_target.sh 1.0 0.5
```
Pick targets in free space at least 0.20 m (the inflation radius) from walls, or nobody bids
and the target is dropped after 5 rebroadcasts. The robot drives onto the target (`standoff` 0)
and stops within the controller's 2 cm tolerance. In robot 1's launch output:
```
bid: robot 1 -> target 1, cost ... (path, straight ...)
bid: robot 2 -> target 1, cost ... (path, straight ...)
ASSIGN target 1 -> robot N
*** target 1 DONE by robot N ***
```
Check that the other robot does not move, and measure the stop against the tape mark.

**Afterwards:**
```bash
cd ~/bags && ros2 run coop_control analyze_bag.py map_01 [map_02 ...] --csv results.csv
```
A bag without `metadata.yaml` (recorder killed): `ros2 bag reindex <bag>` first.

Emergency stop on a robot: Ctrl+C its launch, then `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`.

## 7. Troubleshooting

| Symptom | Cause / fix |
|---|---|
| `robot.launch.py: command not found` | Use `ros2 launch <package> <file>`, e.g. `ros2 launch coop_mbot robot.launch.py ...` |
| `Package 'coop_mbot' not found` | Workspace not sourced in this terminal / missing from `~/.bashrc` (step 1) |
| `file 'coop.launch.py' was not found in the share directory` | Pulled but not built at the workspace root (step 1) |
| `libcoop_interfaces__...so: cannot open` / `package 'coop_interfaces' not found` after a build | Terminal sourced before the build: `source install/setup.bash` or open a new terminal |
| `waiting for service to become available...` | The server is not up: for `/reinitialize_global_localization`, AMCL is not active (step 4) |
| Foxglove shows only `odom/base_link/lidar_link`, no `map` | Localization not running: `map` comes from AMCL, `/map` from map_server |
| `topic [...] does not appear to be published yet` / `Could not determine the type` | No publisher at that moment; give the type to wait: `ros2 topic echo /map nav_msgs/msg/OccupancyGrid` |
| Robot 2 moves together with robot 1 | A terminal had `ROS_STATIC_PEERS`/`SUBNET` exported; close it, use `LOCALHOST` (step 0) |
| Nobody bids on a target | Target within 0.20 m of a wall, robot not `localized`, or a robot's bridge is down (no `2` in `/coop/robot_status` on robot 1) |
| `git pull` asks for `/home/mbot/.ssh/id_ed25519` passphrase | Agent not forwarded: reconnect with `ssh -A` (step 1) |
