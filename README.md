# ROB320 Final Project：Cooperative Target Detection and Navigation

技术路线图（共享地图 + 竞价版） · 2026-11-30 · Liangzhao Chen, Yan Liang

一台 MBot 先用 slam_toolbox 扫出场地地图，两台车各自用 AMCL 在同一张图上定位，于是 map 坐标系就是公共坐标系。操作员给出目标点后，每台车用自己地图上的 A* 路径长度出价，auctioneer 选最低价者，赢家沿路径开到目标前 0.3 m 停下。代码共 3 个 C++ 节点、5 个自定义消息、2 个自定义服务、15 个 gtest，覆盖 rubric 全部 100 分 + 自动化测试加分。A 负责车端（`coop_mbot`），B 负责协作逻辑（`coop_control`），接口包 `coop_interfaces` 已定稿。

> 启动命令速查见 [docs/QUICKSTART.md](docs/QUICKSTART.md)。

## 目录

1. [系统概览](#系统概览)
2. [三阶段流程](#三阶段流程)
3. [代码实现了什么](#代码实现了什么)
4. [自定义接口](#自定义接口coop_interfaces)
5. [Rubric 对照](#rubric-对照)
6. [分工](#分工)
7. [风险与退路](#风险与退路)

## 系统概览

![系统结构 · 3 个自写 C++ 节点，4 条跨车话题，2 个本机服务](docs/system_overview.png)

每台车上跑两个自写节点（bidder、waypoint_controller）加 Nav2 的 AMCL；全场一个 auctioneer。跨车只传 4 条 `/coop/*` 话题，`go_to` 服务调用留在车内，所以一台车掉线不会卡住另一台。两台车的 `/odom`、`/tf`、`/map` 同名，必须保持只在本机可见。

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

## 三阶段流程

演示从空场地开始到赢家停在目标旁，分三步；① 只做一次，② 每次开机做，③ 每个目标做一次。

| 阶段 | 谁 | 跑什么 | 产出 / 验收 |
| --- | --- | --- | --- |
| ① 建图（一次） | 一台车 | guide 的 lidar launch + `slam_toolbox_online_async_launch.py` + 键盘遥控绕场一圈；`ros2 run coop_mbot save_map.sh arena`；`scp` 给另一台车 | `~/maps/arena.yaml + .pgm`。地板上贴胶带标出地图原点（SLAM 启动时车的位置和朝向），之后所有起点都从这个标记量 |
| ② 定位（每次开机） | 两台车各自 | lidar launch → `localization.launch.py map:=arena.yaml start_x:=… start_y:=… start_theta:=…`（map_server + AMCL，初始位姿直接从参数喂，不用在 RViz 点）→ `robot.launch.py robot_id:=N pose_source:=map cost_mode:=path` | `ros2 topic echo /robotN/status` 里 `localized: true`，x/y 与卷尺量的一致。先推车走几十厘米让 AMCL 收敛 |
| ③ 竞价执行（每个目标） | 全场 | `coordinator.launch.py`（auctioneer，跑在 robot1 或笔记本）→ `ros2 service call /coop/add_target coop_interfaces/srv/AddTarget "{x: 1.0, y: 0.5}"` | 两车各出价（有地图用 A* 路径长度，否则直线）→ `ASSIGN target 1 -> robot 2` → 赢家沿路径开到目标前 0.3 m → `target 1 DONE`。换起点重复，赢家跟着变 |

演示加分点：在一台车和目标之间放一块泡沫板，直线更近的那台车因为路径更长而输掉，`TaskBid` 里同时带 `cost` 和 `straight_line`，录包后能画出两种出价的对比。

## 代码实现了什么

仓库 `cooperative_mbot` 有 4 个包；`coop_perception` 暂空，Day 6 才用。下表前 6 行是自己写的代码，后 4 行是集成和工具。

| 文件 | 做什么 | 关键设计决策 |
| --- | --- | --- |
| `coop_control/src/auctioneer.cpp`（C++，从零写） | `add_target` 服务端：分配递增 `target_id`、存目标、在 `/coop/targets` 广播（transient_local，晚启动的 bidder 也能收到）。每 100 ms 检查：开标满 `bid_timeout`（1 s）后用 `select_winner` 选最低价，发 `/coop/assignments`。订 `/coop/robot_status`：赢家 REACHED → 目标 DONE；FAILED → 重新广播；无人出价 → 重播最多 5 次后放弃 | 全场唯一裁决者，所以每个目标只会分给一台车、只完成一次。它不需要地图和规划器，只会比大小 |
| `coop_control/src/bidder.cpp`（C++） | 订本机 `status` 和 `/map`。收到目标：`localized=false` 或正在 MOVING 不出价；`cost_mode:=path` 时在本机地图上跑 A*，用路径长度出价，没地图或没路自动退回直线距离。收到分配且是自己：算目标前 0.3 m 的停靠点，把抽稀后的 A* 路径塞进 `GoTo.path`，调本机 `go_to`。把本机 `status` 转发到 `/coop/robot_status` | 代价由每台车用只有自己知道的信息算（本机地图、是否空闲）；跨车只走话题，服务调用不出车 |
| `coop_control/include/coop_control/auction_core.hpp` | 纯函数：`select_winner`（最低价，平局取小 id）、`distance_cost`、`approach_point`、`heading_to`、`wrap_angle`、`inflate`（按机器人半径膨胀障碍）、`grid_path`（8 连通 A*，禁止切角，未知格当可通行）、`downsample` | 不依赖 ROS，bidder 和 auctioneer 共用，gtest 直接测 |
| `coop_control/test/test_auction_core.cpp` | 15 个 gtest：赢家选择 4 个、距离 1 个、停靠点 2 个、角度 1 个、朝向 1 个、A* 5 个（空地长度 1.000、绕墙 > 2、封死无解、出界无解、膨胀挡住 1 格窄缝）、抽稀 1 个 | `colcon test` 一条命令跑完，是加分项的证据 |
| `coop_mbot/src/waypoint_controller.cpp`（C++） | `go_to` 服务端：接收 `Waypoint[] path`，立即回 accepted。50 Hz 控制环：对当前航点做 P 控制（世界误差转到车体系，kp_v=0.6、kp_t=1.2，沿用 RIX 控制律），中间航点容差 0.10 m、终点 0.05 m；限速 0.2 m/s、最小速度 0.05 m/s 顶住开环轮子的死区；60 s 没到 → FAILED。`pose_source:=map` 从 TF 查 `map→base_link`，`:=odom` 订 `/odom` 并用 `start_*` 参数换算。5 Hz 发 `status`，`localized` = 位姿 1 s 内刷新过 | 串口、timesync、`messages.hpp` 全部删除：Pico 已由 micro-ROS 提供 `/odom` `/cmd_vel`。控制律移植自我们自己的 RIX 代码，其余是新写的 |
| `coop_mbot/scripts/fake_base.py` | 虚拟底盘：订 `cmd_vel` 积分发 `odom`，`slip=0.9` 模拟轮子走不够 | 没车时整条链路能在一台电脑上跑 |
| `coop_mbot/launch/robot.launch.py` | 一台车的全部：`robot_id`、`start_*`、`pose_source`、`cost_mode`、`fake`、`use_slam`；节点放 `/robotN`，真车时 `odom`/`cmd_vel` 重映射到全局，bidder 的 `map` 重映射到 `/map` | 同一套代码靠参数区分两台车 |
| `coop_mbot/launch/localization.launch.py` + `config/amcl.yaml` | `nav2_map_server` + `nav2_amcl`（全向运动模型 `OmniMotionModel`）+ lifecycle manager 自动激活；初始位姿来自 `start_x/y/theta` 参数 | 只用 Nav2 的定位，不用它的导航栈（guide 说没在这台全向底盘上跑通） |
| `coop_mbot/scripts/save_map.sh` | 包装 `map_saver_cli`，存到 `~/maps/<name>` | 阶段 ① 的最后一步 |
| `coop_control/launch/coordinator.launch.py`、`sim.launch.py`、`scripts/mock_controller.py`、`scripts/record_bag.sh` | 起 auctioneer；一台电脑起两台假车（`controller:=mock` 用 B 的假控制器，`:=real` 用 A 的控制器 + fake_base）；录所有 `/coop` 话题 | 两人不依赖硬件、不依赖对方就能各自测 |

## 自定义接口（coop_interfaces）

已定稿。改任何一个字段必须两人同意并单独提交。坐标一律 map 坐标系，米和弧度。

| 名称 | 类型 | 谁发给谁 | 范围 |
| --- | --- | --- | --- |
| `/coop/targets` | TargetObservation | auctioneer → 所有 bidder | 跨车 |
| `/coop/bids` | TaskBid | bidder → auctioneer | 跨车 |
| `/coop/assignments` | TaskAssignment | auctioneer → 所有 bidder | 跨车 |
| `/coop/robot_status` | RobotStatus | bidder 转发 → auctioneer | 跨车 |
| `/robotN/status` | RobotStatus | waypoint_controller → 本车 bidder | 本机 |
| `/robotN/go_to` | GoTo 服务 | 本车 bidder 调用 waypoint_controller | 本机 |
| `/coop/add_target` | AddTarget 服务 | 操作员命令行调用 auctioneer | auctioneer 所在机器 |
| `/map`、`/tf`、`/odom`、`/cmd_vel`、`/scan` | 标准消息 | map_server、AMCL、底盘、lidar 与 controller/bidder 之间 | 本机 |

```
# TargetObservation.msg   一个待分配的目标
uint32 target_id
float64 x
float64 y
uint8 reporter_id        # 0 = 操作员手动给定

# TaskBid.msg
uint8 EUCLID=0
uint8 PATH=1
uint32 target_id
uint8 robot_id
uint8 cost_type
float64 cost             # 米，越小越好
float64 straight_line    # 总是填，报告里对比两种出价

# TaskAssignment.msg
uint32 target_id
uint8 robot_id           # 赢家
float64 x
float64 y

# RobotStatus.msg
uint8 IDLE=0
uint8 MOVING=1
uint8 REACHED=2
uint8 FAILED=3
uint8 robot_id
uint8 state
bool localized           # false 时 bidder 不出价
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
Waypoint[] path          # 沿路径走，停在最后一点
---
bool accepted
string message

# AddTarget.srv
float64 x
float64 y
---
uint32 target_id
```

## Rubric 对照

100 分全部由已写好的文件覆盖；加分项的 gtest 也已在仓库里。演示录像里把"怎么证明"一列都跑一遍。

| Rubric | 分 | 由什么拿分 | 演示时怎么证明 |
| --- | --- | --- | --- |
| 1. 原创包 + 至少一个从零写的 C++ 节点 + launch 文件 | 40 | `coop_control/src/auctioneer.cpp`：项目独有的拍卖逻辑，没有任何现成节点可以改出来。另有 `bidder.cpp`（A* 出价）和 `waypoint_controller.cpp`（路径跟踪，控制律移植自我们自己的 RIX 代码，报告里如实写）。launch：`robot.launch.py`、`coordinator.launch.py`、`sim.launch.py` | `ros2 launch coop_control sim.launch.py` 一条命令起全部；`ros2 node list` 看到 auctioneer 和两组 bidder/controller |
| 2. 集成现有 ROS 2 包 | 15 | `slam_toolbox`（建图，`robot.launch.py use_slam:=true` 包含它的 launch）；`nav2_map_server` + `nav2_amcl`（`localization.launch.py`，自己的 `amcl.yaml` 配全向模型） | 展示存好的 `arena.pgm`；Foxglove 里看 AMCL 粒子云收敛、`/robotN/status` 的 x/y 跟卷尺一致 |
| 3. 自定义 .msg / .srv | 15 | `coop_interfaces`：5 个 msg（TargetObservation、TaskBid、TaskAssignment、RobotStatus、Waypoint）+ 2 个 srv（GoTo、AddTarget），全部在节点间实际使用 | `ros2 interface show coop_interfaces/msg/TaskBid`；`ros2 topic echo /coop/bids` 看到 cost_type 和两种代价 |
| 4. 话题发布 / 订阅，传有意义的信息 | 15 | bidder 发 `/coop/bids`，auctioneer 订；auctioneer 发 `/coop/targets`、`/coop/assignments`，bidder 订；controller 发 `status`，bidder 订并转发 | `ros2 topic echo /coop/assignments` 在换起点后赢家 robot_id 变化 |
| 5. 服务 client + server | 15 | **GoTo**：server 在 `waypoint_controller.cpp`，client 在 `bidder.cpp`（中标后调）。**AddTarget**：server 在 `auctioneer.cpp`，client 是操作员命令行 | `ros2 service call /coop/add_target …` 触发整条链；日志里 `go_to target 1: accepted` |
| 加分：高级特性（自动化测试） | 最多 5 | `test/test_auction_core.cpp` 15 个 gtest，`ament_add_gtest` 接入 colcon | `colcon test --packages-select coop_control && colcon test-result --verbose` 全绿 |
| 加分：Demo Day | 5 | 视系里是否举办 | — |

报告里对"为什么用竞价而不是中央算距离"的回答：每台车用只有自己知道的信息出价——本机地图上的路径长度、是否已定位、是否空闲；auctioneer 不需要地图和规划器；加第三台车不用改 auctioneer。

## 分工

按包划分所有权：A 负责单车能力（`coop_mbot`，每天要上车），B 负责多车协作（`coop_control`，Day 4 前不需要车），两边只通过 `coop_interfaces` 相连。建议 Yan 做 A、Liangzhao 做 B（RIX 控制器的移植提交是 Yan 做的）；工作量相近，想换也可以。所有节点已有初稿，两人的工作是编译、核对、上车调参和补异常处理，不是从零写。

| | A：车端 | B：协作逻辑 |
| --- | --- | --- |
| 包 | `coop_mbot` | `coop_control` |
| 节点 | waypoint_controller、fake_base | auctioneer、bidder、mock_controller |
| 其他 | robot.launch.py、localization.launch.py + amcl.yaml、save_map.sh、场地地图、跨车通信方案 | auction_core + gtest、coordinator/sim.launch.py、record_bag.sh、数据分析脚本 |
| 对方没做完时怎么测 | `ros2 service call /robot1/go_to …` 手动调，fake_base 代替真车 | `sim.launch.py controller:=mock` 用 mock_controller 代替 A 的控制器 |
| 硬件 | 每天上车 | Day 4 起 |

### 两人一起

- [ ] Day 1 上午，1 小时：在一台车上 `colcon build` 三个包，跑通 `sim.launch.py controller:=mock` + `add_target`；接口包冻结并合进 main
- [ ] Day 2 晚上，15 分钟：`sim.launch.py`（A 的控制器 + fake_base）全链路在一台电脑上跑通
- [ ] Day 4：两台真车联调。验收：同一张地图上两车都 `localized: true`；换三组起点，每次赢家都是路径更短的车，并停在目标前 0.3 m ± 0.1 m
- [ ] Day 5：正式录制。至少 10 次试验（含 3 次有挡板），录包，记录分配是否正确、停止位置误差、完成时间、两种出价的差异
- [ ] Day 6：缓冲。Day 4 验收通过后才做：B 做多目标排队，A 做 `coop_perception` 的 AprilTag/LiDAR 目标发现
- [ ] Day 7：README（启动命令、rubric 对照表）、报告、清理仓库（空的 `coop_perception` 删掉），冻结代码

### A 的任务

- [ ] Day 1：上车确认 `/odom`、`/cmd_vel`、`/scan` 在发；`ros2 run tf2_tools view_frames` 记下底盘 frame 名（`base_link` 还是 `base_footprint`），不对就改 `amcl.yaml` 和 `controller.yaml`；`ros2 pkg list | grep nav2_amcl` 确认 AMCL 装了
- [ ] Day 1：跨车通信实验——两台车互发 `demo_nodes_cpp` 的 talker/listener，试 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` + 同一 `ROS_DOMAIN_ID`，当天定下方案并问助教
- [ ] Day 2：`pose_source:=odom` 下真车按 `go_to` 走 3 个航点。验收：每个误差 ≤ 5 cm，不振荡；调 `kp_v`、`max_v`、`min_v`
- [ ] Day 2：阶段 ①：扫图、`save_map.sh arena`、胶带标原点、把地图拷到另一台车
- [ ] Day 3：阶段 ②：`localization.launch.py` 跑通，`pose_source:=map` 下 `go_to` 还能准确到点。验收：`localized: true`，从地图上两个已知点出发到同一目标，停止位置相差 ≤ 10 cm
- [ ] Day 3：按选定方案配好跨车通信，在另一台车上能 `echo /coop/robot_status`

### B 的任务

- [ ] Day 1：`colcon test` 全绿；读懂 `auction_core.hpp` 和 `auctioneer.cpp`，给 `select_winner` 加 2 个自己想到的边界测试
- [ ] Day 2：`sim.launch.py controller:=mock`：换起点赢家跟着变，平局 id 小的赢，连续加 3 个目标都能完成
- [ ] Day 2：用任一张地图起 `nav2_map_server`，验证 `cost_mode:=path` 的 A* 出价和 `GoTo.path` 里的航点合理；调 `inflation_radius`、`waypoint_stride`
- [ ] Day 3：异常路径实测：杀掉一个 bidder 看重播；让 mock 报 FAILED 看重拍；两车同时 MOVING 时加目标看排队行为
- [ ] Day 3：写 `analyze_bag.py`：从包里读 `/coop/bids` 和 `/coop/assignments`，输出每次试验的赢家、两种代价、从 add_target 到 REACHED 的时间
- [ ] Day 4 起：联调时负责记录和录包

### 解耦规则

- 目录就是所有权：A 只改 `coop_mbot/`，B 只改 `coop_control/`。
- 改 `coop_interfaces` 必须两人同意，单独提交。
- 每天收工时 main 必须能编译，`sim.launch.py` 能跑。
- 固定碰头三次：Day 1 上午、Day 2 晚上、Day 4 联调。
- Day 4 之后不加新功能，除非必做部分已经录好。

## 风险与退路

每个风险都有一个不改代码、只换参数的退路；全部触发也还能拿满 rubric。

| 风险 | 什么时候知道 | 退路 |
| --- | --- | --- |
| 跨车通信不通（guide 说车上 ROS 默认只和本机通信） | Day 1 | 一台真车 + 同一块 Pi 上 `robot.launch.py robot_id:=2 fake:=true`；竞价逻辑、服务、消息全部照常演示 |
| AMCL 不收敛或漂（全向底盘、lidar 7 Hz、开环里程计） | Day 3 | `pose_source:=odom` + 卷尺量的 `start_x/y/theta`，地图只用来展示和算 A*（A* 在 odom 位姿上近距离仍然可用） |
| frame 名不是 `base_link` | Day 1 | 改 `amcl.yaml` 的 `base_frame_id` 和 `controller.yaml` 的 `base_frame` |
| `nav2_amcl` 没装或不好用 | Day 1 | `slam_toolbox` 的 localization 模式加载存好的序列化地图，同样发 `map→odom`；再不行就上一行 |
| 两台 Pi 同时跑 lidar + AMCL 耗电，低压断数据 | Day 4 | 换满电电池再开始；演示前不开 Foxglove；AMCL 粒子数降到 300–800 |
| 开环轮子走不准，终点振荡 | Day 2 | 放宽 `linear_tolerance` 到 0.08，降 `kp_v`，升 `min_v` |
| A* 路径贴墙 | Day 2 | 加大 `inflation_radius`（车半径 + 10 cm） |
| 摄像头不稳（guide 自己说的） | — | 目标默认由操作员 `add_target` 给定；自动检测只在 Day 6 有余力时做 |

最小可交付版本（以上全部触发）：一台真车 + 一台虚拟车、odom 定位、直线出价、手动给目标——仍然有 3 个 C++ 节点、7 个自定义接口、话题、服务、slam_toolbox 建的图和 gtest。
