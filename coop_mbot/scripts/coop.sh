#!/usr/bin/env bash
# coop.sh (owner: A) - the whole demo, one command per machine.
#
#   robot 1:  ros2 run coop_mbot coop.sh robot1 <robot2-ip> [options]
#             lidar -> automatic mapping -> save + send the map -> localize where it stopped
#             -> bidder + auctioneer + Foxglove click station (ws://<robot1-ip>:8766)
#   robot 2:  ros2 run coop_mbot coop.sh robot2 <robot1-ip> --global [options]
#             wait for robot 1's map (keep robot 2 OUTSIDE the arena) -> you place it anywhere,
#             press Enter -> it spins until AMCL finds itself, you confirm -> bidder
#             (or give its pose instead of --global: coop.sh robot2 <robot1-ip> <x> <y> <theta>)
#   laptop:   ros2 run coop_mbot coop.sh laptop <robot1-ip> <robot2-ip>
#             (optional, needs ROS 2 Jazzy + this repo) the click station + auctioneer run here
#             and robot 1's map is saved to ~/maps/arena; pass --laptop <ip> to both robots.
#   anywhere: ros2 run coop_mbot coop.sh stop        # zero /cmd_vel on this robot
#
# Options (robots):
#   --skip-map        use the existing ~/maps/arena (robot 1: no exploring; robot 2: no waiting)
#   --pose X Y TH     robot 1's pose on the map with --skip-map (default 0 0 0 = on the origin)
#   --laptop IP       a laptop runs the station; robots add it to their peers
#   --bag NAME        robot 1 records the auction to ~/bags/NAME (MCAP; open it in Foxglove)
#   --euclid          straight-line bids instead of A* on the map
#   --global          find the pose with AMCL global localization (spins in place; robot 1:
#                     with --skip-map). SPIN=<rad/s> sets the start speed (default 0.6)
#
# Ctrl+C stops everything this script started and sends a zero /cmd_vel.
# x, y in metres, theta in radians (0 = +x, 1.57 = +y), all in the map frame = robot 1's
# start pose when it mapped. Logs of background parts: ~/.ros/coop_logs/.

set -u
BRINGUP=${BRINGUP:-$HOME/mbot_launch/mbot_omni_bringup.launch.py}
MAP=$HOME/maps/arena
LOGS=$HOME/.ros/coop_logs
mkdir -p "$LOGS" "$HOME/maps"

# Everything started directly from here stays on this robot (domain 0, LOCALHOST); only the
# processes the launch files mark as shared get domain 42 + peers.
export ROS_DOMAIN_ID=0 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS

say()  { printf '\n\033[1;36m[coop] %s\033[0m\n' "$*"; }
warn() { printf '\n\033[1;33m[coop] %s\033[0m\n' "$*"; }
die()  { printf '\n\033[1;31m[coop] %s\033[0m\n' "$*"; exit 1; }

PIDS=()          # session ids of what we started (each runs in its own session)
# start NAME LOGFILE|- CMD...   run CMD in the background; LOGFILE "-" = print to this terminal
start() {
    local name=$1 log=$2; shift 2
    if [[ $log == - ]]; then setsid "$@" & else setsid "$@" >"$log" 2>&1 & fi
    PIDS+=("$!"); eval "PID_$name=$!"
}
stop_group() {   # TERM a session, KILL it if still alive after 10 s
    local pid=$1
    kill -0 "$pid" 2>/dev/null || return 0
    kill -TERM -- "-$pid" 2>/dev/null
    for _ in $(seq 20); do kill -0 "$pid" 2>/dev/null || return 0; sleep 0.5; done
    kill -KILL -- "-$pid" 2>/dev/null
}
zero_cmd_vel() {
    timeout 8 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" >/dev/null 2>&1
}
cleanup() {
    local rc=$?
    trap - INT TERM EXIT
    say "stopping..."
    local i
    for ((i=${#PIDS[@]}-1; i>=0; i--)); do stop_group "${PIDS[i]}"; done
    [[ $ROLE == robot* ]] && zero_cmd_vel
    say "stopped."
    exit "$rc"
}

wait_scan() {    # lidar up? restart the bringup once if not (its handshake can fail under load)
    local try
    for try in 1 2; do
        for _ in $(seq 8); do
            timeout 5 ros2 topic echo --once --no-daemon /scan sensor_msgs/msg/LaserScan \
                --field header.frame_id >/dev/null 2>&1 && { say "lidar OK (/scan)"; return 0; }
        done
        [[ -z ${PID_bringup:-} ]] && break
        warn "no /scan yet, restarting the bringup"
        stop_group "$PID_bringup"; start bringup "$LOGS/bringup.log" ros2 launch "$BRINGUP"
    done
    die "no /scan. Check the lidar cable, then: tail $LOGS/bringup.log"
}

start_bringup() {
    if pgrep -f "mbot_omni_bringup.launch.py" >/dev/null; then
        say "bringup already running, using it"
    else
        say "starting the lidar bringup (log: $LOGS/bringup.log)"
        start bringup "$LOGS/bringup.log" ros2 launch "$BRINGUP"
    fi
    wait_scan
}

start_local_foxglove() {   # this robot's own view: /map, /scan, TF (domain 0)
    if ss -ltn 2>/dev/null | grep -q ':8765 '; then return; fi
    start fox_local "$LOGS/foxglove_local.log" ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
}

backup_map() {
    [[ -f $MAP.yaml ]] || return 0
    local d=$HOME/maps/old/$(date +%m%d_%H%M%S)
    mkdir -p "$d" && mv "$MAP".yaml "$MAP".pgm "$d"/ 2>/dev/null; mv "$MAP".pose "$d"/ 2>/dev/null
    say "old map moved to $d"
}

check_odom_zero() {
    local p x y
    p=$(timeout 8 ros2 topic echo --once --no-daemon /odom nav_msgs/msg/Odometry --field pose.pose.position 2>/dev/null)
    x=$(awk '/^x:/{print $2}' <<<"$p"); y=$(awk '/^y:/{print $2}' <<<"$p")
    [[ -z $x ]] && { warn "could not read /odom"; return; }
    if awk -v x="$x" -v y="$y" 'BEGIN{exit !(x*x+y*y > 0.03*0.03)}'; then
        warn "/odom reads x=$x y=$y, not ~0: the map origin will NOT be the tape mark."
        warn "Power-cycle the robot (you may lift it onto the mark), or press Enter to map anyway."
        read -r _
    fi
}

wait_amcl_active() {
    local st
    for _ in $(seq 30); do       # AMCL up? (the lifecycle manager crashes on some installs)
        st=$(timeout 5 ros2 lifecycle get /amcl 2>/dev/null)
        [[ $st == active* ]] && break
        sleep 2
    done
    if [[ $st != active* ]]; then
        warn "AMCL not active, activating map_server and amcl by hand"
        for n in map_server amcl; do
            timeout 15 ros2 lifecycle set /$n configure >/dev/null 2>&1
            timeout 15 ros2 lifecycle set /$n activate >/dev/null 2>&1
        done
    fi
}

wait_localized() {   # $1 = robot id
    local id=$1 st
    wait_amcl_active
    for _ in $(seq 20); do
        st=$(timeout 5 ros2 topic echo --once --no-daemon /robot$id/status coop_interfaces/msg/RobotStatus 2>/dev/null)
        if grep -q "localized: true" <<<"$st"; then
            say "robot $id localized at $(awk '/^x:/{x=$2}/^y:/{y=$2}/^theta:/{t=$2}END{printf "x=%.2f y=%.2f theta=%.2f",x,y,t}' <<<"$st")"
            return 0
        fi
        sleep 1
    done
    warn "robot $id is not localized yet. Check in Foxglove (ws://<this-robot>:8765, 2D, frame map, /scan on the walls?)"
}

# One reading: "amcl_x amcl_y amcl_yaw std_x std_y std_yaw odom_yaw" ("nan" where missing).
loc_probe() {
    python3 - <<'EOF' 2>/dev/null
import math, time, rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
rclpy.init(); n = rclpy.create_node('coop_loc_probe'); a, o = [], []
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', a.append, QoSProfile(
    depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(Odometry, '/odom', o.append, qos_profile_sensor_data)
t = time.time()
while (not a or not o) and time.time() - t < 4:
    rclpy.spin_once(n, timeout_sec=0.1)
yaw = lambda q: 2 * math.atan2(q.z, q.w)
out = ['nan'] * 7
if a:
    p = a[-1].pose; c = p.covariance
    out[:6] = [f'{v:.3f}' for v in (p.pose.position.x, p.pose.position.y, yaw(p.pose.orientation),
                                     math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.sqrt(max(c[35], 0)))]
if o:
    out[6] = f'{yaw(o[-1].pose.pose.orientation):.3f}'
print(' '.join(out))
EOF
}

# AMCL global localization: particles over the whole map, spin in place until they agree.
# Starts map_server + AMCL itself (they keep running; coop.launch.py then gets localization:=false).
global_localize() {
    start loc "$LOGS/localization.log" ros2 launch coop_mbot localization.launch.py map:="$MAP.yaml"
    wait_amcl_active
    local w r ax ay ath sx sy sth oyaw last_yaw turned t0 ok ans
    w=${SPIN:-0.6}
    while true; do
        say "global localization: particles everywhere, now spinning in place (keep clear of the robot)"
        timeout 20 ros2 service call /reinitialize_global_localization std_srvs/srv/Empty "{}" >/dev/null 2>&1 \
            || die "AMCL's /reinitialize_global_localization did not answer: tail $LOGS/localization.log"
        start spin /dev/null ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: $w}}"
        t0=$SECONDS; ok=0; turned=0; last_yaw=nan
        while (( SECONDS - t0 < 60 )); do
            sleep 2
            read -r ax ay ath sx sy sth oyaw <<<"$(loc_probe)"
            if [[ $oyaw != nan && $last_yaw != nan ]]; then
                turned=$(awk -v a="$oyaw" -v b="$last_yaw" -v t="$turned" 'BEGIN{d=a-b; while(d>3.1416)d-=6.2832;
                         while(d<-3.1416)d+=6.2832; if(d<0)d=-d; print t+d}')
                # Not turning (wheels stall at low speed)? Spin faster, up to 1.5 rad/s.
                if awk -v d="$turned" -v e=$((SECONDS - t0)) -v w="$w" 'BEGIN{exit !(e>=6 && d<0.3 && w<1.5)}'; then
                    w=$(awk -v w="$w" 'BEGIN{print w+0.3}'); turned=0; t0=$SECONDS
                    warn "the robot is not turning; spinning faster ($w rad/s)"
                    stop_group "$PID_spin"
                    start spin /dev/null ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: $w}}"
                fi
            fi
            last_yaw=$oyaw
            [[ $ax == nan ]] && continue
            printf '  AMCL x=%6s y=%6s theta=%6s   spread %s m, %s m, %s rad   turned %.1f rad\n' \
                "$ax" "$ay" "$ath" "$sx" "$sy" "$sth" "$turned"
            # converged: at least one full turn and a tight particle cloud
            if awk -v t="$turned" -v a="$sx" -v b="$sy" -v c="$sth" \
                   'BEGIN{exit !(t>=6.3 && a<0.10 && b<0.10 && c<0.15)}'; then ok=1; break; fi
        done
        stop_group "$PID_spin"; zero_cmd_vel
        if [[ $ok == 1 ]]; then say "AMCL converged: x=$ax y=$ay theta=$ath"
        else warn "AMCL did not converge (last: x=$ax y=$ay theta=$ath, spread $sx/$sy m)"; fi
        say "Check it: Foxglove ws://$(my_ip):8765, 2D, frame map, /map + /scan: the scan must lie on the walls.
       Enter = accept,  r = spin again  (if it is wrong, you can also drag a Pose estimate on /initialpose first)"
        read -r ans
        [[ $ans == r* ]] || break
    done
}

station_help() {
    say "READY. Foxglove: open ws://$1:8766, 3D panel, display frame 'map',
       topics /coop/map /coop/markers /coop/robot1/plan /coop/robot2/plan,
       Publish tool -> Point, then click a free spot: the robot with the shorter A* path drives there.
       Ctrl+C here stops everything."
}

# ---------------------------------------------------------------- argument parsing
ROLE=${1:-}; shift || true
SKIP_MAP=0; GLOBAL=0; LAPTOP=""; BAG=""; COST=path; POSE=(0 0 0); POS=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --skip-map) SKIP_MAP=1 ;;
        --laptop)   LAPTOP=${2:?--laptop needs an IP}; shift ;;
        --bag)      BAG=${2:?--bag needs a name}; shift ;;
        --euclid)   COST=euclid ;;
        --global)   GLOBAL=1 ;;
        --pose)     POSE=("${2:?}" "${3:?}" "${4:?}"); shift 3 ;;
        -h|--help)  sed -n '2,27p' "$0"; exit 0 ;;
        *)          POS+=("$1") ;;
    esac
    shift
done
peers() { if [[ -n $LAPTOP ]]; then echo "$1;$LAPTOP"; else echo "$1"; fi; }
my_ip() { hostname -I | awk '{print $1}'; }

case $ROLE in
# ---------------------------------------------------------------- robot 1
robot1)
    [[ ${#POS[@]} -ge 1 ]] || die "usage: coop.sh robot1 <robot2-ip> [--skip-map] [--pose X Y TH] [--laptop IP] [--bag NAME]"
    R2=${POS[0]}
    trap cleanup INT TERM EXIT
    start_bringup
    start_local_foxglove
    if [[ $SKIP_MAP == 0 ]]; then
        check_odom_zero
        backup_map
        STAMP=$(mktemp); trap 'rm -f "$STAMP"; cleanup' INT TERM EXIT
        say "MAPPING. Watch it: Foxglove ws://$(my_ip):8765, frame map, /map /scan /explore/path"
        start explore - ros2 launch coop_mbot fast_explore.launch.py share_to:="$(peers "$R2")"
        until [[ $MAP.pose -nt $STAMP && $MAP.yaml -nt $STAMP ]]; do
            kill -0 "$PID_explore" 2>/dev/null || die "fast_explore stopped before the map was saved"
            sleep 2
        done
        sleep 5                                   # let map_share send it once more
        say "map saved; stopping SLAM and switching to localization"
        stop_group "$PID_explore"; zero_cmd_vel
        read -r -a POSE < "$MAP.pose"
    fi
    [[ -f $MAP.yaml ]] || die "no map at $MAP.yaml"
    LOC=true
    if [[ $SKIP_MAP == 1 && $GLOBAL == 1 ]]; then global_localize; LOC=false
    else say "robot 1 starts at x=${POSE[0]} y=${POSE[1]} theta=${POSE[2]} on the map"; fi
    STATION=true; COORD=true; [[ -n $LAPTOP ]] && { STATION=false; COORD=false; }
    ARGS=(robot_id:=1 peer:="$(peers "$R2")" pose_source:=map cost_mode:=$COST map:="$MAP.yaml"
          bringup:=false localization:=$LOC share_map:=true coordinator:=$COORD station:=$STATION
          start_x:="${POSE[0]}" start_y:="${POSE[1]}" start_theta:="${POSE[2]}")
    [[ -n $BAG && $COORD == true ]] && ARGS+=(bag:="$BAG")
    start coop - ros2 launch coop_control coop.launch.py "${ARGS[@]}"
    wait_localized 1
    if [[ $STATION == true ]]; then station_help "$(my_ip)"; else say "READY. The station runs on the laptop ($LAPTOP)."; fi
    wait "$PID_coop"
    ;;
# ---------------------------------------------------------------- robot 2
robot2)
    [[ ${#POS[@]} -ge 4 || ( $GLOBAL == 1 && ${#POS[@]} -ge 1 ) ]] \
        || die "usage: coop.sh robot2 <robot1-ip> (<x> <y> <theta> | --global) [--skip-map] [--laptop IP]"
    R1=${POS[0]}; X=${POS[1]:-0}; Y=${POS[2]:-0}; TH=${POS[3]:-0}
    trap cleanup INT TERM EXIT
    if [[ $SKIP_MAP == 0 ]]; then
        backup_map
        STAMP=$(mktemp); trap 'rm -f "$STAMP"; cleanup' INT TERM EXIT
        say "waiting for robot 1's map (keep robot 2 OUTSIDE the arena while robot 1 maps)"
        start receive "$LOGS/map_receive.log" ros2 launch coop_mbot map_receive.launch.py peer:="$R1"
        until [[ $MAP.yaml -nt $STAMP ]]; do
            kill -0 "$PID_receive" 2>/dev/null || die "map_receive stopped: tail $LOGS/map_receive.log"
            sleep 2
        done
        sleep 2; stop_group "$PID_receive"
        say "map received: $MAP.yaml"
    fi
    [[ -f $MAP.yaml ]] || die "no map at $MAP.yaml"
    if [[ $GLOBAL == 1 ]]; then
        say "Put robot 2 anywhere in the arena with ~0.3 m free around it (it will spin), then press Enter"
    else
        say "Put robot 2 at x=$X y=$Y theta=$TH on the map (robot 1's mapping start = 0 0 0), then press Enter"
    fi
    read -r _
    start_bringup
    start_local_foxglove
    LOC=true; [[ $GLOBAL == 1 ]] && { global_localize; LOC=false; }
    start coop - ros2 launch coop_control coop.launch.py robot_id:=2 peer:="$(peers "$R1")" \
        pose_source:=map cost_mode:=$COST map:="$MAP.yaml" bringup:=false localization:=$LOC \
        start_x:="$X" start_y:="$Y" start_theta:="$TH"
    wait_localized 2
    say "READY. robot 2 is bidding. Ctrl+C here stops it."
    wait "$PID_coop"
    ;;
# ---------------------------------------------------------------- laptop station
laptop)
    [[ ${#POS[@]} -ge 2 ]] || die "usage: coop.sh laptop <robot1-ip> <robot2-ip>"
    trap cleanup INT TERM EXIT
    start station - ros2 launch coop_mbot station.launch.py peer:="${POS[0]};${POS[1]}" save_map:=true
    station_help "$(my_ip)"
    wait "$PID_station"
    ;;
stop)
    zero_cmd_vel; say "sent a zero /cmd_vel"
    ;;
-h|--help)
    sed -n '2,27p' "$0"
    ;;
*)
    sed -n '2,27p' "$0"; exit 1
    ;;
esac
