#!/usr/bin/env bash
# SIM PC: start Gazebo and spawn N robots, then keep running until Ctrl+C.
# The robot controllers run elsewhere (run_controllers.sh, same or another PC).
#
#   bash run_sim.sh WORLD N
#   SPAWN="x,y x,y ..." bash run_sim.sh intel_lite 20
#   HEADLESS=false ...        # with the Gazebo window (slower)
#   BATCH=5 ...               # robots spawned together before waiting for their odometry (default 5)
#
# Same ROS domain (78) as run_world.sh. ROS_AUTOMATIC_DISCOVERY_RANGE defaults to SUBNET so the
# other PC can see the robots. Gazebo's own transport (GZ_PARTITION) stays on this PC.
# Prints the real-time factor every 30 s.

set -u

WORLD=${1:?usage: bash run_sim.sh WORLD N}
NUM_ROBOTS=${2:?usage: bash run_sim.sh WORLD N}
HEADLESS=${HEADLESS:-true}
BATCH=${BATCH:-5}
SPAWN=${SPAWN:-"0,0 3,2 -3,-2 2,-3.5 -3.5,-0.5"}
read -r -a POINTS <<<"$SPAWN"
if [ "${#POINTS[@]}" -lt "$NUM_ROBOTS" ]; then
    echo "only ${#POINTS[@]} spawn points for $NUM_ROBOTS robots, add more with SPAWN=\"x,y x,y ...\""
    exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/create3_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_RECORD:-78}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}
export GZ_PARTITION=run_sim

LOG_DIR=${LOG_DIR:-$HOME/create3_ws/runs/sim_${WORLD}_$(date +%Y%m%d_%H%M%S)}
mkdir -p "$LOG_DIR"
PIDS=()

start() {
    local logfile=$1; shift
    setsid "$@" >"$logfile" 2>&1 &
    PIDS+=($!)
}

stop_all() {
    local pid
    for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null; kill -TERM -- "-$pid" 2>/dev/null; done
    for _ in $(seq 15); do
        local alive=0
        for pid in "${PIDS[@]}"; do kill -0 -- "-$pid" 2>/dev/null && alive=1; done
        [ $alive -eq 0 ] && break
        sleep 1
    done
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    PIDS=()
    fastdds shm clean >/dev/null 2>&1
}
trap 'echo; echo "Stopping simulation..."; stop_all; exit 0' INT TERM

wait_topic() {
    local deadline=$((SECONDS + $2))
    while [ $SECONDS -lt $deadline ]; do
        timeout 15 ros2 topic echo "$1" --once >/dev/null 2>&1 && return 0
        sleep 2
    done
    return 1
}

echo "World $WORLD, $NUM_ROBOTS robots, ROS_DOMAIN_ID=$ROS_DOMAIN_ID, logs in $LOG_DIR"

# 1. simulation
start "$LOG_DIR/sim.txt" ros2 launch create3_lite_sim sim_lite.launch.py world:=$WORLD headless:=$HEADLESS
if ! wait_topic /clock 120; then
    echo "no /clock after 120 s (see $LOG_DIR/sim.txt)"; stop_all; exit 1
fi

# 2. robots, BATCH at a time, then wait for their odometry
ID=0
while [ $ID -lt "$NUM_ROBOTS" ]; do
    LAST=$((ID + BATCH - 1)); [ $LAST -ge "$NUM_ROBOTS" ] && LAST=$((NUM_ROBOTS - 1))
    for i in $(seq $ID $LAST); do
        X=${POINTS[$i]%,*}; Y=${POINTS[$i]#*,}
        echo "  spawning robot_$i at ($X, $Y)"
        start "$LOG_DIR/spawn_$i.txt" ros2 launch create3_lite_sim create3_lite_spawn.launch.py \
            namespace:=robot_$i x:=$X y:=$Y yaw:=0.0
        sleep 2
    done
    for i in $(seq $ID $LAST); do
        if ! wait_topic /robot_$i/odom 180; then
            echo "  no odometry from robot_$i after 180 s (see $LOG_DIR/spawn_$i.txt)"; stop_all; exit 1
        fi
    done
    ID=$((LAST + 1))
done
echo "READY: $NUM_ROBOTS robots. Start run_controllers.sh now (this PC or the control PC). Ctrl+C here to stop."

# 3. keep running; report the real-time factor
while true; do
    rtf=$(timeout 10 gz topic -e -t /stats -n 1 2>/dev/null | awk '/real_time_factor/{print $2}')
    echo "  $(date +%T)  real-time factor ${rtf:-?}"
    sleep 30
done
