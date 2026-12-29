#!/usr/bin/env bash
# CONTROL PC (or the same PC): run the controllers of N robots that run_sim.sh has spawned.
# Waits until all robots are visible, runs for SIM_SECONDS of sim time, then stops them.
#
#   bash run_controllers.sh N SIM_SECONDS [OUT_DIR]
#   CONTROLLER=motion_memory bash run_controllers.sh 20 720     # policy (default motion_segment)
#   PROCS=2 bash run_controllers.sh 50 720                      # split the robots over 2 processes
#
# Logs: OUT_DIR/drift_log<ID>.csv (same format as run_world.sh). OUT_DIR must be new.

set -u

NUM_ROBOTS=${1:?usage: bash run_controllers.sh N SIM_SECONDS [OUT_DIR]}
SIM_SECONDS=${2:?usage: bash run_controllers.sh N SIM_SECONDS [OUT_DIR]}
CONTROLLER=${CONTROLLER:-motion_segment}
PROCS=${PROCS:-1}
OUT_DIR=${3:-$HOME/create3_ws/runs/ctrl_${CONTROLLER}_${NUM_ROBOTS}_$(date +%Y%m%d_%H%M%S)}

if [ -e "$OUT_DIR" ] && [ -n "$(ls -A "$OUT_DIR" 2>/dev/null)" ]; then
    echo "$OUT_DIR is not empty, choose a new folder"; exit 1
fi
mkdir -p "$OUT_DIR"

set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/create3_ws/install/setup.bash"
set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID_RECORD:-78}
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}

echo "$NUM_ROBOTS robots ($CONTROLLER) in $PROCS process(es), $SIM_SECONDS s of sim time -> $OUT_DIR"

PIDS=()
trap 'echo; echo "Stopping controllers..."; for p in "${PIDS[@]}"; do kill -TERM $p 2>/dev/null; done; wait' INT TERM

PER=$(( (NUM_ROBOTS + PROCS - 1) / PROCS ))
FIRST=0
P=0
while [ $FIRST -lt "$NUM_ROBOTS" ]; do
    N=$PER; [ $((FIRST + N)) -gt "$NUM_ROBOTS" ] && N=$((NUM_ROBOTS - FIRST))
    python3 -m my_create3_controller.multi_controller --n $N --first $FIRST \
        --sim-seconds "$SIM_SECONDS" --out "$OUT_DIR" --controller "$CONTROLLER" \
        > >(sed -u "s/^/[proc $P] /") 2>&1 &
    PIDS+=($!)          # PID of python itself (stopped with TERM: it stops the robots first)
    FIRST=$((FIRST + N)); P=$((P + 1))
done
wait
echo "Done. Logs in $OUT_DIR"
