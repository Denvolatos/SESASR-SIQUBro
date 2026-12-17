#!/usr/bin/env bash
# One real-robot trial (Task 3): checks, rosbag, DWA node, goal, clean stop.
# Needs the zenoh router and bringup running, plus camera + apriltag for follow mode.
#
#   ./run_real_trial.sh goal   r03_1217_goal1 2.5 1.5     # static goal in odom [m]
#   ./run_real_trial.sh follow r03_1217_follow1 1         # follow AprilTag id 1
#
# Ctrl+C stops the robot first, then closes the bag.
# Env: ROBOT=real|sim (default real), BAG_DIR (default ~/group_203/bags), SKIP_ODOM_CHECK=1

set -uo pipefail

usage() { sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'; exit 2; }
fail() { echo "STOP: $*" >&2; exit 1; }

MODE="${1:-}"; NAME="${2:-}"
ROBOT="${ROBOT:-real}"
BAG_DIR="${BAG_DIR:-$HOME/group_203/bags}"
[[ -n "${NAME}" ]] || usage
case "${MODE}" in
    goal) [[ $# -eq 4 ]] || usage; GX="$3"; GY="$4"; WHAT="goal (${GX}, ${GY})" ;;
    follow) [[ $# -eq 3 ]] || usage; TAG="$3"; WHAT="follow tag ${TAG}" ;;
    *) usage ;;
esac
if [[ "${MODE}" == "goal" ]]; then
    for v in "${GX}" "${GY}"; do
        [[ "${v}" =~ ^-?[0-9]+(\.[0-9]+)?$ ]] || fail "'${v}' is not a number"
    done
else
    [[ "${TAG}" =~ ^-?[0-9]+$ ]] || fail "'${TAG}' is not a tag id"
fi

mkdir -p "${BAG_DIR}"
BAG="${BAG_DIR}/${NAME}"
DWA_LOG="${BAG_DIR}/${NAME}_dwa.log"
[[ -e "${BAG}" || -e "${DWA_LOG}" ]] && fail "${NAME} already exists, use a new name"
command -v ros2 > /dev/null || fail "source the workspace first"
PREFIX="$(ros2 pkg prefix lab07_pkg 2> /dev/null)" || fail "lab07_pkg not found, source the workspace"
echo "lab07_pkg from ${PREFIX}"
pgrep -f "[l]ab07_pkg/dwa_node" > /dev/null && fail "a dwa_node is already running, stop it first"

# Sensors alive, and odom at its origin (bringup restarted at the start pose).
timeout 15 ros2 topic echo /scan --once > /dev/null 2>&1 || fail "no /scan, check bringup"
ODOM="$(timeout 15 ros2 topic echo /odom --once --field pose.pose 2> /dev/null)" \
    || fail "no /odom, check bringup"
if [[ "${MODE}" == "goal" && "${SKIP_ODOM_CHECK:-0}" != "1" ]]; then
    python3 - "${ODOM}" << 'PY' || fail "odom is not at the origin: put the robot at the start and restart bringup"
import math
import re
import sys

v = [float(x) for x in re.findall(r'^\s+[xyzw]: (\S+)', sys.argv[1], re.M)]
x, y, yaw = v[0], v[1], math.degrees(2.0 * math.atan2(v[5], v[6]))
yaw = (yaw + 180.0) % 360.0 - 180.0
print(f'odom start: x={x:.3f} y={y:.3f} yaw={yaw:.1f} deg')
sys.exit(0 if math.hypot(x, y) < 0.05 and abs(yaw) < 5.0 else 1)
PY
fi

BAG_PID=""; DWA_PID=""; DONE=0
# Own process group with SIGINT enabled: bash starts background jobs with SIGINT ignored,
# and then Ctrl+C would not reach the DWA node.
spawn() {
    exec python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.setsid()
os.execvp(sys.argv[1], sys.argv[1:])' "$@"
}
stop_group() {
    local pid="$1" i
    [[ -n "${pid}" ]] && kill -0 -- "-${pid}" 2> /dev/null || return 0
    kill -INT -- "-${pid}" 2> /dev/null
    for i in $(seq 50); do kill -0 -- "-${pid}" 2> /dev/null || return 0; sleep 0.1; done
    kill -KILL -- "-${pid}" 2> /dev/null
}
finish() {
    [[ "${DONE}" == "1" ]] && return
    DONE=1
    trap '' INT TERM HUP
    stop_group "${DWA_PID}"      # the node sends zero velocity on shutdown
    timeout 5 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}" > /dev/null 2>&1
    sleep 1
    stop_group "${BAG_PID}"
    local res
    res="$(grep -o 'finished with result: [A-Za-z]*' "${DWA_LOG}" 2> /dev/null | tail -n 1 | awk '{print $NF}')"
    [[ -n "${res}" ]] || res="StoppedByHand"
    echo "$(date +%F_%T),${NAME},${WHAT//,/;},${res}" >> "${BAG_DIR}/r03_trials.csv"
    sync                         # 12/17: a power loss right after a run emptied the files
    echo "=== ${NAME}: ${res} ==="
    if [[ -f "${BAG}/metadata.yaml" ]]; then echo "bag OK: ${BAG}"; else echo "WARNING: no metadata.yaml in ${BAG}"; fi
}
trap finish EXIT
trap 'exit 130' INT TERM HUP

spawn ros2 bag record -o "${BAG}" /odom /scan /camera/landmarks /cmd_vel /goal_pose /nav_result \
    /distance_to_goal /tf /tf_static /ground_truth > "${BAG_DIR}/${NAME}_bag.log" 2>&1 < /dev/null &
BAG_PID=$!
for _ in $(seq 20); do [[ -d "${BAG}" ]] && break; sleep 0.5; done
[[ -d "${BAG}" ]] || fail "rosbag did not start, see ${NAME}_bag.log"
sleep 2

ARGS=(robot:="${ROBOT}" mode:="${MODE}")
[[ "${MODE}" == "follow" ]] && ARGS+=(target_id:="${TAG}")
spawn ros2 launch lab07_pkg dwa.launch.py "${ARGS[@]}" > "${DWA_LOG}" 2>&1 < /dev/null &
DWA_PID=$!
for _ in $(seq 60); do grep -q "DWA node started" "${DWA_LOG}" && break; sleep 0.5; done
grep -q "DWA node started" "${DWA_LOG}" || fail "dwa_node did not start, see ${DWA_LOG}"

echo "=== ${NAME}: ${WHAT} running, Ctrl+C to stop ==="
if [[ "${MODE}" == "goal" ]]; then
    # Wait for both subscribers (dwa_node and rosbag), so the goal is also in the bag.
    timeout 20 ros2 topic pub --once -w 2 /goal_pose geometry_msgs/msg/PoseStamped \
        "{header: {frame_id: odom}, pose: {position: {x: ${GX}, y: ${GY}}}}" > /dev/null \
        || fail "goal not delivered"
fi

LAST=0
while kill -0 -- "-${DWA_PID}" 2> /dev/null; do
    N=$(wc -l < "${DWA_LOG}")
    if (( N > LAST )); then
        sed -n "$((LAST + 1)),${N}p" "${DWA_LOG}" | grep -v "All candidate" | sed 's/^.*\[dwa_node\]: //'
        LAST=${N}
    fi
    [[ "${MODE}" == "goal" ]] && grep -q "finished with result" "${DWA_LOG}" && break
    sleep 0.3
done
