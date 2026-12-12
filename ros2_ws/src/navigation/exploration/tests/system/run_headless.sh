#!/usr/bin/env bash
# One headless known-map system-test run, no windows (no Gazebo GUI, no RViz, no terminals).
# Run on the HOST from anywhere; TRAVIS_ros2jazzy must be up. Per run it:
#   1. restarts the Gazebo sim fresh (docker-compose-AWS.sim.yml, Intel GPU, headless)
#   2. starts Nav2 (TurtleBot3 params, AMCL on the scene map)      -> waits until active
#   3. starts the recorder (code version from git on the host)      -> waits for "Recording to"
#   4. starts the exploration node with ros2 run (no RViz): launch-equivalent params with the
#      TurtleBot3 Nav2 params (0.4 m planner inflation), then the arm's run_params/*.yaml
#   5. waits for "Exploration complete", the node exiting, or the sim-time cap
#   6. stops the recorder with SIGINT (it copies the logs and finalises the run folder),
#      then exploration, Nav2 and the sim
#   7. moves the run folder to travis_runs/V2.1_<arm>/<scene>_known_map/ and appends one
#      line to travis_runs/V2.1_<arm>/campaign_log.csv (stop reason, times)
#
# Usage: [GROUP=pilot] run_headless.sh <house|hospital> <whole_route_plan|nearest_first> [cap_sim_s]
#   default caps = 1.5 x the V2.0 known-map mean duration: house 657 s, hospital 3781 s.
# Long runs: start detached so nothing can cut them, and stop with SIGTERM (not Ctrl-C):
#   setsid nohup ./run_headless.sh house nearest_first > /tmp/run.log 2>&1 < /dev/null &
#   kill -TERM <runner pid>       # clean stop: recorder saves the run, then all is stopped
# Keep the laptop on the charger in the "performance" power profile (checked below).
set -euo pipefail

SCENE=${1:?usage: $0 <house|hospital> <whole_route_plan|nearest_first> [cap_sim_s]}
ARM=${2:?usage: $0 <house|hospital> <whole_route_plan|nearest_first> [cap_sim_s]}
case "$SCENE" in
    house)    WORLD=house;    CONFIG=baselines/baseline_house_aws.yaml;    MAP_DIR=/ros2_ws/src/assets/house_amazon; CAP=${3:-657};  PREFIX=house_aws_known_map ;;
    hospital) WORLD=hospital; CONFIG=baselines/baseline_hospital_aws.yaml; MAP_DIR=/ros2_ws/src/assets/hospital;     CAP=${3:-3781}; PREFIX=hospital_aws_known_map ;;
    *) echo "scene must be house or hospital" >&2; exit 2 ;;
esac
case "$ARM" in whole_route_plan|nearest_first) ;; *) echo "arm must be whole_route_plan or nearest_first" >&2; exit 2 ;; esac

C=TRAVIS_ros2jazzy
HERE=$(cd "$(dirname "$0")" && pwd)                       # tests/system on the host
REPO=$(git -C "$HERE" rev-parse --show-toplevel)
SYS=/ros2_ws/src/navigation/exploration/tests/system      # same folder inside the container
STAGE=/tmp/exprun_stage
TB3_NAV2_PARAMS=/ros2_ws/install/nav2/share/nav2/config/nav2_turtle3_jazzy_params.yaml
GROUP=${GROUP:-V2.1_${ARM}}                               # GROUP=pilot keeps uncounted runs apart
DEST="$HERE/travis_runs/${GROUP}/${PREFIX}"
CAMPAIGN="$HERE/travis_runs/${GROUP}/campaign_log.csv"
ROS="source /opt/ros/jazzy/setup.bash && source /ros2_ws/install/setup.bash"
log() { echo "[$(date +%H:%M:%S)] $*"; }
cx() { docker exec "$C" bash -c "$ROS && $1"; }          # run in the TRAVIS container

# ---- preflight -------------------------------------------------------------------------
docker ps --format '{{.Names}}' | grep -qx "$C" || { echo "container $C is not running" >&2; exit 1; }
if cx "pgrep -f '[r]ecorder.py|[r]os2_exploration_node|[n]av2.launch.py|[e]xploration.launch.py' >/dev/null"; then
    echo "ROS processes from a previous run are still alive in $C; stop them first" >&2; exit 1; fi
[[ "$(powerprofilesctl get 2>/dev/null || echo unknown)" == performance ]] || log "WARNING: power profile is not 'performance' (sim will be slow)"
GIT_COMMIT=$(git -C "$REPO" rev-parse HEAD)
GIT_UNCOMMITTED=$(git -C "$REPO" status --porcelain | sed 's/^...//' | paste -sd ';' -)
[[ -z "$GIT_UNCOMMITTED" ]] || log "WARNING: uncommitted changes; the run will be flagged in meta.yaml: $GIT_UNCOMMITTED"
T0_HOST=$(date +%s)

stop_all() {   # SIGINT our processes in the container, then stop the sim
    cx "pkill -INT -f '[r]os2_exploration_node' ; pkill -INT -f '[n]av2.launch.py' ; true" || true
    sleep 10
    cx "pkill -KILL -f '[e]xploration.launch.py|[r]os2_exploration_node|[n]av2.launch.py|[r]ecorder.py|[/]opt/ros/jazzy/lib/nav2_' ; true" >/dev/null 2>&1 || true
    docker compose -f "$REPO/docker-compose-AWS.sim.yml" stop sim >/dev/null 2>&1 || true
}
on_interrupt() {
    log "interrupted: stopping everything"
    cx "pkill -INT -f '[r]ecorder.py'; true"; sleep 15; stop_all; exit 130
}
trap on_interrupt INT TERM HUP   # a detached/background run ignores SIGINT: stop it with kill -TERM <pid>

# ---- 1. fresh sim ------------------------------------------------------------------------
log "run: scene=$SCENE arm=$ARM cap=${CAP}s sim  commit=${GIT_COMMIT:0:7}"
docker exec "$C" rm -rf "$STAGE"
T_SIM=$(date +%s)
WORLD=$WORLD docker compose -f "$REPO/docker-compose-AWS.sim.yml" up -d --force-recreate sim >/dev/null 2>&1
for i in $(seq 1 100); do docker logs --since "$T_SIM" TRAVIS_sim 2>&1 | grep -q "Entity creation successful" && break; sleep 3; done
docker logs --since "$T_SIM" TRAVIS_sim 2>&1 | grep -q "Entity creation successful" || { log "sim did not start"; stop_all; exit 1; }
sleep 5

# ---- 2. Nav2 -----------------------------------------------------------------------------
docker exec -d "$C" bash -c "$ROS && cd $SYS && ./run_with_log.sh nav2 ros2 launch nav2 nav2.launch.py robot:=turtle3 map:=$MAP_DIR/map.yaml"
for i in $(seq 1 120); do
    [[ $(docker exec "$C" bash -c "grep -c 'Managed nodes are active' $STAGE/nav2.log 2>/dev/null || true") -ge 2 ]] && break; sleep 3; done
[[ $(docker exec "$C" bash -c "grep -c 'Managed nodes are active' $STAGE/nav2.log 2>/dev/null || true") -ge 2 ]] || { log "Nav2 did not become active"; stop_all; exit 1; }
log "Nav2 active"

# ---- 3. recorder -------------------------------------------------------------------------
docker exec -d "$C" bash -c "$ROS && cd $SYS && EXPLORATION_GIT_COMMIT='$GIT_COMMIT' EXPLORATION_GIT_UNCOMMITTED='$GIT_UNCOMMITTED' \
    exec ros2 run exploration recorder.py --config $CONFIG --mode known_map \
    --ros-args -p use_sim_time:=true -p lidar.scan_topic:=/panoramic/scan -p lidar.base_frame:=base_footprint \
    > $STAGE/recorder_console.log 2>&1"
for i in $(seq 1 60); do docker exec "$C" grep -q "Recording to" "$STAGE/recorder_console.log" 2>/dev/null && break; sleep 2; done
RUN_DIR_C=$(docker exec "$C" bash -c "grep -o 'Recording to [^ ]*' $STAGE/recorder_console.log | head -1 | cut -d' ' -f3")
[[ -n "$RUN_DIR_C" ]] || { log "recorder did not start"; stop_all; exit 1; }
log "recording to $RUN_DIR_C"

# ---- 4. exploration ----------------------------------------------------------------------
# Started with `ros2 run` (not exploration.launch.py) so the arm's override file can be stacked
# last. node_params_for_run.py writes what the launch file would pass (camera, lidar, map paths,
# inflation from the TurtleBot3 Nav2 params = 0.4 m), using the launch file's own functions.
EXPL_CFG=/ros2_ws/install/exploration/share/exploration/config/exploration_system_parameters.yaml
docker exec -d "$C" bash -c "$ROS && cd $SYS && python3 node_params_for_run.py $STAGE/node_params.yaml $MAP_DIR $TB3_NAV2_PARAMS \
    > $STAGE/node_params.log 2>&1 && ./run_with_log.sh exploration ros2 run exploration ros2_exploration_node.py \
    --ros-args -r __node:=exploration_node --params-file $EXPL_CFG --params-file $STAGE/node_params.yaml \
    --params-file $SYS/run_params/known_map_${ARM}.yaml -p use_sim_time:=true"
sleep 5; docker exec "$C" cat "$STAGE/node_params.log" || true

# ---- 5. wait -----------------------------------------------------------------------------
REASON=""
WALL_LIMIT=$(( CAP * 12 + 1800 ))     # safety net only (RTF floor ~0.08); the sim-time cap is the rule
while :; do
    sleep 20
    if docker exec "$C" grep -q "Exploration complete" "$STAGE/exploration.log" 2>/dev/null; then REASON=complete; break; fi
    if ! cx "pgrep -f '[r]os2_exploration_node' >/dev/null"; then REASON=node_exited; break; fi
    SIM=$(cx "timeout 10 ros2 topic echo --once --field clock.sec /clock 2>/dev/null | head -1" || true)
    SIM=${SIM//[^0-9]/}
    if [[ -n "$SIM" && "$SIM" -ge "$CAP" ]]; then REASON=time_cap; break; fi
    if (( $(date +%s) - T0_HOST > WALL_LIMIT )); then REASON=wall_safety_limit; break; fi
done
SIM_END=$(cx "timeout 10 ros2 topic echo --once --field clock.sec /clock 2>/dev/null | head -1" || true); SIM_END=${SIM_END//[^0-9]/}
log "stop: $REASON at sim ${SIM_END:-?} s"
sleep 5   # let the recorder take the final coverage/status messages

# ---- 6. stop -----------------------------------------------------------------------------
cx "pkill -INT -f '[r]ecorder.py'; true"
for i in $(seq 1 60); do cx "pgrep -f '[r]ecorder.py' >/dev/null" || break; sleep 3; done
cx "pgrep -f '[r]ecorder.py' >/dev/null" && log "WARNING: recorder still alive after 180 s"
stop_all
trap - INT TERM

# ---- 7. file the run ---------------------------------------------------------------------
RUN_NAME=$(basename "$RUN_DIR_C")
SRC="$HERE/runs/$RUN_NAME"
[[ -d "$SRC" ]] || { log "run folder $SRC not found on host"; exit 1; }
mkdir -p "$DEST"
mv "$SRC" "$DEST/"
[[ -f "$CAMPAIGN" ]] || echo "run,scene,arm,stop_reason,sim_end_s,cap_s,wall_s,commit,uncommitted" > "$CAMPAIGN"
echo "$RUN_NAME,$SCENE,$ARM,$REASON,${SIM_END:-},$CAP,$(( $(date +%s) - T0_HOST )),$GIT_COMMIT,\"$GIT_UNCOMMITTED\"" >> "$CAMPAIGN"
log "saved $DEST/$RUN_NAME"
