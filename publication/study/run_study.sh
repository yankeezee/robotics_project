#!/usr/bin/env bash
set -eo pipefail
source /work/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
export XDG_RUNTIME_DIR=/tmp/study-runtime
mkdir -p "$XDG_RUNTIME_DIR"
chmod 700 "$XDG_RUNTIME_DIR"
runs="/study/$1"
workers="${2:-4}"
package_dir=/work/install/hunav_webots_wrapper
tree_dir=/work/src/hunav_webots_wrapper/behavior_trees
mkdir -p "$tree_dir"
for id in 2 3; do
if [ "${STUDY_TREE:-}" = waypoints ]; then
    cp /study/oncoming_behavior.xml "$tree_dir/study__agent_${id}_bt.xml"
    continue
fi
cat >"$tree_dir/study__agent_${id}_bt.xml" <<'TREE'
<root BTCPP_format="4" main_tree_to_execute="StudyMovement">
  <BehaviorTree ID="StudyMovement">
    <RegularNav agent_id="{id}" time_step="{dt}"/>
  </BehaviorTree>
</root>
TREE
done
manager=/work/install/hunav_agent_manager/lib/hunav_agent_manager
world=/project/pedestrian_navigation/worlds/study.wbt
case_count="${STUDY_LIMIT:-$(wc -l <"$runs/schedule.txt")}"

worker() {
    local offset="$1"
    local loader_pid manager_pid directory
    local -a render
    export ROS_DOMAIN_ID="$((170+offset))"
    "$manager/hunav_loader" --ros-args -p simulator:=Webots -p map:=study -p yaml_base_name:=study -p publish_people:=false >"$runs/loader-$offset.log" 2>&1 &
    loader_pid=$!
    trap "kill -TERM $loader_pid 2>/dev/null || true" EXIT
    for ((i=offset; i<case_count; i+=workers)); do
        slug="$(sed -n "$((i+1))p" "$runs/schedule.txt" | tr -d '\r')"
        directory="$runs/$slug"
        if [ -s "$directory/summary.json" ]; then
            continue
        fi
        echo "START $slug" 
        render=(--no-rendering)
        if grep -Fq '"capture": true' "$directory/meta.json"; then
            render=()
        fi
        "$manager/hunav_agent_manager" --ros-args -p publish_tf:=false -p publish_sfm_forces:=false >"$directory/hunav.log" 2>&1 &
        manager_pid=$!
        set +e
        STUDY_CASE="$directory/meta.json" STUDY_OUTPUT="$directory" timeout 170 \
            xvfb-run -a -s '-screen 0 960x640x24' "$WEBOTS_HOME/webots" \
            --batch --mode=fast --stdout --stderr "${render[@]}" "--port=$((12590+offset))" "$world" >"$directory/webots.log" 2>&1
        status=$?
        kill -TERM "$manager_pid" 2>/dev/null
        wait "$manager_pid" 2>/dev/null
        set -e
        printf '%s\n' "$status" >"$directory/exit_code.txt"
        echo "END $slug exit=$status"
    done
}
pids=()
for ((worker_index=0; worker_index<workers; worker_index++)); do
    worker "$worker_index" &
    pids+=("$!")
done
for pid in "${pids[@]}"; do
    wait "$pid"
done
