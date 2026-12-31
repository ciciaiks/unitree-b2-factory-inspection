#!/usr/bin/env bash
# Run from a shell with ROS Humble and the built workspace sourced.
set -eo pipefail
cd "$(dirname "$0")/.."
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${B2_TRIAL_DOMAIN:-86}"
export GAZEBO_MASTER_URI="http://127.0.0.1:${B2_TRIAL_PORT:-11586}"
export ROS_LOG_DIR="$(mktemp -d "${TMPDIR:-/tmp}/b2-trial.XXXXXXXX")"
echo "$ROS_LOG_DIR"
if ros2 topic list --no-daemon | grep -Ex '/(clock|cmd_vel|odom)'; then
    echo "Busy ROS domain. Select a free B2_TRIAL_DOMAIN." >&2
    exit 1
fi
cleanup() {
    if [[ -n "${leader:-}" ]] && kill -0 "$leader" 2>/dev/null; then
        kill -TERM -- "-$leader" 2>/dev/null || true
        wait "$leader" || true
    fi
    leader=
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if [[ "${1:-}" == --map ]]; then
    shift
    export B2_PRIOR_DIR="$ROS_LOG_DIR/prior"
    mkdir "$B2_PRIOR_DIR"
    setsid ros2 launch "$PWD/src/b2_gazebo/launch/plant_lio.launch.py" gui:=false use_rviz:=false \
        map_dir:="$B2_PRIOR_DIR" >"$ROS_LOG_DIR/map.log" 2>&1 &
    leader=$!
    timeout 120 ros2 topic echo --once /Odometry nav_msgs/msg/Odometry --field header
    sleep 8
    python3 -u offline_coverage/plant_lio_tour.py --ros-args -p use_sim_time:=true \
        | tee "$B2_PRIOR_DIR/tour.log"
    cleanup
    python3 offline_coverage/plant_matrix.py "$B2_PRIOR_DIR/coverage_plant_lio.yaml" --world-to-map 0 0 0
fi
prior="${B2_PRIOR_DIR:-docs/lio_plant}"
program=integration/joint.py
case "${B2_CASE:-single}" in
    single) ;;
    scored|plant)
        python3 integration/check_connectors.py
        export B2_CAMERAS=1
        program=integration/cycles.py
        ;;
    connector)
        python3 integration/check_connectors.py
        program=integration/validate_ad.py
        ;;
    *) echo "Choose B2_CASE=single, plant, scored or connector" >&2; exit 2 ;;
esac
for map in "$prior/coverage_plant_lio.yaml" src/b2_gazebo/maps/coverage_plant.yaml; do
    python3 offline_coverage/check_prior.py "$map" --world-to-map 0 0 0 --candidate "$prior/candidate.json"
done
python3 -c 'import sys; sys.path.insert(0, "integration"); from mission import Mission; print(Mission().ga.plan()[0])'
setsid bash integration/sim.sh "$@" >"$ROS_LOG_DIR/launch.log" 2>&1 &
leader=$!
timeout 90 ros2 topic echo --once /inspection/image_raw sensor_msgs/msg/Image --field header
timeout 60 ros2 topic echo --once /odom nav_msgs/msg/Odometry --field header
timeout 60 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState --field name
sleep 8
python3 -u "$program" --ros-args -p use_sim_time:=true -p task:=FULL \
    -p speed:=0.48 -p record_dir:="$ROS_LOG_DIR" | tee "$ROS_LOG_DIR/joint.log"
dir=("$ROS_LOG_DIR"/patrol-*)
start=$(sed -n '2p' "$dir/motion.tsv" | cut -f1)
end=$(tail -1 "$dir/motion.tsv" | cut -f1)
sed -n 's/^.*\[avoid\] //p' "$ROS_LOG_DIR/launch.log" | sed 's/ *$//' |
    awk -v start="$start" -v end="$end" 'substr($1,3)+0>=start && substr($1,3)+0<=end' > "$dir/guard.txt"
if [[ "$program" == integration/cycles.py ]]; then
    python3 integration/study.py --run "$dir"
elif [[ "$program" == integration/joint.py ]]; then
    python3 integration/report.py "$dir"
fi
echo "Evidence: $dir"
