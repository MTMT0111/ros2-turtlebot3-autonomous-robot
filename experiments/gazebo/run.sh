#!/usr/bin/env bash
# Run from the TurtleBot repository root with ROS Humble sourced.
set -eo pipefail
out=$(realpath -m "${1:?choose a fresh output directory}")
bench=$(realpath "${2:?pass the path to nav2-run-bench}")
test -f "$bench/nav2_events.py"
test -f maps/my_map_trinary.yaml
mkdir "$out"
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_PATH="$(ros2 pkg prefix --share turtlebot3_gazebo)/models:${GAZEBO_MODEL_PATH:-}"
export GAZEBO_MODEL_DATABASE_URI=""
export TURTLEBOT3_MODEL=burger ROS_LOCALHOST_ONLY=1
# Use one local DDS implementation for the simulator, lifecycle services and action client.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# Loopback uses unicast. Allow ports for all the separate Nav2 and Gazebo processes.
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
export ALSOFT_DRIVERS=null
export PYTHONPATH="$PWD:$bench:${PYTHONPATH:-}"
export PYTHONUNBUFFERED=1
dpkg-query -W 'ros-humble-*' 'gazebo*' > "$out/packages.tsv"
printf '%s\n' "${GITHUB_SHA:-local}" > "$out/source.txt"
i=0
for limit in 1.25 2.30 4.30; do
  i=$((i+1))
  export ROS_DOMAIN_ID=$((70+i))
  export GAZEBO_MASTER_URI="http://127.0.0.1:$((11450+i))"
  echo "Starting trial for $limit m grid budget"
  python3 experiments/gazebo/trial.py "$out/$limit" "$limit" "${3:-0.10}" "${4:-fixed}"
done
cat "$out"/{1.25,2.30,4.30}/events.jsonl > "$out/events.jsonl"
python3 "$bench/nav_bench.py" "$out/events.jsonl" --compare-goals --svg "$out/routes.svg" > "$out/report.json"
python3 -m experiments.gazebo.overlay "$out/report.json" "$out/map.svg"
python3 -m experiments.gazebo.visibility "$out/report.json" > "$out/visibility.json"
python3 -m experiments.gazebo.localization "$out" --svg "$out/localization.svg" > "$out/localization.json"
python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["summary"])' "$out/report.json"
