#!/usr/bin/env bash
# Run in a dedicated ROS Humble simulation container, with /opt/ros/humble sourced.
set -eo pipefail
out=$(realpath -m "${1:?choose a fresh output directory}")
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
export PYTHONPATH="$PWD:${PYTHONPATH:-}"
export PYTHONUNBUFFERED=1
dpkg-query -W 'ros-humble-*' 'gazebo*' > "$out/packages.tsv"
printf '%s\n' "${GITHUB_SHA:-local}" > "$out/source.txt"
i=0
case "${2:-all}" in
  all) routes=(calibration evaluation validation) ;;
  validation) routes=(validation) ;;
  explore) routes=(explore) ;;
  paired) routes=(gain distance) ;;
  timed) routes=(frontier random) ;;
  *) echo 'Choose all, validation, explore, paired or timed' >&2; exit 2 ;;
esac
for route in "${routes[@]}"; do
  i=$((i+1))
  export ROS_DOMAIN_ID=$((73+i))
  export GAZEBO_MASTER_URI="http://127.0.0.1:$((11453+i))"
  if [[ ${2:-all} == paired || ${2:-all} == timed ]]; then
    python3 -m experiments.field_logs.capture "$out/$route" "$route" "${3:?provide seed}" \
      2>&1 | tee "$out/$route.log"
  else
    python3 -m experiments.field_logs.capture "$out/$route" "$route"
  fi
done
