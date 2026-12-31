#!/usr/bin/env bash
# Run from the repository root with ROS 2 Humble sourced.
set -eo pipefail
case "$1" in 11|63|83) seed="$1";; *) echo "Choose 11, 63 or 83" >&2; exit 2;; esac
map=$(realpath "${2:?pass the pinned map YAML}")
out=$(realpath -m "${3:?pass a new output directory}")
test -f "$map"
test ! -e "$out"
source /usr/share/gazebo/setup.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((100+seed))
export GAZEBO_MASTER_URI="http://127.0.0.1:$((11800+seed))"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'
export GAZEBO_MODEL_DATABASE_URI="" ALSOFT_DRIVERS=null
trap 'if test -d "$out"; then dpkg-query -W "ros-humble-*" "gazebo*" > "$out/packages.tsv"; printf "%s\n" "${GITHUB_SHA:-local}" > "$out/source.txt"; fi' EXIT
python3 -u -m experiments.gazebo.trial "$seed" "$map" "$out" --policy "${4:-barrier}" --world-seed "${5:-42}"
