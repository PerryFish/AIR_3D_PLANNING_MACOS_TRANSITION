#!/usr/bin/env bash
set -euo pipefail

PROJECT_ROOT="/home/nuaa/ZHY/3DPlanner"
PACKAGE_NAME="uav_frontier_exploration_3d_ros2"

project_patterns=(
  "${PROJECT_ROOT}"
  "${PACKAGE_NAME}"
  "frontier_test.world"
  "frontier_test_with_uav.world"
  "frontier_test_with_uav_local.world"
)

process_patterns=(
  "gzserver.*frontier_test"
  "gzserver.*frontier_test_with_uav"
  "gzserver.*frontier_test_with_uav_local"
  "spawn_entity.py.*simple_uav"
  "ros2 launch .*${PACKAGE_NAME}"
  "run_gazebo_frontier_headless.sh"
  "run_gazebo_follow_path_headless.sh"
  "run_exploration_loop_headless.sh"
  "run_exploration_loop_with_rviz.sh"
  "frontier_explorer_node"
  "path_following_uav_simulator"
  "simulated_octomap_publisher"
  "simulated_exploration_mapper"
  "exploration_manager_node"
  "exploration_loop_monitor"
  "smoke_test_monitor"
  "gazebo_follow_path_monitor"
  "fake_odom_publisher"
  "fake_octomap_publisher"
)

list_project_pids() {
  local self_pid="$$"
  local pid ppid args pattern
  declare -A parent=()
  declare -A command=()
  declare -A selected=()
  declare -A protected=()

  while read -r pid ppid args; do
    [ -n "${pid:-}" ] || continue
    parent["$pid"]="$ppid"
    command["$pid"]="${args:-}"

    local project_context=0
    for pattern in "${project_patterns[@]}"; do
      if [[ "${args:-}" == *"${pattern}"* ]]; then
        project_context=1
        break
      fi
    done

    local target=0
    for pattern in "${process_patterns[@]}"; do
      if [[ "${args:-}" =~ ${pattern} ]]; then
        target=1
        break
      fi
    done

    if [ "$project_context" -eq 1 ] && [ "$target" -eq 1 ] && [ "$pid" != "$self_pid" ]; then
      selected["$pid"]=1
    fi
  done < <(ps -eo pid=,ppid=,args=)

  pid="$self_pid"
  while [ -n "${pid:-}" ] && [ "$pid" != "0" ]; do
    protected["$pid"]=1
    pid="${parent[$pid]:-}"
  done
  for pid in "${!protected[@]}"; do
    unset "selected[$pid]"
  done

  local changed=1
  while [ "$changed" -eq 1 ]; do
    changed=0
    for pid in "${!command[@]}"; do
      [ "$pid" != "$self_pid" ] || continue
      [ -z "${protected[$pid]:-}" ] || continue
      [[ "${command[$pid]}" != *"ros2 daemon"* ]] || continue
      if [ -z "${selected[$pid]:-}" ] && [ -n "${selected[${parent[$pid]}]:-}" ]; then
        selected["$pid"]=1
        changed=1
      fi
    done
  done

  for pid in "${!selected[@]}"; do
    echo "$pid"
  done | sort -n
}

print_matches() {
  local pids=("$@")
  if [ "${#pids[@]}" -eq 0 ]; then
    echo "No project Gazebo/ROS processes to clean."
    return
  fi
  echo "Project Gazebo/ROS processes to clean:"
  ps -o pid=,ppid=,stat=,args= -p "$(IFS=,; echo "${pids[*]}")" || true
}

mapfile -t pids < <(list_project_pids)
print_matches "${pids[@]}"

if [ "${#pids[@]}" -gt 0 ]; then
  kill -TERM "${pids[@]}" 2>/dev/null || true
  sleep 2
fi

mapfile -t remaining < <(list_project_pids)
if [ "${#remaining[@]}" -gt 0 ]; then
  echo "Project processes still alive after SIGTERM; sending SIGKILL:"
  ps -o pid=,ppid=,stat=,args= -p "$(IFS=,; echo "${remaining[*]}")" || true
  kill -KILL "${remaining[@]}" 2>/dev/null || true
  sleep 0.5
fi

mapfile -t final < <(list_project_pids)
if [ "${#final[@]}" -gt 0 ]; then
  echo "WARNING: some project processes are still alive:"
  ps -o pid=,ppid=,stat=,args= -p "$(IFS=,; echo "${final[*]}")" || true
  exit 1
fi

echo "Project Gazebo/ROS cleanup complete."
