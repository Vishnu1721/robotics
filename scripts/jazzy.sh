#!/usr/bin/env bash
# Host-side helper for the persistent ROS 2 Jazzy dev container (rbl-jazzy). Simulation-only.
#
#   scripts/jazzy.sh build      build image rbl/jazzy-dev:0.1 (refuses if < 6 GiB free)
#   scripts/jazzy.sh up         start Docker Desktop if needed, start container (persistent)
#   scripts/jazzy.sh shell      interactive bash in the container (ROS + Unitree env sourced)
#   scripts/jazzy.sh exec CMD   run a command in the container with the env sourced
#   scripts/jazzy.sh build-ws   build unitree_sdk2 + interop probe + unitree_ros2 into /opt/rbl
#   scripts/jazzy.sh selftest   run the ROS 2 / Cyclone DDS / Unitree interop self-test
#   scripts/jazzy.sh status     container, image and volume status + disk usage
#   scripts/jazzy.sh down       stop the container (keeps the /opt/rbl volume)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
COMPOSE=(docker compose -f "$ROOT/docker/compose.yaml")
NAME=rbl-jazzy
MIN_FREE_GIB=6

free_gib() { df -k "$ROOT" | awk 'NR==2{printf "%.1f", $4/1024/1024}'; }

require_disk() {
  local f; f=$(free_gib)
  echo "disk free: ${f} GiB"
  if awk "BEGIN{exit !($f < $MIN_FREE_GIB)}"; then
    echo "Refusing: less than ${MIN_FREE_GIB} GiB free." >&2; exit 1
  fi
}

ensure_docker() {
  if ! docker info >/dev/null 2>&1; then
    echo "starting Docker Desktop..."
    open -a Docker
    for _ in $(seq 1 60); do docker info >/dev/null 2>&1 && return; sleep 3; done
    echo "Docker daemon did not start" >&2; exit 1
  fi
}

in_ctr() { docker exec "$@"; }

case "${1:-}" in
  build)    ensure_docker; require_disk; "${COMPOSE[@]}" build; echo "disk free after: $(free_gib) GiB" ;;
  up)       ensure_docker; "${COMPOSE[@]}" up -d ;;
  shell)    ensure_docker; in_ctr -it "$NAME" bash ;;
  exec)     shift; in_ctr "$NAME" bash -c "source /etc/rbl/rbl_env.sh && $*" ;;
  build-ws) require_disk; in_ctr "$NAME" bash /ws/docker/jazzy/build_workspace.sh "${2:-all}"; echo "disk free after: $(free_gib) GiB" ;;
  selftest) in_ctr "$NAME" bash -c "source /etc/rbl/rbl_env.sh && python3 /ws/docker/jazzy/ros2_selftest.py" ;;
  status)
    docker ps -a --filter "name=^${NAME}$" --format 'container: {{.Names}} {{.Status}} image={{.Image}}'
    docker image ls rbl/jazzy-dev --format 'image: {{.Repository}}:{{.Tag}} {{.Size}}'
    docker volume ls --filter name=rbl_jazzy_opt --format 'volume: {{.Name}}'
    echo "disk free: $(free_gib) GiB" ;;
  down)     "${COMPOSE[@]}" stop ;;
  *)        sed -n '2,13p' "$0"; exit 2 ;;
esac
