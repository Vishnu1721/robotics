#!/usr/bin/env bash
# Host-side helper for the persistent ROS 2 dev containers. Simulation-only.
#
#   scripts/rosdev.sh <jazzy|humble> build      build image rbl/<distro>-dev:0.1 (refuses if < 6 GiB free)
#   scripts/rosdev.sh <jazzy|humble> up         start Docker Desktop if needed, start ONLY that container
#   scripts/rosdev.sh <jazzy|humble> shell      interactive bash (ROS + Unitree env sourced)
#   scripts/rosdev.sh <jazzy|humble> exec CMD   run a command with the env sourced
#   scripts/rosdev.sh <jazzy|humble> build-ws   build unitree_sdk2 + interop probe + unitree_ros2 into /opt/rbl
#   scripts/rosdev.sh <jazzy|humble> selftest   ROS 2 nodes/topics/services/actions + Cyclone DDS + Unitree interop
#   scripts/rosdev.sh <jazzy|humble> status     container, image and volume status + disk usage
#   scripts/rosdev.sh <jazzy|humble> down       stop the container (keeps its /opt/rbl volume)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
COMPOSE=(docker compose -f "$ROOT/docker/compose.yaml")
MIN_FREE_GIB=6

DISTRO="${1:-}"
case "$DISTRO" in
  jazzy|humble) shift ;;
  *) sed -n '2,11p' "$0"; exit 2 ;;
esac
NAME="rbl-$DISTRO"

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

ensure_running() {
  if [ "$(docker inspect -f '{{.State.Running}}' "$NAME" 2>/dev/null)" != "true" ]; then
    echo "$NAME is not running: scripts/rosdev.sh $DISTRO up" >&2; exit 1
  fi
}

case "${1:-}" in
  build)    ensure_docker; require_disk; "${COMPOSE[@]}" build "$DISTRO"; echo "disk free after: $(free_gib) GiB" ;;
  up)       ensure_docker; "${COMPOSE[@]}" up -d "$DISTRO" ;;
  shell)    ensure_docker; ensure_running; docker exec -it "$NAME" bash ;;
  exec)     shift; ensure_running; docker exec "$NAME" bash -c "source /etc/rbl/rbl_env.sh && $*" ;;
  build-ws) ensure_running; require_disk; docker exec "$NAME" bash /ws/docker/common/build_workspace.sh "${2:-all}"
            echo "disk free after: $(free_gib) GiB" ;;
  selftest) ensure_running; docker exec "$NAME" bash -c "source /etc/rbl/rbl_env.sh && python3 /ws/docker/common/ros2_selftest.py" ;;
  status)
    docker ps -a --filter "name=^${NAME}$" --format 'container: {{.Names}} {{.Status}} image={{.Image}}'
    docker image ls "rbl/${DISTRO}-dev" --format 'image: {{.Repository}}:{{.Tag}} {{.Size}}'
    docker volume ls --filter "name=rbl_${DISTRO}_opt" --format 'volume: {{.Name}}'
    echo "disk free: $(free_gib) GiB" ;;
  down)     "${COMPOSE[@]}" stop "$DISTRO" ;;
  *)        sed -n '2,11p' "$0"; exit 2 ;;
esac
