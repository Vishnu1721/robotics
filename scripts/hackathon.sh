#!/usr/bin/env bash
# One entry point for hackathon days. Simulation-only; nothing here talks to a physical robot.
#
#   scripts/hackathon.sh check              disk, memory, tools, Docker (fast, read-only)
#   scripts/hackathon.sh up [humble|jazzy|all]     start Docker Desktop + container(s) (default humble)
#   scripts/hackathon.sh down [humble|jazzy|all]   stop container(s); build volumes are kept
#   scripts/hackathon.sh build [humble|jazzy]      build image + Unitree SDK/ROS 2 workspace (disk-guarded)
#   scripts/hackathon.sh selftest [humble|jazzy|all]  ROS 2 topics/services/actions/pub-sub + DDS interop
#   scripts/hackathon.sh sim                macOS: vendor G1 sim headless + cross-process DDS client
#   scripts/hackathon.sh test               full pytest suite (macOS)
#   scripts/hackathon.sh verify [--quick]   everything above, as a PASS/WARN/FAIL report (+ JSON)
#   scripts/hackathon.sh shell [humble|jazzy]      bash inside a container
#   scripts/hackathon.sh status             containers, images, volumes, disk
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"
ROSDEV="$ROOT/scripts/rosdev.sh"
export CYCLONEDDS_HOME="$ROOT/.local/cyclonedds"  # needed if uv re-syncs the unitree extra

distros() { case "${1:-humble}" in all) echo "humble jazzy" ;; humble|jazzy) echo "$1" ;;
            *) echo "unknown distro '$1' (humble|jazzy|all)" >&2; exit 2 ;; esac; }

check() {
  echo "== disk";   df -h "$ROOT" | awk 'NR==2{print "free " $4 " of " $2 " (" $5 " used)"}'
  echo "== memory"; echo "total $(( $(sysctl -n hw.memsize) / 1024 / 1024 / 1024 )) GiB, $(sysctl -n hw.ncpu) CPUs"
  echo "== tools"
  for t in brew uv git docker cmake ninja clang ffmpeg gh; do
    flag="--version"; [ "$t" = ffmpeg ] && flag="-version"
    if command -v "$t" >/dev/null; then v="$("$t" "$flag" 2>&1 | head -1)"; else v=MISSING; fi
    printf "  %-7s %s\n" "$t" "$v"
  done
  printf "  %-7s %s\n" mjpython "$([ -x .venv/bin/mjpython ] && echo ok || echo MISSING)"
  echo "== docker"
  if docker info >/dev/null 2>&1; then
    docker ps -a --filter name=rbl- --format '  {{.Names}}: {{.Status}}'
  else
    echo "  daemon not running (scripts/hackathon.sh up)"
  fi
}

cmd="${1:-}"; shift || true
case "$cmd" in
  check)    check ;;
  up)       for d in $(distros "${1:-humble}"); do "$ROSDEV" "$d" up; done ;;
  down)     for d in $(distros "${1:-all}"); do "$ROSDEV" "$d" down; done ;;
  build)    d="${1:-humble}"; "$ROSDEV" "$d" build; "$ROSDEV" "$d" up; "$ROSDEV" "$d" build-ws ;;
  selftest) for d in $(distros "${1:-all}"); do echo "===== $d"; "$ROSDEV" "$d" selftest | grep -v '^{"summary'; done ;;
  sim)      uv run python -m practice.practice1.launch_unitree_sim --headless --seconds 2 \
              | grep -vE '^(link|joint|actuator|sensor)_index' | grep -v '^<<' | sed '/^ *$/d'
            uv run python scripts/sim_bridge_check.py --seconds 4 ;;
  test)     uv run pytest -q ;;
  verify)   if [ "${1:-}" = "--quick" ]; then
              uv run python scripts/verify_env.py --no-selftest --json logs/verify_report.json
            else
              uv run python scripts/verify_env.py --json logs/verify_report.json
            fi ;;
  shell)    "$ROSDEV" "${1:-humble}" shell ;;
  status)   for d in humble jazzy; do "$ROSDEV" "$d" status; done ;;
  *)        sed -n '2,14p' "$0"; exit 2 ;;
esac
