#!/usr/bin/env bash
# Re-create sdk/ clones at the exact commits recorded in sdk/versions.tsv.
# Shallow, no submodules, Git LFS smudge disabled (no large model weights).
# Usage: scripts/fetch_sdks.sh            # clone missing repos at pinned commits
#        scripts/fetch_sdks.sh --record   # rewrite sdk/versions.tsv from current clones
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SDK="$ROOT/sdk"
LOCK="$SDK/versions.tsv"
export GIT_LFS_SKIP_SMUDGE=1

if [ "${1:-}" = "--record" ]; then
  printf "name\turl\tref\tcommit\tcommit_date\n" > "$LOCK"
  for d in "$SDK"/*/; do
    [ -d "$d/.git" ] || continue
    n="$(basename "$d")"
    url="$(git -C "$d" remote get-url origin)"
    ref="$(git -C "$d" describe --tags --exact-match 2>/dev/null || git -C "$d" rev-parse --abbrev-ref HEAD)"
    printf "%s\t%s\t%s\t%s\t%s\n" "$n" "$url" "$ref" "$(git -C "$d" rev-parse HEAD)" "$(git -C "$d" log -1 --format=%cs)" >> "$LOCK"
  done
  echo "Recorded $(($(wc -l < "$LOCK") - 1)) repos in $LOCK"
  exit 0
fi

avail_kb=$(df -k "$ROOT" | awk 'NR==2{print $4}')
if [ "$avail_kb" -lt $((3 * 1024 * 1024)) ]; then
  echo "Refusing: less than 3 GiB free on disk." >&2; exit 1
fi

tail -n +2 "$LOCK" | while IFS=$'\t' read -r name url ref commit _date; do
  dest="$SDK/$name"
  if [ -d "$dest/.git" ]; then echo "skip $name (exists)"; continue; fi
  git init -q "$dest"
  git -C "$dest" remote add origin "$url"
  git -C "$dest" -c filter.lfs.smudge= -c filter.lfs.required=false fetch -q --depth 1 origin "$commit"
  git -C "$dest" -c filter.lfs.smudge= -c filter.lfs.required=false -c advice.detachedHead=false checkout -q FETCH_HEAD
  echo "ok   $name @ ${commit:0:12}"
done
