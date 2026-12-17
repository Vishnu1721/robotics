#!/usr/bin/env bash
# Backwards-compatible shortcut: scripts/jazzy.sh <cmd> == scripts/rosdev.sh jazzy <cmd>
exec "$(dirname "$0")/rosdev.sh" jazzy "$@"
