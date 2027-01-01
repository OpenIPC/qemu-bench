#!/bin/bash
#
# Install packages on a CI runner without letting a stalled mirror hang the job.
#
#   bash .github/scripts/apt-install.sh <package>...
#
# azure.archive.ubuntu.com stopped answering during an `apt-get update`, and
# apt then sat silent until GitHub cancelled the job at its six-hour limit
# (run 52997085046, Boot t31).  apt's own timeouts did not end it, so every
# step that uses the network runs under timeout(1) and is tried again.
#
# The package lists are refreshed once per job; later calls reuse them.
# Downloading is separate from installing because only the download is safe to
# kill: dpkg stopped halfway leaves the runner's packages broken.
#
set -euo pipefail

[ $# -gt 0 ] || { echo "usage: $0 <package>..." >&2; exit 2; }

TRIES=${APT_TRIES:-3}
UPDATE_SECS=${APT_UPDATE_SECS:-120}
FETCH_SECS=${APT_FETCH_SECS:-300}
STAMP=${RUNNER_TEMP:-/tmp}/apt-lists-updated
NET=(-o Acquire::Retries=3 -o Acquire::http::Timeout=30 -o Acquire::https::Timeout=30)

# $1 seconds, then the command: up to $TRIES attempts.
bounded() {
    local secs=$1 n rc
    shift
    for ((n = 1; n <= TRIES; n++)); do
        rc=0
        sudo timeout -k 10 "$secs" "$@" || rc=$?
        [ "$rc" -eq 0 ] && return 0
        echo "::warning::attempt $n of $TRIES failed (exit $rc, 124 = over ${secs}s): $*"
        [ "$n" -eq "$TRIES" ] || sleep 5
    done
    return "$rc"
}

if [ ! -e "$STAMP" ]; then
    bounded "$UPDATE_SECS" apt-get "${NET[@]}" update
    touch "$STAMP"
fi
bounded "$FETCH_SECS" apt-get "${NET[@]}" install -y --no-install-recommends --download-only "$@"
sudo apt-get install -y --no-install-recommends "$@"
