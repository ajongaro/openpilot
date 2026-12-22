#!/bin/bash
# Push these eval scripts to the home server and republish https://comma.grove.lan from its data.
#
# usage: eval/deploy.sh [host]     (default therver.local)
#
# The server runs the whole evaluation itself every night (its ~/Admin/scripts/comma-nightly.sh) and keeps
# the results. This only updates the code it runs, then rebuilds and publishes the page without touching
# the comma.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
HOST="${1:-therver.local}"
rsync -a --delete --exclude results --exclude __pycache__ "$HERE/" "$HOST:Admin/comma/openpilot-radar/eval/"
ssh -o BatchMode=yes "$HOST" 'bash ~/Admin/scripts/comma-nightly.sh --publish-only'
