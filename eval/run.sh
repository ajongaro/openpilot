#!/usr/bin/env bash
# One command to refresh the radar evaluation.
#   1. copies the eval scripts to the comma
#   2. replays every drive not yet replayed (3 workers) and extracts live data for every new drive
#      (both resume where they left off; they stop by themselves if the car goes onroad,
#      and a watchdog stops them if the car battery sags below 12.1 V)
#   3. copies the results back (with retries: the comma's Wi-Fi drops during long transfers)
#   4. writes results/report.md, results/report_oplong.md and results/report_live.md
#
# usage: eval/run.sh [comma host]      default comma@10.8.18.140
# watch:  ssh comma@10.8.18.140 'tail -f /data/tmp/radar-eval/run_w*.log /data/tmp/radar-eval/live.log'
set -euo pipefail

HOST=${1:-comma@10.8.18.140}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$HERE/../.venv/bin/python"
REMOTE=/data/tmp/radar-eval
SSH=(ssh -o BatchMode=yes -o ConnectTimeout=10 -o ServerAliveInterval=10 "$HOST")

retry() { for i in 1 2 3 4 5 6; do "$@" && return 0; echo "  retry $i..."; sleep 15; done; return 1; }

echo "== checking the comma"
"${SSH[@]}" '[ "$(cat /data/params/d/IsOffroad 2>/dev/null)" = 1 ] || { echo "the car is onroad: try again when parked"; exit 1; }'
if "${SSH[@]}" 'pgrep -f "python (replay_drive|live_extract).py" >/dev/null'; then
  echo "an eval is already running on the comma; waiting for it"
else
  echo "== copying scripts"
  retry rsync -a --timeout=30 "$HERE/replay_drive.py" "$HERE/live_extract.py" "$HERE/battery_guard.py" "$HOST:$REMOTE/"

  echo "== starting workers"
  "${SSH[@]}" "bash -s" <<'E'
set -e
cd /data/tmp/radar-eval && mkdir -p out live
D=/data/media/0/realdata
ALL=$(ls $D | grep -- "--" | sed "s/--[0-9]*$//" | sort -u)
# live extraction: every drive without a .live.npz
LIVE=$(for r in $ALL; do [ -f live/$r.live.npz ] || echo $r; done)
# replay: drives without a result, largest first, split into 3 balanced lists
for r in $ALL; do [ -f out/$r.npz ] || echo "$(ls -d $D/${r}--* | wc -l) $r"; done | sort -rn > remaining.txt
echo "drives to replay: $(wc -l < remaining.txt), to extract live: $(echo $LIVE | wc -w)"
awk '{ b=0; for(i=1;i<3;i++) if(l[i]<l[b]) b=i; l[b]+=$1; s[b]=s[b]" "$2 } END { for(i=0;i<3;i++) print s[i] > ("w"i".txt") }' remaining.txt
export PYTHONPATH=/data/openpilot
# background only the worker itself, never an && chain: a backgrounded chain keeps ssh's stdout open
for i in 0 1 2; do
  if [ -n "$(tr -d ' \n' < w$i.txt 2>/dev/null)" ]; then
    setsid nohup nice -n 19 /usr/local/venv/bin/python replay_drive.py out $(cat w$i.txt) >> run_w$i.log 2>&1 < /dev/null &
  fi
done
if [ -n "$LIVE" ]; then
  setsid nohup nice -n 19 /usr/local/venv/bin/python live_extract.py live $LIVE >> live.log 2>&1 < /dev/null &
fi
sleep 2
if ! pgrep -f battery_guard.py >/dev/null; then
  setsid nohup /usr/local/venv/bin/python battery_guard.py >> battery.log 2>&1 < /dev/null &
fi
sleep 1
true
E
fi

echo "== waiting for the comma (progress every minute)"
while "${SSH[@]}" 'pgrep -f "python (replay_drive|live_extract).py" >/dev/null' 2>/dev/null; do
  "${SSH[@]}" 'cd /data/tmp/radar-eval; echo "  $(date +%T)  replayed $(ls out | wc -l), live $(ls live | wc -l), $(tail -1 battery.log 2>/dev/null)"' 2>/dev/null || echo "  (comma not reachable, retrying)"
  sleep 60
done
"${SSH[@]}" 'cd /data/tmp/radar-eval; grep -h -E "STOP|ERROR|stopping" run_w*.log live.log battery.log 2>/dev/null | tail -5' || true

echo "== copying results"
mkdir -p "$HERE/results/npz" "$HERE/results/live"
retry rsync -a --partial --timeout=30 "$HOST:$REMOTE/out/" "$HERE/results/npz/"
retry rsync -a --partial --timeout=30 "$HOST:$REMOTE/live/" "$HERE/results/live/"

echo "== reports"
"$PY" "$HERE/analyze.py" "$HERE/results" > /dev/null
"$PY" "$HERE/analyze.py" "$HERE/results" --op-long > /dev/null
"$PY" "$HERE/analyze_live.py" "$HERE/results"
echo
echo "Reports: $HERE/results/report.md, report_oplong.md, report_live.md"
