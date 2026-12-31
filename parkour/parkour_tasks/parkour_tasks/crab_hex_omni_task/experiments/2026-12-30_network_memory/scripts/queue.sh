#!/usr/bin/env bash
# Runs a queue file's Isaac runs one after another and stops at the first that leaves no result.
# usage: setsid nohup queue.sh QUEUE_FILE LOG &      each line: RESULT_FILE TIMEOUT_S SCRIPT ARGS...   ("#" lines are skipped)
# A run whose result file exists is skipped, so a stopped queue can be started again. "@R" in a line is the results folder.
set -u
Q=$(realpath "$1"); LOG=$2; HERE=$(cd "$(dirname "$0")" && pwd); ROOT=$(cd "$HERE/../../../../../.." && pwd)
R=${MEMORY_SCREEN_RUNS:-/home/nickmagus/krabby/memory-screen-runs}
cd "$ROOT" || exit 1
export OMNI_KIT_ACCEPT_EULA=yes TERM=xterm PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$ROOT/parkour_tasks:$ROOT"
while read -r result limit script args; do
  case "$result" in ""|"#"*) continue;; esac
  result=${result//@R/$R}; args=${args//@R/$R}
  while ps -ww -eo args | grep -qE '^[^ ]*isaac_venv/bin/python.*--headless'; do sleep 10; done      # another session's run
  if [ -s "$result" ]; then echo "[SKIP] $result" >> "$LOG"; continue; fi
  mkdir -p "$(dirname "$result")"; t0=$SECONDS
  systemd-run --user --scope -q -p MemoryMax=45G -p MemorySwapMax=0 timeout --signal=TERM "$limit" \
    /home/nickmagus/krabby/isaac_venv/bin/python "$HERE/$script" $args --headless > "$(dirname "$result")/run.log" 2>&1 < /dev/null
  rc=$?
  if [ -s "$result" ]; then echo "[DONE] $result rc=$rc $((SECONDS - t0)) s" >> "$LOG"
  else echo "[FAILED] $result rc=$rc $((SECONDS - t0)) s" >> "$LOG"; echo "[QUEUE STOPPED]" >> "$LOG"; exit 1; fi
done < "$Q"
echo "[QUEUE DONE]" >> "$LOG"
