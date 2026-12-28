#!/usr/bin/env bash
# Scores drivers on both robot sets and the bar's three seeds, one after another (about 3 min each).
# usage: run_scores.sh OUT DRIVER...    DRIVER: teacher (the servo the network copies), or NAME=CHECKPOINT
# NET_OPTS: more of check_rise.py's options for the checkpoints (--knee-bands-before-12-27 for one trained before then)
# RUN: the launcher, called as RUN <timeout_s> <out_dir> <script> args... (one Isaac process under the shared GPU lock)
set -u
OUT=${1:?out}; shift
CHECK=$(cd "$(dirname "$0")/../.." && pwd)/2026-12-18_p6a2_servos_check/scripts/check_rise.py
for seed in 4242 4243 4244; do for set in fr all; do for d in "$@"; do
  if [ "$d" = teacher ]; then who=(--servo priv); else who=(--servo net --ckpt "${d#*=}" ${NET_OPTS:-}); fi
  dir="$OUT/${d%%=*}_${set}_$seed"
  [ -s "$dir/check.json" ] || $RUN 1200 "$dir" "$CHECK" "${who[@]}" --knee-set $set --slop --repeats 4 --kp 20 --unwind-s 4 --seed $seed
  [ -s "$dir/check.json" ] && echo "[DONE] $dir" || echo "[NO SCORE] $dir"
done; done; done
echo "[ALL DONE]"
