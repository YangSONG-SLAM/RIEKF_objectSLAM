#!/bin/bash
# Monte-Carlo comparison of RI-EKF, Std-EKF and Ideal-EKF (Table I of the paper).
# Environment: FIRST, LAST (trial numbers = seeds), JOBS (parallel processes),
# OUT_DIR (results; default: a temporary directory), FIGURES=0 to skip main.m.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FIRST="${FIRST:-1}"
LAST="${LAST:-50}"
JOBS="${JOBS:-3}"
FIGURES="${FIGURES:-1}"
OUT_DIR="${OUT_DIR:-$(mktemp -d)}"
export WORK_DIR="$OUT_DIR"
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
PATHS="addpath('$ROOT/Math', '$ROOT/Simulation', '$ROOT/docker/octave_stubs', '$ROOT/docker')"
oct() { octave-cli --quiet --no-window-system --eval "warning('off', 'Octave:data-file-in-path'); $PATHS; $1"; }

echo "[demo] trials $FIRST-$LAST, $JOBS processes, results in $OUT_DIR"
pids=()
total=$((LAST - FIRST + 1))
start=$FIRST
for ((j = 0; j < JOBS; j++)); do
  n=$((total / JOBS + (j < total % JOBS ? 1 : 0)))
  if ((n == 0)); then continue; fi
  FIRST=$start LAST=$((start + n - 1)) oct run_trials &
  pids+=($!)
  start=$((start + n))
done
for p in "${pids[@]}"; do wait "$p"; done

export FIRST LAST
status=0
oct merge_trials | tee "$OUT_DIR/result.txt" || status=$?

if [ "$FIGURES" = 1 ]; then
  # The authors' main.m, unchanged; docker/cached/stattest.m hands it the averages.
  cd "$OUT_DIR"
  if oct "addpath('$ROOT/docker/cached'); set(0, 'defaultfigurevisible', 'off'); main" >main.log 2>&1; then
    echo "[demo] main.m finished, figures: $(find . -name '*.png' | wc -l) PNG files"
  else
    echo "[demo] main.m stopped, see $OUT_DIR/main.log"
    tail -n 5 main.log
  fi
fi
exit "$status"
