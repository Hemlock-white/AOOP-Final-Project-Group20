#!/usr/bin/env bash
# Train PPO on the ShellBot surrogate and upload the run to Hugging Face.
#
# Env:  HF_REPO   target model repo (e.g. user/shellbot-rl, created private if missing)
#       HF_TOKEN  write token, or HF_TOKEN_FILE = path of a file holding it (never printed)
#       RUN_NAME  (default ppo_<date>)   N_ENVS (default nproc)   TOTAL_STEPS (default 30M)
#       MAX_MIN   training time limit in minutes (default 100)    TORCH_THREADS (default 4)
#       SKIP_INSTALL=1 to reuse the current python environment
#       EXTRA_ARGS  more train.py arguments
# Exit status is non-zero if training or the verified upload fails.
set -euo pipefail
set +x
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE"

if [[ -z "${HF_TOKEN:-}" && -n "${HF_TOKEN_FILE:-}" ]]; then
  HF_TOKEN="$(cat "$HF_TOKEN_FILE")"
fi
: "${HF_REPO:?HF_REPO not set}"
: "${HF_TOKEN:?HF_TOKEN not set (or HF_TOKEN_FILE)}"
export HF_REPO HF_TOKEN

RUN_NAME="${RUN_NAME:-ppo_$(date -u +%Y%m%d_%H%M)}"
N_ENVS="${N_ENVS:-$(nproc)}"
TOTAL_STEPS="${TOTAL_STEPS:-30000000}"
MAX_MIN="${MAX_MIN:-100}"
export TORCH_THREADS="${TORCH_THREADS:-4}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-$TORCH_THREADS}" MKL_NUM_THREADS="${MKL_NUM_THREADS:-$TORCH_THREADS}"

PY=python3
if [[ "${SKIP_INSTALL:-0}" != "1" ]]; then
  if [[ ! -x .venv/bin/python ]]; then
    python3 -m venv .venv || { sudo apt-get update -qq && sudo apt-get install -y -qq python3-venv && python3 -m venv .venv; }
  fi
  PY="$HERE/.venv/bin/python"
  "$PY" -m pip install -q --upgrade pip
  "$PY" -m pip install -q torch --index-url https://download.pytorch.org/whl/cpu
  "$PY" -m pip install -q -r requirements.txt
fi

OUT="$HERE/runs/$RUN_NAME"
mkdir -p "$OUT"
echo "run $RUN_NAME: $N_ENVS envs, $TOTAL_STEPS steps max, $MAX_MIN min max -> $OUT"
set +e
"$PY" train.py --out "$OUT" --n-envs "$N_ENVS" --total-steps "$TOTAL_STEPS" --max-minutes "$MAX_MIN" \
  --upload-every-min 20 ${EXTRA_ARGS:-} 2>&1 | tee "$OUT/stdout.log"
TRAIN_RC=${PIPESTATUS[0]}
set -e
echo "train.py exit $TRAIN_RC"

# final upload (also when training failed: logs are useful), verified by listing the repo
UP_RC=0
"$PY" hf_upload.py "$OUT" "$RUN_NAME" || UP_RC=$?
if [[ $TRAIN_RC -ne 0 ]]; then exit "$TRAIN_RC"; fi
exit "$UP_RC"
