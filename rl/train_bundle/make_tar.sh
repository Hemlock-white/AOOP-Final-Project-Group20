#!/usr/bin/env bash
# Pack the self-contained bundle: train_bundle/ + shellbot_rl/ (with the map) -> shellbot_rl_bundle.tgz
set -euo pipefail
RL="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${1:-$RL/shellbot_rl_bundle.tgz}"
tar -C "$RL" --exclude='__pycache__' --exclude='.venv' --exclude='runs' -czf "$OUT" train_bundle shellbot_rl
echo "$OUT"
