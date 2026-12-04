#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
export UUV_XDYN_LOCK=/home/nixos/.cache/uuv-twin-axial-g12-real-nix/flake.lock
exec nix develop --offline --no-write-lock-file /home/nixos/.cache/uuv-twin-axial-g12-real-nix --command python3 scripts/run_maze6dof.py "$@"
