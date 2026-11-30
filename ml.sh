#!/usr/bin/env bash
# Runs the ANFIS vs MLP pipeline in Docker (no display needed). Results land in
# data/, results/ and firmware/include/{anfis,mlp}_params.h.
set -euo pipefail
cd "$(dirname "$0")"

export HOST_UID="$(id -u)" HOST_GID="$(id -g)"

exec docker compose run --rm --build -T sim bash scripts/ml.sh "$@"
