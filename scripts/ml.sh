#!/usr/bin/env bash
# Inside the container: full ANFIS vs MLP pipeline.
#   1. robot dataset from the simulator, the TSK expert drives
#   2. first ANFIS + MLP on it, then one DAgger round (the models drive,
#      the expert labels) appended to the dataset
#   3. ANFIS + MLP training on robot / Mackey-Glass / sinc2D, export to C
#   4. C export check, closed-loop maze runs with every controller
set -euo pipefail
cd "$(dirname "$0")/.."
python3 -m ml.collect_robot_data
python3 -m ml.train_compare robot
python3 -m ml.collect_robot_data --dagger
python3 -m ml.train_compare
python3 -m ml.verify_c
python3 -m ml.closed_loop
