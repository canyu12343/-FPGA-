#!/usr/bin/env bash
# Smoke test: does the collected snapshot build and pass on its own?
set -e
echo "=== collected build_vis_sim.sh ==="
bash "/mnt/d/集创赛紫光同创/05_sim/build_vis_sim.sh" 2>&1 | tail -12
