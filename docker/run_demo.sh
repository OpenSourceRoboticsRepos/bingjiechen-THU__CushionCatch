#!/usr/bin/env bash
# Runs the demo offline; ends by itself. N_THROWS sets the size of the small batch.
set -euo pipefail
cd /opt/cc
timeout 1500 python docker/demo.py
