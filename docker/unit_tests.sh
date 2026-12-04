#!/usr/bin/env bash
# Run the lab UI unit tests inside the Docker image (no running ROS graph needed).
#   docker/unit_tests.sh            (from the repository root; build the image first)
set -euo pipefail
cd "$(dirname "$0")/.."
docker compose run --rm --no-deps -T lab \
  bash -c "cd /ws/src/arm_lab_ui && python3 -m pytest -q -p no:cacheprovider test"
