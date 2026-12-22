#!/usr/bin/env bash
# Entry point: ROS environment, then the demo driver.
set -eo pipefail
# shellcheck disable=SC1091
source /ws/devel/setup.bash
exec python3 /opt/raspectloc/docker/run_demo.py "$@"
