#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

cd "$REPO_ROOT"

echo "[1/11] test_smoke (RMUL)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c

echo "[2/11] test_smoke (RMUC)"
./tests/host/run_host_test.sh tests/host/test_smoke.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[3/11] test_peripheral"
./tests/host/run_host_test.sh tests/host/test_peripheral.c

echo "[4/11] test_devices"
./tests/host/run_host_test.sh tests/host/test_devices.c

echo "[5/11] test_protocols (RMUL)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c

echo "[6/11] test_protocols (RMUC)"
./tests/host/run_host_test.sh tests/host/test_protocols.c caliper/src/app/app_protocol.c -DREFEREE_MODE_RMUC=1

echo "[7/11] test_algorithms"
./tests/host/run_host_test.sh tests/host/test_algorithms.c

echo "[8/11] test_ladrc"
./tests/host/run_host_test.sh tests/host/test_ladrc.c caliper/src/app/app_task.c

echo "[9/11] test_robot (RMUL)"
./tests/host/run_host_test.sh tests/host/test_robot.c caliper/src/app/app_robot_ctrl.c caliper/src/app/app_task.c

echo "[10/11] test_robot (RMUC)"
./tests/host/run_host_test.sh tests/host/test_robot.c caliper/src/app/app_robot_ctrl.c caliper/src/app/app_task.c -DREFEREE_MODE_RMUC=1

echo "[11/11] test_debug"
./tests/host/run_host_test.sh tests/host/test_debug.c caliper/src/app/app_debug.c caliper/src/app/app_robot_ctrl.c caliper/src/app/app_task.c

echo "All 11 host test runs passed."
