# Driver time / units migration — 2026-11-19 offline evidence

Implementation contract: [TIME_UNITS](../TIME_UNITS.md). CAT launch and calibration
usage: [cat_bringup](../../cat_robot/cat_bringup/README.md).
This is offline evidence, not simulation or hardware acceptance.

## Source and environment

Initial repositories were clean. Work is uncommitted on dedicated feature branches;
main/master, upstream, SDK source and adopted calibration/TF were not changed.

| Repository | Full base HEAD | Working branch |
|---|---|---|
| livox_ros2_driver | `425ae2ca38b7ba336dc56d66712bfb9291221538` | `feat/driver-time-units-20261119` |
| cat_robot | `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555` | `feat/livox-driver-time-units-20261119` |
| recovery_exploration | `5421947701cb996cb78f0a30983303df00b6f847` | `feat/livox-driver-time-units-20261119` |

Workspace: `/home/uedalab/ros2_ws`. Full logs and scripts:
`log/livox_driver_migration_20261119/` (generated, not committed).
`repositories.json`, `source_manifest.json`, `*.diff` and `*.status` capture full
SHAs, tracked dirty diffs, new-file diffs, input hashes and source identity.
`environment.txt` records the clean build environment; `versions.txt` records dependencies.
Ubuntu 22.04.5, ROS 2 Humble, Python 3.10.12, GCC 11.4.0, pytest 6.2.5,
numpy 1.21.5; rclcpp 16.0.21 and rclpy 3.3.22.

Existing SDK v2.3.1 source:
`build/ninja-relwithdebinfo/livox_sdk_vendor/livox-sdk-v2.3.1-prefix/src/livox-sdk-v2.3.1`,
SHA `14c533dd7175bd90a6b568c0aa1733f35d36cb89`, clean. Built into this run's
`build/livox_driver_migration_20261119/sdk_install`, with no download/install of
new dependencies. ROS build and install roots are respectively
`build/livox_driver_migration_20261119/ros` and
`install/livox_driver_migration_20261119`. All were new outputs for this migration;
subsequent fixes rebuilt only within those outputs. Maximum two compiler workers,
sequential colcon package executor.

## Inputs and commands

Fixtures were read before execution. The pre-change Python clock/IMU baseline
passed 17 tests (exit 0), saved in `baseline.log`:

```bash
source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest -q \
  src/cat_robot/cat_bringup/test/test_horizon_time_bridge.py \
  src/cat_robot/cat_bringup/test/test_horizon_imu.py
```

Build/rebuild and final tests were run from the workspace with these exact wrappers
(the scripts contain complete commands and output destinations):

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_driver_migration_20261119/build.sh
# SDK configure/build exit 0; initial ROS build exit 2 (see failures below).
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_driver_migration_20261119/rebuild.sh
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_driver_migration_20261119/test.sh
```

Build source paths were explicit: `src/livox_ros2_driver`,
`src/cat_robot/cat_bringup`, `src/recovery_exploration/recovery_frontier`.
Selected packages: livox_sdk_vendor, livox_interfaces, livox_ros2_driver,
cat_bringup, recovery_frontier. Build type Release, BUILD_TESTING=ON,
`livox_sdk_ROOT_DIR` explicitly points to this run's SDK install.
`prefixes.txt` verifies driver, CAT and caller resolve only to this fresh install;
`source_prefix_checks.json` verifies CMake source roots and installed edited files.
No previous workspace install was sourced. Static launch tests resolve dependent
configuration/service paths explicitly from source, without executing launch actions
or requiring unrelated installed navigation nodes/plugins.

The final script runs these focused checks after sourcing that install:

```bash
ctest --test-dir build/livox_driver_migration_20261119/ros/livox_ros2_driver \
  -R '^test_driver_output$' --output-on-failure
/usr/bin/python3 src/livox_ros2_driver/livox_ros2_driver/test/compare_clock.py \
  build/livox_driver_migration_20261119/ros/livox_ros2_driver/clock_trace \
  src/cat_robot/cat_bringup/scripts/horizon_time_bridge
ctest --test-dir build/livox_driver_migration_20261119/ros/cat_bringup \
  -R '^horizon_' --output-on-failure
ctest --test-dir build/livox_driver_migration_20261119/ros/recovery_frontier \
  -R '^test_hardware_launch$' --output-on-failure
```

All synthetic ROS is localhost: domains 216 (driver), 217 (CAT SI IMU),
211 (historical bridge reference). `CAT_TEST_HORIZON` is unset.
Clock inputs are generated integer-ns traces with seed 20261119, including strict
threshold boundaries, both-stream warmup, missing/stale peers, epoch resets,
forward/future stamps, host jumps, duplicates/reordering and delayed recovery.
No recordings, model weights or real cloud payloads are read. Native publication
uses a synthetic one-point cloud and IMU packets in memory; CAT receives ten
20-message bursts at 5 ms source intervals.

## Results and preserved failures

| Check | Final result | Exit |
|---|---|---|
| SDK configure / build | Both succeeded | 0 / 0 |
| Fresh-output ROS build, 5 packages | Succeeded after corrections | 0 |
| Driver native publication/configuration/QoS/multiple-handle tests | 4 passed | 0 |
| Historical Python versus C++ clock | 121 traces / 10,511 observations identical | 0 |
| CAT Horizon focused tests | 21 passed, hardware power test 1 skipped | 0 |
| Hardware launch static expansion | 7 passed; no launch execution | 0 |

Final focused tests: **32 passed, 0 failed, 1 intentional hardware skip**.
Parity observations are separate from test-case counts. Driver burst output kept
20/20 synthetic IMUs, common-offset headers and SI conversion; CAT kept 200/200
measurement stamps, applied gyro bias once and retained gravity. Status JSON,
reliable/transient-local depth 1, shared fault latch, multiple-sensor rejection,
post-fault queue drain and unsupported-configuration rejection were checked.
The isolated bias helper exited normally on SIGINT and SIGTERM without input.

The initial build failed (exit 2) because the native test lacked the SDK include
path; the production library compiled. The test target's include path was fixed.
Original logs: `attempt1_ros_build.log`, `build_summary.log`.
The first native run had 2 passes / 1 failure (CTest exit 8): upstream cloud
missing-packet filling left a queued packet after fault. Once latched, clouds now
drain directly without conversion/filling. Original failure and command exits:
`attempt1_native_detail.log`, `attempt1_test_summary.log`. These remain failures, not rewritten as passes.
Final logs: `rebuild_final.log`, `rebuild_final_exit.txt`, `native_test.log`,
`parity.log`, `cat_tests.log`, `launch_test.log`, `test_summary.log`, `test_exit.txt`;
CTest XML/detail copies are under `final_test_results/`.

## Observation location and remaining work

The old bridge observed messages after DDS subscription (IMU depth 5). The new
mapper observes assembled cloud / individual IMU in the single distribution
thread immediately before publication. It removes DDS subscription/scheduling
latency from the estimate, while retaining SDK queues, conversion and frame
aggregation latency. These are different observation conditions; identical trace
behavior does not prove identical measured hardware offsets. Cloud first-packet
time and payload generation are unchanged for accepted output. The upstream
point generation/filling algorithm was not redesigned by this migration.

No hardware node, sensor power transition, NIC/PTP change, motion, simulation,
rosbag recording/replay, real cloud decoding, merge or push was performed.
The previous stationary run under `log/livox_stationary_20261119_191127/` remains
historical evidence: IMU losses and helper shutdown failures were unresolved
there. This offline pass does not convert that result into hardware acceptance.
Real 200 Hz end-to-end continuity, observed offset/age, clock behavior during
actual sensor restart, launch-group shutdown and Horizon Standby confirmation
remain unverified for this implementation. SDK Standby/exit code is unchanged;
synthetic helper shutdown cannot substitute for its hardware confirmation.

## Subsequent explicitly authorized hardware check

A later user instruction authorized a short connected-device check. The
[separate stationary hardware record](time_units_hardware_20261119.md) reports
10 seconds of reception, complete observed SI-to-corrected IMU stamp matching,
and clean helper/driver shutdown with confirmed Standby. The unverified list
above describes the offline pass; retain its original scope and failure logs.
