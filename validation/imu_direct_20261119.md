# Sensor IMU calibration and direct publication — 2026-11-19

The user requested moving gyro bias/covariance into the Livox driver, removing
obsolete CAT processing, and proceeding from successful offline checks to online
validation. Current behavior and recalibration usage are owned by
[TIME_UNITS](../TIME_UNITS.md). Earlier [time/unit migration](time_units_20261119.md)
and [two-node hardware evidence](time_units_hardware_20261119.md) remain historical.

## Final change and ownership

One `horizon_driver` now produces `/livox/lidar`, final calibrated `/livox/imu`
and (in host_offset mode) `/livox/time_status`. No intermediate `imu_si`, old raw
topics, CAT gyro helper or independent time bridge is required.
The driver performs g→m/s² once, subtracts sensor gyro bias once, applies adopted
SI variances and marks orientation unavailable. It preserves headers and gravity.
The sensor profile moved from CAT to driver `config/horizon_imu_3WEDH7600100051.yaml`;
all nine numerical calibration values match the adopted 2026-11-03 file exactly.
Sensor identity is explicit and mismatch latches both streams off. Calibration
requires live single-topic PointCloud2 + SI ROS output. Invalid profile values
throw before SDK start. Clock/calibration parameters are read-only at runtime;
profile changes require restart. Power/Standby lifecycle and mounting TF did not change.

Removed from CAT: `scripts/horizon_imu`, `scripts/horizon_time_bridge`, the old
calibration YAML, their install/test registrations and obsolete helper/bridge
fixtures. Moved the calibrator to the driver and retained historical Python
implementations/original calibration only under driver `test/reference` (never
installed or launched). Reference clock tests and parity now belong to the driver.
Existing raw recordings, adopted calibration evidence and negative results were
preserved. The retired synthetic helper fixtures are also saved in the generated run.
CAT retains launch/config/TF assembly; parent and standalone entry points resolve
the driver-owned profile. The calibration CLI refuses enabled/unknown correction
or mismatched units before measuring. No new calibration was performed or adopted.

## Exact source and environment

All changes remain uncommitted on the existing task branches. Baselines:

| Repository | Full HEAD | Branch |
|---|---|---|
| livox_ros2_driver | `425ae2ca38b7ba336dc56d66712bfb9291221538` | `feat/driver-time-units-20261119` |
| cat_robot | `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555` | `feat/livox-driver-time-units-20261119` |
| recovery_exploration | `5421947701cb996cb78f0a30983303df00b6f847` | `feat/livox-driver-time-units-20261119` |

Workspace `/home/uedalab/ros2_ws`. Generated evidence is under
`log/livox_imu_direct_20261119_202359/`. Existing task diffs were retained;
`*_before.diff/status` record the starting tracked state. Final runtime
`*.diff/status`, `repositories.json` and `runtime_source_manifest.json` record
full SHAs, tracked/new-file dirty diffs, and input hashes. `record_sources.py`
records source identity and checks Python syntax/diff whitespace. The hardware
runner checks production source hashes against that manifest before starting.
`runner_hashes.json` hashes commands/runner and the frozen runtime manifest.
Documentation added after the run is recorded separately in `documentation_after.diff`.

Ubuntu 22.04.5, Humble, Python 3.10.12, GCC 11.4.0, rclcpp 16.0.21,
rclpy 3.3.22, numpy 1.21.5, pytest 6.2.5; `environment.txt`, `versions.txt`.
No dependencies were installed or downloaded. Unchanged SDK v2.3.1 source at
`build/ninja-relwithdebinfo/livox_sdk_vendor/livox-sdk-v2.3.1-prefix/src/livox-sdk-v2.3.1`
is clean SHA `14c533dd7175bd90a6b568c0aa1733f35d36cb89`.
The already verified static SDK install was explicitly reused from
`build/livox_driver_migration_20261119/sdk_install`. All ROS packages used **new**
`build/livox_imu_direct_20261119_202359/ros` and
`install/livox_imu_direct_20261119_202359` outputs. No earlier ROS install was sourced.
Actual source paths, installed files and retired-file absence are checked in
`source_install_checks.json` and the installed CAT launch fixture. `prefixes.txt`
confirms driver/CAT/caller package resolution.

## Reproduction and offline checks

Exact saved scripts, from the workspace root:

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_imu_direct_20261119_202359/build.sh
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_imu_direct_20261119_202359/rebuild_test.sh
```

The build script sources Humble and uses explicit source paths
`src/livox_ros2_driver`, `src/cat_robot/cat_bringup`,
`src/recovery_exploration/recovery_frontier`. It selects livox_sdk_vendor,
livox_interfaces, livox_ros2_driver, cat_bringup, recovery_frontier; Release,
BUILD_TESTING=ON, explicit SDK root, sequential package executor and maximum two
compiler workers. Build exit 0, all 5 packages complete. Incremental fixes use
only this run's initially fresh outputs.

After build, `offline.sh` sources this install, unsets CAT_TEST_HORIZON and runs:

```bash
ctest --test-dir build/livox_imu_direct_20261119_202359/ros/livox_ros2_driver \
  -R '^(test_driver_output|sensor_clock_reference|clock_parity|calibration_profile)$' --output-on-failure
ctest --test-dir build/livox_imu_direct_20261119_202359/ros/cat_bringup \
  -R '^horizon_' --output-on-failure
ctest --test-dir build/livox_imu_direct_20261119_202359/ros/recovery_frontier \
  -R '^test_hardware_launch$' --output-on-failure
install/livox_imu_direct_20261119_202359/livox_ros2_driver/lib/livox_ros2_driver/horizon_imu_calibrate --help
```

Fixtures were read first; synthetic packet tests use localhost domain 216, no SDK
initialization/driver construction, hardware, motion or simulation. Static launch
fixtures inspect actions without executing them and resolve dependency files from
explicit source paths, not stale installed navigation nodes/plugins.

Final **34 passed, 0 failed, 1 intentional hardware-power skip**: 7 native packet/
configuration cases, 16 historical clock cases, 2 calibration profile/tool cases,
2 CAT launch cases, 7 caller launch cases. Separate parity CTest: **121 traces /
10,511 observations identical**. Calibrator help exits 0. Tests cover 20-sample
calibrated bursts, all three axes and SI covariance, unchanged adopted values,
header/gravity preservation, invalid/nonfinite samples and configurations,
read-only parameters, device mismatch fault persistence, old executable/config
absence, both timestamp modes and parent profile propagation.

Final commands all exit 0, saved in `offline_final_summary.log` /
`offline_final_exit.txt`, `driver_tests.log`, `cat_tests.log`, `caller_tests.log`,
`calibrator_help.log`; XML/detail copies are under `final_test_results/`.
An initial offline run failed: driver CTest exit 8, CAT CTest exit 8, calibrator
help exit 1, aggregate exit 1. The calibrator imported an API unavailable in
Humble; fixed to use GetParameters service directly. A launch fixture reused a
cached ParameterValue across flag evaluations; fixed to construct fresh actions.
Native packet and clock checks had passed then. Causal excerpts/exits are saved
in `attempt1_observed_failures.txt`. The original complete first-failure logs were
accidentally overwritten on rerun; this evidence limitation is explicit. Do not
present final logs as original failure logs.

## Authorized stationary hardware validation

The user explicitly authorized online testing after the offline pass. Input was
connected Horizon `3WEDH7600100051`, firmware 6.10.0.0, IP `192.168.1.105`,
existing USB Ethernet `enx6c1ff7cbb97f`, host `192.168.1.100/24`. No network/PTP
configuration, TF or calibration numbers were changed. Runner confirms no prior
sensor publisher/process and verifies exact dedicated package prefixes.

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_imu_direct_20261119_202359/hardware.sh \
  > log/livox_imu_direct_20261119_202359/hardware_test.log 2>&1
```

The script sources Humble + the new dedicated install, sets localhost/domain 97
and run-specific ROS logs, then executes `hardware_check.py`. Only the standalone
Horizon launch is started with `timestamp_mode:=host_offset show_rviz:=false`.
Observer subscriptions precede launch (BEST_EFFORT depth 1000); metadata limit
16,000 per stream and startup deadline 40 s. Cloud access is only header, count
and byte size; no point coordinate decoding, hashing/copying/saving of cloud byte
arrays, visualization or rosbag record/replay. IMU vectors/covariance and status
are bounded. No robot motion, navigation, SLAM or simulation was started.

The final run used production source after read-only parameters and the
unsupported-format calibration guard. Earlier successful runs before those
startup-only refinements remain in `hardware_attempt1/` and `hardware_attempt2/`.
All three runs ended normally with observed Standby; final acceptance uses the
root run's latest logs and frozen runtime manifest.

Final **20 checks passed, 0 failed/skipped; runner and launch exit 0**.
Measurement lasted 10.000138188 s:

| Output | Count | Callback Hz | Source-stamp Hz | Maximum source gap | Age min / median / max |
|---|---:|---:|---:|---:|---|
| `/livox/lidar` | 100 | 9.9999 | 9.9995 | 100.646 ms | 99.352 / 99.867 / 100.427 ms |
| `/livox/imu` | 2,041 | 204.097 | 204.084 | 5.089 ms | 1.578 / 50.736 / 99.411 ms |

Clouds each had 24,000 points / 432,000 bytes; frame `livox_frame`, monotonic
measurement stamps. IMU acceleration norm mean 9.757245 m/s², finite vectors,
adopted covariances exact, orientation unavailable. Driver parameter service
returned enabled calibration, matching sensor code, SI units and all adopted
values. Native packet tests establish the bias arithmetic; the hardware test
checks final values/configuration without adding another raw publisher.

Exactly one driver publisher on each final cloud/IMU topic; no `imu_si`, old raw
publishers or CAT correction/time-bridge node. Clock mapped throughout with fixed
offset `1795083012975035884` ns. Warmup reset once and dropped 11 cloud attempts /
230 IMUs before readiness; **no additional driver drops during measurement**.
The roughly 100 ms IMU arrival bursts remain visible (max arrival gap 98.828 ms),
while measurement gaps stay around 5 ms. No receive-time rewriting or interpolation
was used to hide the burst pattern.

SIGINT caused clean driver exit, observed Horizon Standby state 3 and SDK deinit,
with no escalation or helper to collect. `postcheck.json` confirms owned PID
841097 absent and no remaining Livox driver/helper processes. Hardware is left
in Standby. Runtime evidence: `hardware_test.log`, `hardware.log`, `summary.json`,
`metadata.json`, `hardware_final_exit.txt`, `postcheck.json`; aggregate
`validation_summary.json` includes offline counts.

## Limits

This is short stationary hardware reception/shutdown evidence, not motion,
long-duration drift/temperature characterization, calibration remeasurement,
SLAM/terrain acceptance, or proof of lossless UDP capture. No live sensor-reset,
clock-jump or device-mismatch injection was performed; those latches were tested
offline. Internal scan-motor stop remains unverified; Standby/laser cessation is
the previously adopted physical stopping condition. No commit, merge or push.

## Subsequent full calibration-tool measurement

The user later authorized the relocated tool on the stationary robot. Its full
60/60/30-second run, generated candidate and comparison are recorded in
[calibrator hardware evidence](calibrator_hardware_20261119.md). The earlier
migration's no-remeasurement scope above is retained; the adopted profile is
still unchanged.
