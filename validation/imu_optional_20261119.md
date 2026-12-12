# Default-off Livox IMU — 2026-11-19

The user uses ZED IMU as the robot's normal inertial source and requested Livox
IMU processing disabled by default, with explicit configuration to enable it.
Current usage and clock contract: [TIME_UNITS](../TIME_UNITS.md).

## Change and boundaries

`enable_imu` is a read-only startup bool, default false in the generic driver and
CAT YAML. CAT launch's optional argument overrides YAML only when supplied;
parent `horizon_enable_imu` forwards it. Direct Horizon SDK configuration requests
0 Hz when disabled / 200 Hz when enabled, overriding JSON `imu_rate` (CAT now 0).
Disabled packets return at source intake before timestamp decode/statistics or
queue allocation. IMU polling, publisher creation, unit conversion and calibration
are skipped. Stored adopted calibration and mounting TF are unchanged. The
calibration tool now checks enable_imu as well as units/correction state and
requires `enable_imu:=true apply_imu_calibration:=false` for future recording.

Cloud-only clock warmup requires only cloud, not absent IMU. It records ROS and
steady receive times in internal StoragePacket metadata at SDK intake and uses
the actual frame-first raw packet's receive observation in the distribution
thread. No SDK callback updates the mapper; mutex ownership/latches are retained.
Existing PPS `time_rcv` is separate. Cloud headers remain frame-first measurement
time plus fixed offset; the roughly 100 ms aggregation latency is not folded into
the clock offset, subtracted as a constant, or hidden by receive-time overwriting.
Host-clock consistency is checked between observations and from receive through
publication; stale/future publication is rejected. Missing receive metadata drops
output. The original IMU-enabled distribution observation path is retained.
Status JSON retains its old fields and adds `imu_enabled` / `clock_observation`.

## Tested source and environment

Changes are uncommitted on the existing task branches. HEADs:

| Repository | Full HEAD | Branch |
|---|---|---|
| livox_ros2_driver | `425ae2ca38b7ba336dc56d66712bfb9291221538` | `feat/driver-time-units-20261119` |
| cat_robot | `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555` | `feat/livox-driver-time-units-20261119` |
| recovery_exploration | `5421947701cb996cb78f0a30983303df00b6f847` | `feat/livox-driver-time-units-20261119` |

Workspace `/home/uedalab/ros2_ws`, generated evidence
`log/livox_imu_optional_20261119_205920/`. Starting tracked diffs/status are
`*_before.*`. Full runtime tracked/new-file dirty diffs, SHAs, branches and hashes
are `*.diff/status`, `repositories.json`, `runtime_source_manifest.json` (copy of
the manifest verified before hardware). Documentation added later is recorded in
`documentation_after.diff`. Runner/script hashes and dependency versions are
`runner_hashes.json` / `versions.txt`; build environment is `environment.txt`.

Ubuntu 22.04.5, Humble, Python 3.10.12, GCC 11.4.0, rclcpp 16.0.21,
rclpy 3.3.22, pytest 6.2.5, numpy 1.21.5. No dependency downloads/installations.
Existing SDK v2.3.1 source remains clean SHA
`14c533dd7175bd90a6b568c0aa1733f35d36cb89`. Its already verified static install
`build/livox_driver_migration_20261119/sdk_install` is explicitly selected.
New ROS roots: `build/livox_imu_optional_20261119_205920/ros` and
`install/livox_imu_optional_20261119_205920`. No old ROS install was sourced.
`prefixes.txt` / `source_install_checks.json` verify actual source/install paths.

## Commands and offline result

Fixtures were read before running. All scripts below are saved in the generated
run. From workspace root:

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_imu_optional_20261119_205920/rebuild_test.sh
```

The script invokes `build.sh` then `offline.sh`. Explicit sources are
`src/livox_ros2_driver`, `src/cat_robot/cat_bringup`,
`src/recovery_exploration/recovery_frontier`; packages livox_sdk_vendor,
livox_interfaces, livox_ros2_driver, cat_bringup, recovery_frontier. Release,
BUILD_TESTING=ON, explicit SDK root, sequential packages, max two compiler workers.
Build exit 0, five packages completed. No retries or retry policy changes.

Focused commands after sourcing Humble + the new install, CAT_TEST_HORIZON unset:

```bash
ctest --test-dir build/livox_imu_optional_20261119_205920/ros/livox_ros2_driver \
  -R '^(test_driver_output|sensor_clock_reference|clock_parity|calibration_profile)$' --output-on-failure
ctest --test-dir build/livox_imu_optional_20261119_205920/ros/cat_bringup \
  -R '^horizon_' --output-on-failure
ctest --test-dir build/livox_imu_optional_20261119_205920/ros/recovery_frontier \
  -R '^test_hardware_launch$' --output-on-failure
install/livox_imu_optional_20261119_205920/livox_ros2_driver/lib/livox_ros2_driver/horizon_imu_calibrate --help
```

**37 passed, 0 failed, 1 intentional power-test skip**: 10 native cases,
16 clock-reference, 2 calibration profile/tool, 2 CAT launch, 7 caller launch.
Separate clock parity: 121 traces / 10,511 observations still identical in the
IMU-enabled historical mode. CLI help exit 0, all focused CTest commands exit 0.
New cases verify cloud-only readiness without IMU, default no allocation/source
statistics/publication, queue receive metadata, preserved aggregation age,
sensor/host clock fault persistence and IMU re-enable. Existing calibrated burst,
identity, immutable parameters and malformed-input cases still pass. Tests use
plain synthetic packet queues/localhost domain 216, never SDK initialization or
hardware. Launch actions are inspected only; dependencies resolve from source.
Full logs: `offline_summary.log`, `offline_exit.txt`, `rebuild.log`,
`driver_tests.log`, `cat_tests.log`, `caller_tests.log`, `calibrator_help.log`,
`final_test_results/`. No failed attempt occurred in this change.

## Continuing authorized stationary hardware checks

After the offline pass, continued the user's explicit authorization for stationary
online validation. Horizon `3WEDH7600100051`, existing USB Ethernet/IP setup,
no motion, calibration adoption, NIC/PTP/TF change, simulation or bag operation.
Exact runner:

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_imu_optional_20261119_205920/hardware.sh
```

Humble + dedicated install only; localhost/domain 97, run ROS logs,
CAT_TEST_HORIZON unset. `hardware.py off` starts standalone Horizon with
`timestamp_mode:=host_offset show_rviz:=false` and **no enable_imu override**;
`hardware.py on` adds `enable_imu:=true`. Each checks no existing sensor publisher,
verifies runtime parameter, waits at most 40 s and observes bounded metadata
(max 16,000/stream). Observer BEST_EFFORT depth 1000; no point coordinate decoding,
cloud byte-array copying/hashing/saving or old recordings. Payload access is only
headers/count/byte size and small IMU vectors/covariance/status. No raw publisher
is added for validation.

| Mode | Duration | Cloud | IMU | Median cloud age | Outcome |
|---|---:|---|---|---:|---|
| Default off | 10.0079 s | 101 callbacks, source 9.99998 Hz, 24,000 points/frame | 0 samples, no publisher/queue | 101.425 ms | 14 checks pass, exit 0 |
| Explicit on | 5.00025 s | 50 callbacks, source 10.00033 Hz, 24,000 points/frame | 1,020 samples, callback 203.990 Hz / source 203.881 Hz | 100.530 ms | 16 checks pass, exit 0 |

Default-off cloud age min/max 100.910/101.946 ms, max source gap 100.651 ms.
SDK log confirms `IMU acquisition disabled (rate=0)` and no IMU queue initialization;
status IMU publication/drop counts remain zero throughout. Clock reaches mapped
without IMU, reports cloud_packet_receive and fixed offset, no new driver drops.
This verifies source/queue/software behavior and accepted device command; it is
not a packet-capture proof of every UDP datagram on the wire.

Opt-in log confirms rate=1 and IMU queue initialization. Final SI/covariance and
gravity checks pass; largest IMU measurement gap 5.086 ms, age min/median/max
2.664/51.614/100.346 ms. Status reports distribution observations, fixed offset,
no extra driver drops. No intermediate/legacy topic publisher in either mode.

Both sessions end with launch/driver exit 0, observed Standby state 3, SDK deinit,
no escalation. `postcheck.json` confirms no remaining owned driver/helper process.
Hardware is left in Standby. Complete logs/metadata/summaries remain separately
under `off/` and `on/`, with command exits in `hardware_summary.log` /
`hardware_exit.txt`; aggregate `validation_summary.json`.

## Limits

Short stationary reception/shutdown only. No new calibration or adoption; the
previous candidate remains unadopted. Live clock-reset/host-jump injection was
not performed (offline latches checked). No motion, SLAM/terrain acceptance,
long-duration drift, scan-motor-stop proof, or non-Horizon frequency-control
validation. No commit, merge or push. Earlier failure/measurement records remain
under their original runs; none is relabelled as this result.
