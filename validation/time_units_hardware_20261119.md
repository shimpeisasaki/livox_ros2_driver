# 2026-11-19 stationary hardware check after the driver migration

The user explicitly authorized testing the connected, powered Livox. This record
supplements the [offline migration evidence](time_units_20261119.md); it does not
replace earlier failures or imply navigation/motion acceptance.

## Tested source, installation and input

Uncommitted implementation on the same feature branches as the offline pass:

- livox_ros2_driver HEAD `425ae2ca38b7ba336dc56d66712bfb9291221538`, branch
  `feat/driver-time-units-20261119`.
- cat_robot HEAD `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555`, branch
  `feat/livox-driver-time-units-20261119`.

Runtime SHA, branch, complete tracked/new-file dirty diffs and status are under
`log/livox_driver_hardware_20261119_201302/` as `summary.json`, `*.diff`, `*.status`.
`input_manifest.json` hashes the exact runner and source-diff snapshots.
Production C++/headers, scripts and launch source hashes were checked against the
previous offline build manifest before starting hardware; installed CAT files and
CMake source roots were already checked in that build's `source_prefix_checks.json`.
Package prefixes were asserted to be from
`install/livox_driver_migration_20261119`, using its dedicated SDK build.
No regular/stale workspace installation was sourced and no rebuild was necessary.

Ubuntu 22.04.5, ROS Humble, Python 3.10.12, SDK v2.3.1 source SHA
`14c533dd7175bd90a6b568c0aa1733f35d36cb89`. Full dependency versions and build
environment remain in the linked offline run; `versions.txt` is copied to this run.
Horizon `3WEDH7600100051`, firmware `6.10.0.0`, IP `192.168.1.105`.
Existing USB Ethernet `enx6c1ff7cbb97f` / host `192.168.1.100/24` was retained.
No Livox driver/bias/bridge process or sensor publisher was running before the test.

## Command and bounded access

From `/home/uedalab/ros2_ws`:

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_driver_hardware_20261119_201302/run.sh \
  > log/livox_driver_hardware_20261119_201302/test.log 2>&1
```

The saved `run.sh` sources only `/opt/ros/humble` and the dedicated install, sets
`PYTHONNOUSERSITE=1`, `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=97`, a run-specific
ROS log directory, and unsets `CAT_TEST_HORIZON`. It runs the saved `check.py`.
The runner launches only:

```bash
ros2 launch cat_bringup horizon.launch.py timestamp_mode:=host_offset show_rviz:=false
```

Observers subscribe to cloud, SI IMU and final IMU before launching. Observer QoS
is BEST_EFFORT depth 1000; the actual driver and CAT production QoS are unchanged
from the tested migration. Wait limit is 40 seconds for mapped input, then a
1-second settling period and 10-second measurement, followed by 0.3 seconds to
collect corresponding corrected samples. Each stream has a 16,000-row metadata
cap and status has a 150-row cap; neither was reached.

PointCloud2 is deserialized as opaque bytes by ROS, but only header, byte length,
point count and stride metadata are accessed/stored. No point coordinates are
decoded, copied, hashed, plotted or saved. No bag recording/replay, simulation,
robot motion, navigation, recalibration, PTP or network reconfiguration occurred.
IMU numeric vectors and status JSON are bounded and saved in `metadata.json` and
`summary.json`. No payload/recording from an earlier measurement was reopened.

## Results

Measurement duration: 10.000291505 seconds. Runner exit **0**; **23 checks passed,
0 failed, 0 skipped**. One publisher each on `/livox/lidar`, `/livox/imu_si`,
`/livox/imu`; no publisher on the old g/raw topics. Clock stayed mapped with
constant offset `1795083012952520427` ns. Startup warmup reset once and rejected
10 cloud attempts / 226 IMUs before publication; no additional driver drops during
the measurement. These deliberate warmup drops are not hidden as complete startup
reception.

| Stream | Count | Callback rate | Measurement-stamp rate | Largest source gap | Age min / median / max |
|---|---:|---:|---:|---:|---|
| PointCloud2 | 100 | 10.000 Hz | 10.001 Hz | 100.649 ms | 100.070 / 100.725 / 102.229 ms |
| Driver SI IMU | 2,038 | 203.794 Hz | 203.782 Hz | 5.092 ms | 3.154 / 52.700 / 101.450 ms |
| CAT corrected IMU | 2,038 | 203.794 Hz | 203.782 Hz | 5.092 ms | 3.937 / 53.143 / 101.730 ms |

All streams were strictly increasing, finite where numeric, with `livox_frame`.
Each cloud had 24,000 points / 432,000 bytes. IMU arrival remains bursty (largest
callback gap about 100 ms); this migration does not redesign SDK queue draining.
The smaller source gaps describe acquisition stamps, not callback scheduling.

Across the entire common source-stamp window (settling/tail included), driver SI
and final IMU each contained **2,385 identical stamps**, with **0 missing and
0 unexpected** after CAT correction. For every matched sample, acceleration was
unchanged, gyro equaled driver gyro minus the adopted bias exactly once, and
calibrated variances were unchanged. Both streams' mean acceleration norm was
9.758848 m/s², with orientation covariance[0] = -1. Gravity was retained.

SIGINT to the owned launch completed with exit 0. Both driver and bias node logged
`process has finished cleanly`, with no escalation/crash. Hardware log confirmed
Horizon Standby (`state=3`) and `Livox SDK Deinit completely!`. `postcheck.json`
confirmed both owned PIDs absent and no remaining Livox driver/bias/bridge process.
The device was left in confirmed Standby; internal motor stopping remains outside
the adopted firmware evidence.

Full original outputs: `test.log`, `hardware.log`, `exit.txt`, `summary.json`,
`metadata.json`, `postcheck.json`, `input_manifest.json`, `versions.txt` and ROS logs
in the generated run directory. No failure was suppressed or retry loop added.

## Limits

This is one short stationary reception/shutdown run. It verifies the observed SI
and corrected measurement sequences, expected frame sizes, stable mapping and
normal cleanup in these conditions. It does not prove lossless UDP acquisition,
absolute time alignment, long-term drift, actual post-publication reset fault
handling, repeated power cycles, scan geometry, moving performance, terrain/SLAM
quality or motion safety. Clock fault injection remains offline evidence.

## Subsequent same-day simplification

Sensor gyro bias/covariance later moved into the driver as well. The intermediate
SI topic and CAT helper described above are historical. Current direct-publication
source and hardware evidence are in [the follow-up record](imu_direct_20261119.md).
