# Relocated calibration tool — stationary hardware run, 2026-11-19

The user authorized executing the relocated calibration tool with the robot
stationary on level ground. The previous [direct-publication migration](imu_direct_20261119.md)
had checked only CLI help and input guards; this is the first full measurement
using that relocated tool. Current instructions are in [TIME_UNITS](../TIME_UNITS.md).

## Source, environment and exact command

No production code or calibration setting was changed for this run. Uncommitted
source remains on:

| Repository | Full HEAD | Branch |
|---|---|---|
| livox_ros2_driver | `425ae2ca38b7ba336dc56d66712bfb9291221538` | `feat/driver-time-units-20261119` |
| cat_robot | `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555` | `feat/livox-driver-time-units-20261119` |

Full tracked/new-file dirty diffs and statuses, runner, exact child commands,
input hashes and environment are in `log/livox_calibrator_20261119_204201/` as
`*.diff/status`, `check.py`, `run.sh`, `summary.json`, `runner_hashes.json`,
`versions.txt`. Runtime production source hashes were checked against the previous
successful build's frozen manifest, and installed tool bytes against source.
Humble + `install/livox_imu_direct_20261119_202359` only; package prefixes asserted.
Ubuntu 22.04.5, Python 3.10.12, rclcpp 16.0.21, rclpy 3.3.22, numpy 1.21.5,
unchanged SDK v2.3.1 source SHA `14c533dd7175bd90a6b568c0aa1733f35d36cb89`.
No rebuild or dependency installation was needed.

Workspace `/home/uedalab/ros2_ws`, command:

```bash
env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  bash --noprofile --norc log/livox_calibrator_20261119_204201/run.sh \
  > log/livox_calibrator_20261119_204201/test.log 2>&1
```

The runner sets `PYTHONNOUSERSITE=1`, localhost/domain 97, a run-specific ROS log
directory, and unsets CAT_TEST_HORIZON. It checks no existing sensor publisher,
then runs only:

```bash
ros2 launch cat_bringup horizon.launch.py timestamp_mode:=host_offset \
  apply_imu_calibration:=false show_rviz:=false
install/livox_imu_direct_20261119_202359/livox_ros2_driver/lib/livox_ros2_driver/horizon_imu_calibrate \
  --broadcast-code 3WEDH7600100051 \
  --output /home/uedalab/ros2_ws/data/horizon_imu/20261119T204201_driver_tool \
  --pose-description 'stationary on level ground; user confirmed 2026-11-19'
```

Input: Horizon `3WEDH7600100051`, existing `192.168.1.105` USB Ethernet connection.
The driver parameter service and tool both confirmed correction disabled and SI
acceleration. Sensor measurement time is host_offset mapped, with source gaps
retained. No motion, navigation, simulation, recalibration adoption, PTP/NIC/TF
change, cloud subscription/decoding, or bag operation occurred.

## Completion and bounded inspection

The unmodified tool completed 60 s warmup + 60 s calibration + 30 s held-out
validation, about 151.10 s including startup and output. Tool exit 0, runner exit 0,
**10 checks passed, 0 failed/skipped**. Output `accepted=true`. Clock remained
mapped with fixed offset, no extra driver drops during measurement. Deliberate
startup rejects remained 11 cloud attempts / 238 IMUs. No retry was performed.

New output metadata was inspected first: `raw.csv` 5,420,280 bytes,
`report.json` 1,333 bytes, sensor YAML 463 bytes. Bounded analysis reads only this
new single CSV, at most 40,000 rows / 20 MB, for phase counts and timestamp
continuity. No historical CSV or point payload was read. Actual 30,598 rows:

| Phase | Samples | Source-stamp Hz | Largest source gap |
|---|---:|---:|---:|
| Warmup | 12,244 | 204.071 | 5.123 ms |
| Calibration | 12,233 | 203.875 | 5.116 ms |
| Held-out validation | 6,121 | 204.008 | 5.103 ms |

No duplicate or backward stamps in these phase windows. Stored CSV timestamps
retain the tool's float-seconds representation; gap figures include its rounding.
Generated driver YAML has correct wildcard key, sensor identity, SI units,
finite bias/positive variances and enabled-calibration setting. Bias matches the
report; variance units were checked against training standard deviations.
`analyze.py` exit 0; details are `output_metadata.json`, `analysis.json/log`.

New bias in rad/s:
`[0.000689074336486037, -0.00047154413008748593, -0.00004258766235307262]`.
Held-out residual mean after the new bias, rad/s:
`[-0.0000084154066616142, 0.000013158384552923728, 0.00003826909819721982]`.
Maximum absolute mean residual is 0.0000383 rad/s (about 0.00219 deg/s).
Held-out acceleration norm mean is 0.994969 g; gravity was not removed.

## Comparison with the adopted profile

All quantities are sensor-axis values. Original 2026-11-03 calibration was on a
desk, sensor upside down; current pose/support is the user-reported stationary
robot on level ground. Causes of differences (support vibration, temperature,
etc.) were not separately measured. This is not an isolated pose/temperature study.

| Acceleration axis | Adopted std (m/s²) | New std (m/s²) | Std ratio | Variance ratio |
|---|---:|---:|---:|---:|
| X | 0.0189941 | 0.0511588 | 2.693 | 7.254 |
| Y | 0.0189394 | 0.0884908 | 4.672 | 21.831 |
| Z | 0.0357673 | 0.0336663 | 0.941 | 0.886 |

These standard deviations remain within the existing stationarity threshold
(0.03 g per axis); higher X/Y variance does not invalidate the tool's acceptance.
Gyro variances changed from `[1.200906e-5, 5.693035e-6, 5.148090e-6]` to
`[1.341065e-5, 6.559014e-6, 6.203791e-6]` (rad/s)².
On this held-out interval, using the adopted bias would leave mean residuals
`[-0.000118951, -0.000247082, 0.000055664]` rad/s. The new mean residual is smaller
on all axes for this run; long-term superiority is not established.

Candidate files are under workspace `data/horizon_imu/20261119T204201_driver_tool/`.
The driver/source/installed adopted profile hashes are unchanged. **The candidate
has not replaced the adopted calibration.** Prior adopted values, recordings,
negative results and mounting TF remain intact.

SIGINT produced driver normal exit, observed Standby state 3 and SDK deinit,
without escalation. No remaining driver or calibrator process (`postcheck.json`).
Horizon is left in Standby. No failures/skips occurred in this run. Limitations:
one stationary measurement, no long-duration temperature/drift characterization,
no candidate deployment test or motion/SLAM acceptance.
