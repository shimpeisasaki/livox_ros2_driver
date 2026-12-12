# Measurement time and sensor IMU calibration

The original SDK timestamp decoder remains in `lds.cpp`. This local extension
maps asynchronous sensor timestamps to ROS time; it does not set the sensor clock
or use PTP. Driver defaults keep IMU acquisition/processing/publication disabled and preserve
sensor time. When explicitly enabled, generic acceleration defaults to g.
CAT opts into SI and chooses the timestamp mode in its
[Horizon launch](../cat_robot/cat_bringup/README.md).

| Driver parameter | Default | Contract |
|---|---|---|
| `enable_imu` | `false` | Opt in to IMU acquisition, queueing, SI conversion/calibration and publication; read-only startup setting |
| `timestamp_mode` | `sensor` | `sensor` passes measurement timestamps through; `host_offset` applies one fixed offset to cloud and IMU |
| `imu_acceleration_unit` | `g` | `g` preserves SDK values; `m_s2` multiplies acceleration by exactly 9.80665, retains gravity and marks orientation unavailable |

Gyro is already rad/s. When `enable_imu=true` and the adopted sensor profile is loaded, the driver
subtracts stationary gyro bias and sets gyro/acceleration covariance before
publishing **the final `livox/imu` directly**. Cloud is `livox/lidar` and mapped
clock status is `livox/time_status`. **Normal CAT startup publishes only cloud
and clock status; there is no IMU publisher or IMU queue by default.**
CAT no longer runs a bias or time bridge;
there is no normal `imu_si`, raw-IMU or raw-cloud intermediate publisher.
Frame IDs and measurement timestamps remain the same through calibration.
Acceleration is not debiased: gravity is retained. Orientation is unavailable
(`orientation_covariance[0]=-1`); no absolute attitude is invented.

## Opt-in IMU

CAT [horizon.yaml](../cat_robot/cat_bringup/config/horizon.yaml) owns
`enable_imu: false`. The standalone launch's optional `enable_imu` argument
(default empty) overrides YAML only when explicitly supplied; parent bringup
forwards `horizon_enable_imu` the same way. Generic driver default is also false.

```bash
# Normal: point cloud only (plus status in host_offset mode).
ros2 launch cat_bringup horizon.launch.py timestamp_mode:=host_offset
# Enable calibrated SI IMU when needed.
ros2 launch cat_bringup horizon.launch.py timestamp_mode:=host_offset enable_imu:=true
```

On direct Horizon connections, the driver requests SDK IMU frequency 0 Hz when
disabled, 200 Hz when enabled. This single switch overrides JSON `imu_rate`;
CAT's JSON default is also 0. Base packet intake returns before timestamp decode,
statistics or queue allocation for disabled IMU packets; distribution skips IMU
polling and never constructs the IMU publisher or applies calibration. Existing
calibration values remain stored and ignored until IMU is enabled. Other source
paths retain the software intake/publication gate; the device frequency control
was verified only for direct Horizon. Changes require stack restart.

## Sensor calibration profile

| Driver parameter | Generic default | Meaning |
|---|---|---|
| `imu_calibration_enabled` | false | Apply stationary sensor calibration to SI output |
| `imu_calibration_broadcast_code` | empty | Exact 15-character device identity required when enabled |
| `gyro_bias_rad_s` | [0, 0, 0] | Subtract each axis once |
| `gyro_variance` | [0.0004, 0.0004, 0.0004] | Diagonal angular-velocity covariance in (rad/s)² |
| `acceleration_variance` | [0.01, 0.01, 0.01] | Diagonal linear-acceleration covariance in (m/s²)² |

The adopted file is
[config/horizon_imu_3WEDH7600100051.yaml](livox_ros2_driver/config/horizon_imu_3WEDH7600100051.yaml).
It preserves the 2026-11-03 values byte-for-byte numerically and identifies Horizon
`3WEDH7600100051`. Original raw CSV/report/YAML remain under workspace
`data/horizon_imu/20261103T214614/`; adoption conditions remain in the CAT historical
calibration record and [mount calibration record](../robot_sensor_tests/docs/2026-11-05_calibration.md).
This profile belongs to the sensor, independently of which robot carries it.
Generic driver defaults do not apply this unit's calibration to other devices.

Enabled calibration requires live, single-topic PointCloud2 and SI ROS output. Invalid vector
lengths, nonfinite bias or nonpositive/nonfinite variance throw before SDK start.
Device mismatch latches both cloud and IMU publication off in either timestamp
mode, with a clear error; host_offset also exposes the reason in time_status.
Changing the identity back never automatically clears the latch. Nonfinite SI
IMUs are consumed and dropped. Clock mode, units, calibration enable/identity, bias and variance are read-only
startup parameters; restart is required after changing the profile. Publisher QoS stays reliable
with depth 256 when enabled. Enabled IMU retains its 200 Hz acquisition;
no smoothing or interpolation is applied.

CAT `horizon.launch.py` loads this driver profile through `imu_calibration:=...`
and defaults `apply_imu_calibration:=true`. `bringup.launch.py` forwards
`horizon_imu_calibration` to that same driver-owned profile.

### Recalibration tool (explicit stationary operation)

The tool now belongs to `livox_ros2_driver`. Keep the sensor stationary, start a
separately authorized Horizon session with correction disabled, then record:

```bash
ros2 launch cat_bringup horizon.launch.py enable_imu:=true apply_imu_calibration:=false
ros2 run livox_ros2_driver horizon_imu_calibrate \
  --broadcast-code 3WEDH7600100051 --output data/horizon_imu/NEW_SESSION
```

The tool defaults to `/livox/imu` in SI, checks `/horizon_driver/get_parameters`
for enabled IMU, disabled calibration and matching acceleration units, and refuses disabled/unknown IMU or already
corrected/unknown input before creating an output directory. Alternate driver
names use `--driver-node`; legacy g inputs require `--acceleration-unit g`.
The operator must supply the actual sensor broadcast code. No hardware is started
by the tool. No values are adopted automatically.

It retains 60 s warmup / 60 s calibration / 30 s held-out validation, the existing
acceptance thresholds and CSV/statistical g units. Acceleration variance in the
output YAML is SI. Output is `horizon_imu_<broadcast-code>.yaml` in the new output
directory, using driver parameters and a wildcard node key. Only after reviewing
and adopting a new calibration should that file replace the selected profile.
The adopted profile values remain unchanged. A subsequent full relocated-tool
measurement produced a candidate without adopting it; see the
[stationary calibration result](validation/calibrator_hardware_20261119.md).

## Fixed-offset contract

`host_offset` currently supports live direct-LiDAR, single-topic PointCloud2 ROS
output (`data_src=0`, `multi_topic=0`, `xfer_format=0`, `output_data_type=0`) with
a nonempty cloud frame. Unsupported combinations throw before SDK initialization.
Only one sensor handle is allowed in a mapped epoch. Encountering another handle
latches `multiple_sensor_clocks`; independently running sensor clocks must never
share an offset. CAT's JSON enables only its adopted Horizon broadcast code.

`SensorClock` in `sensor_clock.h` ports the former CAT bridge's integer-ns
algorithm and strict inequality boundaries:

- Warm up for one steady-clock second, taking the minimum ROS observation time
  minus source time. With IMU enabled, both streams must have been observed within 0.5 seconds.
  With IMU disabled, cloud alone is required; it never waits for absent IMU.
  Warmup messages are consumed and dropped; no backlog is replayed on readiness.
- Before any output, a sensor backward reset or forward discontinuity of more
  than 0.5 seconds discards the tentative epoch and both stream histories. Record
  `warmup_resets` and require a new full warmup.
- Once mapped, offset is immutable. A backward reset over 0.5 seconds, forward
  source advance exceeding steady elapsed time by over 0.5 seconds, mapped stamp
  over 0.05 seconds into the future, or ROS-versus-steady elapsed-time mismatch
  over 0.25 seconds latches both streams off until the whole stack is restarted.
- Duplicate/small reordered stamps are dropped. Observation age over 0.5 seconds
  is dropped without changing the offset. Publication age is checked separately;
  in cloud-only mode a valid receive observation can be tracked even if its
  assembled output is later dropped because the queue is stale.
  Missing samples, acquisition intervals and gaps are never interpolated by the
  clock mapper. Upstream cloud assembly, including its existing zero-packet
  filling, is unchanged by this extension.

With **IMU enabled**, observation occurs in **Lddc's distribution thread immediately before publish**,
after cloud assembly or IMU decoding, not in the SDK receive callback. This
removes the old DDS/subscription delay from the estimate; it still includes SDK
queue and scheduling delay. Minimum-delay IMU observations usually dominate.
Cloud headers retain the **first packet's** timestamp, including the roughly
100 ms aggregation age at 10 Hz; no fixed cloud-age subtraction is applied.
Fields, point order, frame IDs and publish frequency remain upstream behavior.

For **cloud-only** operation, ROS receive time and steady time are captured in
`Lds::StorageRawPacket` at SDK packet intake and carried in the internal queue.
The distribution thread observes the actual first raw packet of each output
frame using that receive pair. Frame headers still use the original frame-first
sensor stamp plus the fixed offset. Thus the approximately 100 ms frame
aggregation delay is not absorbed into the estimated clock offset. This is a
recorded receive observation, not a fixed 100 ms subtraction or receive-time
header overwrite. It changes the observation location from the earlier
IMU-assisted distribution estimate and can change the measured offset.

Only the distribution thread updates the clock. Callback code only captures a
clock pair and queues metadata; it never updates mapping or latches. Host elapsed
ROS versus steady time is checked both between observations and between packet
receive and publication; final header age is checked at publication. Missing
receive metadata drops the cloud instead of falling back to a publication-time
estimate. `StoragePacket.time_rcv` retains its existing PPS timebase meaning;
the new receive metadata is separate and does not change on-wire point data.

A mutex covers observation and publication, and protects the status timer's snapshot. Rejected packets/frames
are consumed; a fault never reanchors or republishes an old queue as valid.
No SDK callback changes the mapping. Power/Standby and SDK shutdown remain owned
by the existing `LdsLidar` and `LivoxDriver` lifecycle.

`livox/time_status` is `std_msgs/String` JSON, reliable, transient-local, depth 1,
published every 0.5 seconds in `host_offset`. It retains `state`, `mode`, nullable
`offset_ns`, `reason`, `warmup_resets`, `published.cloud/imu`, `dropped.cloud/imu`, plus `imu_enabled` and
`clock_observation` (`cloud_packet_receive` or `distribution`).
Counts describe assembled output attempts, not every incoming UDP packet; warmup
is included in dropped. Sensor mode has no mapping status publisher. A mapped
status alone is not a stream freshness guarantee; downstream source deadlines
and independent robot stopping remain necessary. Existing IMU publisher queues
remain reliable depth 256 in single-topic mode (64 in multi-topic sensor mode).

## Offline verification

`test/test_driver_output.cpp` constructs only a plain ROS node, an in-memory
`Lds` source and `Lddc`; it never constructs `LivoxDriver`, initializes the SDK,
opens hardware, launches simulation or sends motion. It checks SI versus legacy
units, measurement headers, a synthetic one-point cloud, a 20-sample IMU burst,
status counters, calibration math/covariances, device mismatch, nonfinite IMU
filtering, reset latching and invalid configuration. Domain 216 is localhost.
`test/clock_trace.cpp` exercises the exact production mapper with supplied times.
`test/compare_clock.py` compares it against an explicit CAT historical reference,
including boundary, startup, jitter and fault traces (seed 20261119):

```bash
python3 src/livox_ros2_driver/livox_ros2_driver/test/compare_clock.py \
  build/RUN/ros/livox_ros2_driver/clock_trace \
  src/livox_ros2_driver/livox_ros2_driver/test/reference/horizon_time_bridge
```

Direct IMU publication, removal evidence and final offline/hardware results are in
[the calibration migration record](validation/imu_direct_20261119.md). Earlier
time/unit-only evidence remains in [the first migration record](validation/time_units_20261119.md).

Historical Python implementations exist only under test/reference and are never installed.

Default-off IMU implementation, cloud-only clock tests and both hardware modes
are recorded in [optional-IMU validation](validation/imu_optional_20261119.md).
