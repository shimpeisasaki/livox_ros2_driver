# Local maintenance

## Source and preserved changes

The adopted local `master` is
`f01993137f40f479cf3c438af95123a9064d0ffc` (2026-11-12 implementation baseline).
The locally available `origin/master` is
`1565b976ab1905f911cd2a757fc32433422b701c`.
The local Horizon change is one commit beyond that reference; no fetch was performed.
Work proceeds on `refactor/implementation-20261112`; retain the `master` baseline name.
Preserve upstream layout, [LICENSE.txt](LICENSE.txt), and the
[FastCRC license](livox_ros2_driver/common/FastCRC/LICENSE.md).

The local commit owns Horizon power control and orderly SDK/thread shutdown:

- [LivoxDriver](livox_ros2_driver/livox_ros2_driver/livox_ros2_driver.cpp) uses
  rclcpp signal handling, wakes the polling semaphore and joins the polling thread.
- [LdsLidar](livox_ros2_driver/livox_ros2_driver/lds_lidar.cpp) installs callback
  ownership before SDK start, prevents restart/sampling during shutdown, and requests
  the configured Horizon idle mode before SDK uninitialization.
- [Lddc](livox_ros2_driver/livox_ros2_driver/lddc.cpp) stops queue draining when
  the ROS context ends. Retain these parts together when comparing an upstream update.

`manage_horizon_power` defaults to false in the driver; `horizon_idle_mode` defaults
to `standby` and also accepts `power_saving`. With management enabled, connected idle
Horizon devices are requested to enter Normal. Shutdown waits up to four seconds for
observed target state; a command ACK alone is not confirmation.
Failure is reported as unconfirmed, not silently promoted to physical stop.

Machine launch/configuration, shutdown grace and measured firmware limitations belong
to [cat_bringup](../cat_robot/cat_bringup/README.md).
That record distinguishes confirmed Standby/laser stopping from unconfirmed internal
motor stopping and unsuccessful PowerSaving behavior. Keep its negative evidence.
SIGKILL or host power loss cannot execute the orderly shutdown path.

## Safe offline checks and build boundary

For prose, check the diff, links and referenced source paths without loading the SDK
or starting nodes. Runtime power tests require separate explicit hardware authorization.
No hardware power transition, build or test process ran for this documentation unit.

This workspace uses ROS 2 Humble and the original Livox SDK generation for Horizon.
[livox_sdk_vendor/CMakeLists.txt](livox_sdk_vendor/CMakeLists.txt) first looks for an
installed SDK and otherwise uses an ExternalProject checkout pinned to `v2.3.1`.
Thus a fresh build can require network access; do not use it as a network-free
documentation check or delete/rename a system SDK to make it run.
For a separately authorized build, coordinate the source checkout, existing SDK/cache,
selected packages and outputs with the workspace maintainer before running colcon.
Do not replace this driver with SDK2 solely on version or repository name.

## Maintenance evidence

Update feature/config/interface instructions in the same change as behavior.
Preserve dated evaluation records. Record full tested SHA, dirty diff, OS/ROS/SDK,
dependencies, input identity, exact commands, counts, exit status, failures/skips,
complete log location and unverified conditions. Separate offline, simulation and hardware.

Read paths, sizes, metadata and summaries before recordings, clouds or large logs.
Read payloads only for a named question with bounded files/topics/time/sample count.
Exclude generated output/data/cache from broad searches. Keep complete logs separately,
show bounded causal excerpts and preserve command exit codes. Follow [AGENTS.md](AGENTS.md).

## 2026-11-19 driver time and units

The optional fixed-offset mapper and SI acceleration contract are owned by
[TIME_UNITS](TIME_UNITS.md). CAT launch opts in; generic defaults and the
adopted Horizon power/Standby shutdown lifecycle remain unchanged. Offline
implementation evidence is in [validation](validation/time_units_20261119.md).

The same-day follow-up moves sensor gyro bias/covariance and the calibration tool
into the driver, removes CAT processing helpers and publishes final IMU directly.
See [the follow-up evidence](validation/imu_direct_20261119.md); earlier offline
and two-node hardware results retain their original scope.

Livox IMU is now opt-in (`enable_imu=false` by default). Disabled Horizon requests
0 Hz and bypasses software intake/processing/publication; cloud-only host-offset
mapping uses captured SDK packet receive times. See [current contract](TIME_UNITS.md)
and [validation](validation/imu_optional_20261119.md).
