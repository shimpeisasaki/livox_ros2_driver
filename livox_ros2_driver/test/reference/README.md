# Historical test references — never installed or launched

These files preserve the former CAT implementation and the adopted calibration
for offline comparison. Runtime clock, SI conversion and gyro calibration now
belong to the C++ driver. CAT no longer installs or owns these processing nodes.

- `horizon_time_bridge`: original Python SensorClock and bridge for trace parity.
- `horizon_imu`: former CAT bias function/node; retained as historical source.
- `horizon_imu_20261103.yaml`: original adopted sensor values, byte-for-byte from
  cat_robot HEAD `0ed8a7d28f37cc0f289103c0c0c7d0184cbbb555`.

Old calibration CSV, logbooks, validation records and negative results remain in
their original locations. Do not use these files as current startup instructions.
