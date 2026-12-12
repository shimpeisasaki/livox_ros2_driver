// Offline stdin/stdout clock oracle; never initializes ROS or the SDK.
#include <iostream>
#include "sensor_clock.h"
int main() {
  livox_ros::SensorClock clock;
  int stream;
  int64_t source, ros, steady, mapped;
  while (std::cin >> stream >> source >> ros >> steady) {
    if (stream == -1) { clock = livox_ros::SensorClock(); continue; }
    bool accepted = clock.Observe(static_cast<livox_ros::SensorClock::Stream>(stream),
                                  source, ros, steady, mapped);
    std::cout << (accepted ? std::to_string(mapped) : "null") << '\t'
              << (clock.mapped_epoch ? std::to_string(clock.offset_ns) : "null") << '\t'
              << clock.warmup_resets << '\t' << clock.reason << '\t' << clock.fault << '\n';
  }
}
