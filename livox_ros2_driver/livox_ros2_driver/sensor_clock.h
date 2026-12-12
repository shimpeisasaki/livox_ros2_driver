// Fixed-offset sensor clock. Port of cat_bringup horizon_time_bridge SensorClock.
// Caller owns synchronization; all times and limits are signed nanoseconds.
#ifndef LIVOX_ROS_DRIVER_SENSOR_CLOCK_H_
#define LIVOX_ROS_DRIVER_SENSOR_CLOCK_H_

#include <array>
#include <cstdint>
#include <cstdlib>
#include <string>

namespace livox_ros {
class SensorClock {
 public:
  enum Stream { Cloud = 0, Imu = 1 };
  explicit SensorClock(bool require_imu = true) : require_imu_(require_imu) {}
  bool Observe(Stream stream, int64_t source, int64_t ros, int64_t steady,
               int64_t &mapped) {
    if (!fault.empty()) return false;
    if (have_pair_ && std::abs((ros - old_ros_) - (steady - old_steady_)) > 250000000) {
      Latch("host_clock_jump");
      return false;
    }
    have_pair_ = true;
    old_ros_ = ros;
    old_steady_ = steady;
    if (source <= 0 || ros <= 0) {
      reason = "invalid_stamp";
      return false;
    }
    if (seen_[stream] && source <= last_source_[stream]) {
      if (last_source_[stream] - source > 500000000) {
        SensorJump("sensor_clock_reset", stream, source, ros, steady);
      } else {
        reason = "duplicate_or_reordered";
      }
      return false;
    }
    if (seen_[stream] && source - last_source_[stream] -
        (steady - last_steady_[stream]) > 500000000) {
      SensorJump("sensor_clock_ahead", stream, source, ros, steady);
      return false;
    }
    if (!started_) {
      started_ = true;
      start_ = steady;
    }
    if (!mapped_epoch) {
      Remember(stream, source, steady);
      const auto estimate = ros - source;
      if (!have_estimate_ || estimate < estimate_) estimate_ = estimate;
      have_estimate_ = true;
      if (steady - start_ < 1000000000 || !seen_[Cloud] ||
          steady - last_steady_[Cloud] > 500000000 ||
          (require_imu_ && (!seen_[Imu] || steady - last_steady_[Imu] > 500000000))) return false;
      offset_ns = estimate_;
      mapped_epoch = true;
    }
    mapped = source + offset_ns;
    const auto age = ros - mapped;
    if (age < -50000000) {
      Latch("sensor_clock_ahead");
      return false;
    }
    if (age > 500000000) {
      reason = "delayed_input";
      return false;
    }
    Remember(stream, source, steady);
    reason = "mapped";
    return true;
  }

  void Latch(const std::string &why) {
    if (fault.empty()) fault = why + "; stop and restart the stack";
  }
  bool mapped_epoch = false;
  int64_t offset_ns = 0;
  uint64_t warmup_resets = 0;
  std::string reason = "warming_up";
  std::string fault;

 private:
  void Remember(Stream stream, int64_t source, int64_t steady) {
    seen_[stream] = true;
    last_source_[stream] = source;
    last_steady_[stream] = steady;
  }
  void SensorJump(const std::string &why, Stream stream, int64_t source,
                  int64_t ros, int64_t steady) {
    if (mapped_epoch) {
      Latch(why);
      return;
    }
    ++warmup_resets;
    started_ = have_estimate_ = true;
    start_ = steady;
    estimate_ = ros - source;
    seen_.fill(false);
    Remember(stream, source, steady);
    reason = "warming_up_after_" + why;
  }
  bool require_imu_;
  bool have_pair_ = false, started_ = false, have_estimate_ = false;
  int64_t old_ros_ = 0, old_steady_ = 0, start_ = 0, estimate_ = 0;
  std::array<bool, 2> seen_{{false, false}};
  std::array<int64_t, 2> last_source_{{0, 0}}, last_steady_{{0, 0}};
};
}  // namespace livox_ros
#endif
