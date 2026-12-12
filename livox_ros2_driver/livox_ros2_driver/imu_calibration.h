// Sensor-specific stationary gyro calibration. Acceleration retains gravity.
#ifndef LIVOX_ROS_DRIVER_IMU_CALIBRATION_H_
#define LIVOX_ROS_DRIVER_IMU_CALIBRATION_H_

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>
#include <sensor_msgs/msg/imu.hpp>

namespace livox_ros {
class ImuCalibration {
 public:
  void Configure(bool enabled, const std::string &code, const std::vector<double> &bias,
                 const std::vector<double> &gyro_variance,
                 const std::vector<double> &acceleration_variance) {
    enabled_ = enabled;
    broadcast_code_ = code;
    if (!enabled_) return;
    if (code.size() != 15 || !std::all_of(code.begin(), code.end(), [](char c) {
        return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z'); })) {
      throw std::invalid_argument("IMU calibration requires the sensor's 15-character broadcast code");
    }
    bias_ = Validate(bias, false);
    gyro_variance_ = Validate(gyro_variance, true);
    acceleration_variance_ = Validate(acceleration_variance, true);
  }
  bool enabled() const { return enabled_; }
  const std::string &broadcast_code() const { return broadcast_code_; }
  void Apply(sensor_msgs::msg::Imu &message) const {
    if (!enabled_) return;
    message.angular_velocity.x -= bias_[0];
    message.angular_velocity.y -= bias_[1];
    message.angular_velocity.z -= bias_[2];
    message.orientation_covariance.fill(0.);
    message.orientation_covariance[0] = -1.;
    message.angular_velocity_covariance.fill(0.);
    message.linear_acceleration_covariance.fill(0.);
    for (size_t i = 0; i < 3; ++i) {
      message.angular_velocity_covariance[4*i] = gyro_variance_[i];
      message.linear_acceleration_covariance[4*i] = acceleration_variance_[i];
    }
  }
 private:
  static std::array<double, 3> Validate(const std::vector<double> &values, bool positive) {
    if (values.size() != 3 || !std::all_of(values.begin(), values.end(), [positive](double v) {
        return std::isfinite(v) && (!positive || v > 0.); })) {
      throw std::invalid_argument("IMU calibration requires three finite bias values and positive variances");
    }
    return {{values[0], values[1], values[2]}};
  }
  bool enabled_ = false;
  std::string broadcast_code_;
  std::array<double, 3> bias_{}, gyro_variance_{}, acceleration_variance_{};
};
}  // namespace livox_ros
#endif
