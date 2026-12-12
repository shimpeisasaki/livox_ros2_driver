// Synthetic SDK packets, in-memory queues, localhost ROS only. No driver/SDK start.
#include <gtest/gtest.h>
#include <chrono>
#include <cstring>
#include <thread>
#include <limits>
#include "lddc.h"

namespace livox_ros {
struct LddcTestAccess {
  static void Imu(Lddc &d, LidarDataQueue *q, uint8_t handle = 0) {
    d.PublishImuData(q, 1, handle);
  }
  static void Cloud(Lddc &d, LidarDataQueue *q) { d.PublishPointcloud2(q, 1, 0); }
  static void Ready(Lddc &d, int64_t ros, int64_t steady) {
    int64_t mapped;
    auto &c = d.sensor_clock_;
    c.Observe(SensorClock::Cloud, 100000000000, ros-1100000000, steady-1100000000, mapped);
    c.Observe(SensorClock::Imu, 100100000000, ros-1000000000, steady-1000000000, mapped);
    c.Observe(SensorClock::Cloud, 101000000000, ros-100000000, steady-100000000, mapped);
    ASSERT_TRUE(c.Observe(SensorClock::Imu, 101100000000, ros, steady, mapped));
  }
  static void ReadyCloudOnly(Lddc &d, int64_t ros, int64_t steady) {
    int64_t mapped;
    EXPECT_FALSE(d.sensor_clock_.Observe(SensorClock::Cloud, 100000000000,
                                        ros-1200000000, steady-1200000000, mapped));
    EXPECT_TRUE(d.sensor_clock_.Observe(SensorClock::Cloud, 101000000000,
                                       ros-200000000, steady-200000000, mapped));
  }
  static void ResetWarmup(Lddc &d) { d.sensor_clock_ = SensorClock(); }
  static bool Attempt(Lddc &d, uint8_t handle) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = 100;
    return d.MapStamp(SensorClock::Imu, handle, stamp);
  }
  static rclcpp::QoS StatusQos(Lddc &d) { return d.time_status_->get_actual_qos(); }
  static void Report(Lddc &d) { d.ReportTimeStatus(); }
  static const SensorClock &Clock(Lddc &d) { return d.sensor_clock_; }
};

// Lds's upstream constructor expects zero-initialized singleton storage.
// Reproduce that precondition without constructing the SDK-backed singleton.
struct SyntheticSource {
  alignas(Lds) unsigned char storage[sizeof(Lds)]{};
  Lds *source = new (storage) Lds(100, kSourceRawLidar);
  ~SyntheticSource() { source->~Lds(); }
};

class DriverOutput : public ::testing::Test {
 protected:
  void SetUp() override {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  void TearDown() override { rclcpp::shutdown(); }
  std::shared_ptr<rclcpp::Node> Node(const std::string &mode, const std::string &unit,
      std::vector<rclcpp::Parameter> parameters = {}) {
    if (std::none_of(parameters.begin(), parameters.end(), [](const rclcpp::Parameter &p) {
        return p.get_name() == "enable_imu"; })) parameters.emplace_back("enable_imu", true);
    parameters.emplace_back("timestamp_mode", mode);
    parameters.emplace_back("imu_acceleration_unit", unit);
    return std::make_shared<rclcpp::Node>("synthetic_livox",
        rclcpp::NodeOptions().parameter_overrides(parameters));
  }
  std::vector<rclcpp::Parameter> Calibration() {
    return {rclcpp::Parameter("imu_calibration_enabled", true),
      rclcpp::Parameter("imu_calibration_broadcast_code", "3WEDH7600100051"),
      rclcpp::Parameter("gyro_bias_rad_s", std::vector<double>{
        0.000799609840137723, -0.00021130390096308973, -5.998218502403885e-05}),
      rclcpp::Parameter("gyro_variance", std::vector<double>{
        1.2009063712367596e-05, 5.693035074704807e-06, 5.148090081111916e-06}),
      rclcpp::Parameter("acceleration_variance", std::vector<double>{
        0.0003607741939026446, 0.0003586993034079305, 0.0012793021013751762})};
  }
  void Spin(rclcpp::Node::SharedPtr node, double seconds = .25) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
  }
  StoragePacket Packet(int64_t stamp, bool imu) {
    StoragePacket packet{};
    packet.point_num = 1;
    auto *raw = reinterpret_cast<LivoxEthPacket *>(packet.raw_data);
    raw->timestamp_type = kTimestampTypeNoSync;
    std::memcpy(raw->timestamp, &stamp, sizeof(stamp));
    raw->data_type = imu ? kImu : kCartesian;
    if (imu) {
      LivoxImuPoint point{};
      point.gyro_x = .125f;
      point.gyro_y = -.25f;
      point.acc_z = -1.f;
      std::memcpy(raw->data, &point, sizeof(point));
    } else {
      LivoxRawPoint point{};
      point.x = 1000; point.y = 2000; point.z = -3000; point.reflectivity = 42;
      std::memcpy(raw->data, &point, sizeof(point));
    }
    return packet;
  }
};

TEST_F(DriverOutput, DefaultHasNoImuQueueProcessingOrPublisherAndCloudKeepsAggregationAge) {
  auto node = std::make_shared<rclcpp::Node>("synthetic_cloud_only",
      rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("timestamp_mode", "host_offset"),
        rclcpp::Parameter("imu_calibration_enabled", true)}));
  std::string frame = "livox_frame";
  SyntheticSource fixture;
  auto &source = *fixture.source;
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  driver.SetRosNode(node.get());
  driver.RegisterLds(&source);
  EXPECT_FALSE(node->get_parameter("enable_imu").as_bool());
  EXPECT_FALSE(source.ImuEnabled());
  auto &lidar = source.lidars_[0];
  lidar.info.type = kDeviceTypeLidarHorizon;
  lidar.raw_data_type = kCartesian;
  lidar.packet_interval = 1000000;
  lidar.packet_interval_max = 2000000;
  auto imu = Packet(100000000000, true);
  source.StorageRawPacket(0, reinterpret_cast<LivoxEthPacket *>(imu.raw_data));
  EXPECT_EQ(lidar.imu_data.storage_packet, nullptr);
  EXPECT_EQ(lidar.statistic_info.last_imu_timestamp, 0);
  ASSERT_EQ(InitQueue(&lidar.data, 32), 0);
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  auto sub = node->create_subscription<sensor_msgs::msg::PointCloud2>("livox/lidar", 10,
      [&clouds](sensor_msgs::msg::PointCloud2::SharedPtr m) { clouds.push_back(*m); });
  Spin(node);
  auto ros = node->now().nanoseconds();
  auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  LddcTestAccess::ReadyCloudOnly(driver, ros, steady);
  const auto offset = LddcTestAccess::Clock(driver).offset_ns;
  auto cloud = Packet(101100000000, false);
  cloud.host_ros_ns = ros-100000000;
  cloud.host_steady_ns = steady-100000000;
  QueuePush(&lidar.data, &cloud);
  LddcTestAccess::Cloud(driver, &lidar.data);
  Spin(node, .03);
  ASSERT_EQ(clouds.size(), 1u);
  EXPECT_EQ(rclcpp::Time(clouds[0].header.stamp).nanoseconds(), 101100000000+offset);
  const double age = (node->now().nanoseconds()-rclcpp::Time(clouds[0].header.stamp).nanoseconds())/1e9;
  EXPECT_GT(age, .09); EXPECT_LT(age, .3);
  EXPECT_TRUE(node->get_publishers_info_by_topic("/livox/imu").empty());
  // A raw forward jump must be visible even if upstream creates filler points.
  auto jump = Packet(106200000000, false);
  jump.host_ros_ns = node->now().nanoseconds();
  jump.host_steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  QueuePush(&lidar.data, &jump);
  LddcTestAccess::Cloud(driver, &lidar.data);
  EXPECT_NE(LddcTestAccess::Clock(driver).fault.find("sensor_clock_ahead"), std::string::npos);
  LddcTestAccess::Cloud(driver, &lidar.data);
  Spin(node, .02);
  EXPECT_EQ(clouds.size(), 1u);
  EXPECT_TRUE(QueueIsEmpty(&lidar.data));
}

TEST_F(DriverOutput, PacketQueueCarriesReceivePairAndImuAcquisitionIsOptIn) {
  SyntheticSource fixture;
  auto &source = *fixture.source;
  source.lidars_[0].info.type = kDeviceTypeLidarHorizon;
  source.SetHostClock([]() { return 1234000000000LL; });
  auto packet = Packet(100000000000, false);
  source.StorageRawPacket(0, reinterpret_cast<LivoxEthPacket *>(packet.raw_data));
  ASSERT_NE(source.lidars_[0].data.storage_packet, nullptr);
  StoragePacket queued{};
  QueuePrePop(&source.lidars_[0].data, &queued);
  EXPECT_EQ(queued.host_ros_ns, 1234000000000LL);
  EXPECT_GT(queued.host_steady_ns, 0);
  auto imu = Packet(100000000000, true);
  source.StorageRawPacket(0, reinterpret_cast<LivoxEthPacket *>(imu.raw_data));
  EXPECT_EQ(source.lidars_[0].imu_data.storage_packet, nullptr);
  source.SetImuEnabled(true);
  source.StorageRawPacket(0, reinterpret_cast<LivoxEthPacket *>(imu.raw_data));
  ASSERT_NE(source.lidars_[0].imu_data.storage_packet, nullptr);
  EXPECT_EQ(QueueUsedSize(&source.lidars_[0].imu_data), 1u);
}

TEST(SensorClockOnly, CloudOnlyWarmupStillLatchesResetsAndHostJumps) {
  for (bool host_jump : {false, true}) {
    SensorClock clock(false);
    int64_t mapped;
    EXPECT_FALSE(clock.Observe(SensorClock::Cloud, 100000000000, 1000000000000, 1000000000, mapped));
    EXPECT_TRUE(clock.Observe(SensorClock::Cloud, 101000000000, 1001000000000, 2000000000, mapped));
    EXPECT_EQ(mapped, 1001000000000);
    EXPECT_FALSE(clock.Observe(SensorClock::Cloud, host_jump ? 101100000000 : 100000000,
                               host_jump ? 1002100000000 : 1001100000000, 2100000000, mapped));
    EXPECT_NE(clock.fault.find(host_jump ? "host_clock_jump" : "sensor_clock_reset"), std::string::npos);
    EXPECT_FALSE(clock.Observe(SensorClock::Cloud, 101200000000, 1001200000000, 2200000000, mapped));
  }
}

TEST_F(DriverOutput, SensorModeRetainsLegacyGAndSiIsOptIn) {
  for (const std::string unit : {"g", "m_s2"}) {
    auto node = Node("sensor", unit);
    std::string frame = "livox_frame";
    SyntheticSource fixture;
    auto &source = *fixture.source;
    Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
    driver.SetRosNode(node.get());
    driver.RegisterLds(&source);
    auto &queue = source.lidars_[0].imu_data;
    ASSERT_EQ(InitQueue(&queue, 32), 0);
    std::vector<sensor_msgs::msg::Imu> messages;
    auto sub = node->create_subscription<sensor_msgs::msg::Imu>("livox/imu", 200,
        [&messages](sensor_msgs::msg::Imu::SharedPtr m) { messages.push_back(*m); });
    Spin(node);
    auto packet = Packet(100000000000, true);
    QueuePush(&queue, &packet);
    LddcTestAccess::Imu(driver, &queue);
    Spin(node);
    ASSERT_EQ(messages.size(), 1u);
    EXPECT_EQ(rclcpp::Time(messages[0].header.stamp).nanoseconds(), 100000000000);
    EXPECT_EQ(messages[0].header.frame_id, frame);
    EXPECT_DOUBLE_EQ(messages[0].angular_velocity.x, .125);
    EXPECT_DOUBLE_EQ(messages[0].linear_acceleration.z, unit == "g" ? -1. : -9.80665);
    DeInitQueue(&queue);
    queue.storage_packet = nullptr;
  }
}

TEST_F(DriverOutput, SharedOffsetBurstPayloadStatusAndFaultLatch) {
  auto node = Node("host_offset", "m_s2", Calibration());
  std::string frame = "livox_frame";
  SyntheticSource fixture;
  auto &source = *fixture.source;
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  driver.SetRosNode(node.get());
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("imu_calibration_enabled", false)).successful);
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("imu_acceleration_unit", "g")).successful);
  const auto qos = LddcTestAccess::StatusQos(driver).get_rmw_qos_profile();
  EXPECT_EQ(qos.depth, 1u);
  EXPECT_EQ(qos.reliability, RMW_QOS_POLICY_RELIABILITY_RELIABLE);
  EXPECT_EQ(qos.durability, RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
  driver.RegisterLds(&source);
  auto &lidar = source.lidars_[0];
  std::strcpy(lidar.info.broadcast_code, "3WEDH7600100051");
  lidar.data_src = kSourceRawLidar;
  lidar.info.type = kDeviceTypeLidarHorizon;
  lidar.raw_data_type = kCartesian;
  lidar.packet_interval = 1000000;
  lidar.packet_interval_max = 2000000;
  ASSERT_EQ(InitQueue(&lidar.imu_data, 64), 0);
  ASSERT_EQ(InitQueue(&lidar.data, 32), 0);
  std::vector<sensor_msgs::msg::Imu> imus;
  std::vector<sensor_msgs::msg::PointCloud2> clouds;
  std::vector<std::string> statuses;
  auto imu_sub = node->create_subscription<sensor_msgs::msg::Imu>("livox/imu", 200,
      [&imus](sensor_msgs::msg::Imu::SharedPtr m) { imus.push_back(*m); });
  auto cloud_sub = node->create_subscription<sensor_msgs::msg::PointCloud2>("livox/lidar", 10,
      [&clouds](sensor_msgs::msg::PointCloud2::SharedPtr m) { clouds.push_back(*m); });
  auto status_sub = node->create_subscription<std_msgs::msg::String>("livox/time_status",
      rclcpp::QoS(1).reliable().transient_local(),
      [&statuses](std_msgs::msg::String::SharedPtr m) { statuses.push_back(m->data); });
  Spin(node);
  // Before warmup no message may escape either queue.
  auto warmup = Packet(100000000000, true);
  QueuePush(&lidar.imu_data, &warmup);
  LddcTestAccess::Imu(driver, &lidar.imu_data);
  Spin(node, .01);
  EXPECT_TRUE(imus.empty());
  const auto ros = node->now().nanoseconds();
  const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  // Reset only the test fixture's uncommitted warmup before seeding a ready epoch.
  LddcTestAccess::ResetWarmup(driver);
  LddcTestAccess::Ready(driver, ros, steady);
  std::this_thread::sleep_for(std::chrono::milliseconds(110));
  const auto offset = LddcTestAccess::Clock(driver).offset_ns;
  for (int i = 1; i <= 20; ++i) {
    auto packet = Packet(101100000000 + i*5000000LL, true);
    QueuePush(&lidar.imu_data, &packet);
  }
  for (int i = 0; i < 20; ++i) LddcTestAccess::Imu(driver, &lidar.imu_data);
  auto cloud = Packet(101110000000, false);
  QueuePush(&lidar.data, &cloud);
  LddcTestAccess::Cloud(driver, &lidar.data);
  LddcTestAccess::Report(driver);
  Spin(node, .05);
  ASSERT_EQ(imus.size(), 20u);
  for (size_t i = 0; i < imus.size(); ++i) {
    EXPECT_EQ(rclcpp::Time(imus[i].header.stamp).nanoseconds(),
              101100000000 + (i+1)*5000000LL + offset);
    EXPECT_DOUBLE_EQ(imus[i].linear_acceleration.z, -9.80665);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity.x, .125 - 0.000799609840137723);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity.y, -.25 + 0.00021130390096308973);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity.z, 5.998218502403885e-05);
    EXPECT_DOUBLE_EQ(imus[i].orientation_covariance[0], -1.);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity_covariance[0], 1.2009063712367596e-05);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity_covariance[4], 5.693035074704807e-06);
    EXPECT_DOUBLE_EQ(imus[i].angular_velocity_covariance[8], 5.148090081111916e-06);
    EXPECT_DOUBLE_EQ(imus[i].linear_acceleration_covariance[0], 0.0003607741939026446);
    EXPECT_DOUBLE_EQ(imus[i].linear_acceleration_covariance[4], 0.0003586993034079305);
    EXPECT_DOUBLE_EQ(imus[i].linear_acceleration_covariance[8], 0.0012793021013751762);
  }
  ASSERT_EQ(clouds.size(), 1u);
  EXPECT_EQ(rclcpp::Time(clouds[0].header.stamp).nanoseconds(), 101110000000+offset);
  EXPECT_EQ(clouds[0].header.frame_id, frame);
  EXPECT_EQ(clouds[0].width, 1u);
  ASSERT_EQ(clouds[0].data.size(), sizeof(LivoxPointXyzrtl));
  LivoxPointXyzrtl point;
  std::memcpy(&point, clouds[0].data.data(), sizeof(point));
  EXPECT_FLOAT_EQ(point.x, 1.f); EXPECT_FLOAT_EQ(point.y, 2.f);
  EXPECT_FLOAT_EQ(point.z, -3.f); EXPECT_FLOAT_EQ(point.reflectivity, 42.f);
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"published\":{\"cloud\":1,\"imu\":20}"), std::string::npos);
  // A reset latches both streams; queued old-epoch messages are consumed, not emitted.
  auto reset = Packet(100000000, true);
  QueuePush(&lidar.imu_data, &reset);
  LddcTestAccess::Imu(driver, &lidar.imu_data);
  cloud = Packet(101210000000, false);
  QueuePush(&lidar.data, &cloud);
  LddcTestAccess::Cloud(driver, &lidar.data);
  LddcTestAccess::Report(driver);
  Spin(node, .05);
  EXPECT_EQ(imus.size(), 20u); EXPECT_EQ(clouds.size(), 1u);
  EXPECT_TRUE(QueueIsEmpty(&lidar.data));
  EXPECT_NE(statuses.back().find("sensor_clock_reset; stop and restart the stack"), std::string::npos);
  EXPECT_NE(statuses.back().find("\"state\":\"fault\""), std::string::npos);
  DeInitQueue(&lidar.imu_data); lidar.imu_data.storage_packet = nullptr;
  DeInitQueue(&lidar.data); lidar.data.storage_packet = nullptr;
}

TEST_F(DriverOutput, MultipleSensorHandlesLatchInsteadOfSharingAnOffset) {
  auto node = Node("host_offset", "m_s2");
  std::string frame = "livox_frame";
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  driver.SetRosNode(node.get());
  EXPECT_FALSE(LddcTestAccess::Attempt(driver, 0));
  EXPECT_FALSE(LddcTestAccess::Attempt(driver, 1));
  EXPECT_NE(LddcTestAccess::Clock(driver).fault.find("multiple_sensor_clocks"), std::string::npos);
  EXPECT_FALSE(LddcTestAccess::Attempt(driver, 0));
}

TEST_F(DriverOutput, CalibrationMismatchStopsBothStreamsInEitherTimestampMode) {
  for (const auto mode : {"sensor", "host_offset"}) {
    auto node = Node(mode, "m_s2", Calibration());
    std::string frame = "livox_frame";
    SyntheticSource fixture;
    Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
    driver.SetRosNode(node.get());
    driver.RegisterLds(fixture.source);
    std::strcpy(fixture.source->lidars_[0].info.broadcast_code, "OTHER0000000001");
    EXPECT_FALSE(LddcTestAccess::Attempt(driver, 0));
    EXPECT_NE(LddcTestAccess::Clock(driver).fault.find("imu_calibration_device_mismatch"), std::string::npos);
    // Matching the device afterwards must never silently rearm a faulted epoch.
    std::strcpy(fixture.source->lidars_[0].info.broadcast_code, "3WEDH7600100051");
    EXPECT_FALSE(LddcTestAccess::Attempt(driver, 0));
  }
}

TEST_F(DriverOutput, NonfiniteSiSamplesAreConsumedWithoutPublication) {
  auto node = Node("sensor", "m_s2", Calibration());
  std::string frame = "livox_frame";
  SyntheticSource fixture;
  auto &source = *fixture.source;
  std::strcpy(source.lidars_[0].info.broadcast_code, "3WEDH7600100051");
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  driver.SetRosNode(node.get());
  driver.RegisterLds(&source);
  auto &queue = source.lidars_[0].imu_data;
  ASSERT_EQ(InitQueue(&queue, 32), 0);
  std::vector<sensor_msgs::msg::Imu> imus;
  auto sub = node->create_subscription<sensor_msgs::msg::Imu>("livox/imu", 200,
      [&imus](sensor_msgs::msg::Imu::SharedPtr m) { imus.push_back(*m); });
  Spin(node);
  auto bad = Packet(100000000000, true);
  LivoxImuPoint point{};
  point.gyro_x = std::numeric_limits<float>::quiet_NaN();
  std::memcpy(reinterpret_cast<LivoxEthPacket *>(bad.raw_data)->data, &point, sizeof(point));
  QueuePush(&queue, &bad);
  LddcTestAccess::Imu(driver, &queue);
  auto good = Packet(100005000000, true);
  QueuePush(&queue, &good);
  LddcTestAccess::Imu(driver, &queue);
  Spin(node);
  ASSERT_EQ(imus.size(), 1u);
  EXPECT_EQ(rclcpp::Time(imus[0].header.stamp).nanoseconds(), 100005000000);
  EXPECT_DOUBLE_EQ(imus[0].angular_velocity.x, .125 - 0.000799609840137723);
  EXPECT_TRUE(QueueIsEmpty(&queue));
  EXPECT_TRUE(LddcTestAccess::Clock(driver).fault.empty());
  DeInitQueue(&queue); queue.storage_packet = nullptr;
}

TEST_F(DriverOutput, InvalidCalibrationIsRejectedBeforeSdkStart) {
  std::string frame = "livox_frame";
  for (const auto value : {std::vector<double>{0., 0.},
                          std::vector<double>{0., 0., std::numeric_limits<double>::quiet_NaN()}}) {
    auto parameters = Calibration();
    parameters[2] = rclcpp::Parameter("gyro_bias_rad_s", value);
    auto node = Node("sensor", "m_s2", parameters);
    Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
    EXPECT_THROW(driver.SetRosNode(node.get()), std::invalid_argument);
  }
  for (const auto name : {"gyro_variance", "acceleration_variance"}) {
    for (double value : {0., -1., std::numeric_limits<double>::infinity()}) {
      auto parameters = Calibration();
      parameters[name == std::string("gyro_variance") ? 3 : 4] =
          rclcpp::Parameter(name, std::vector<double>{value, 1., 1.});
      auto node = Node("sensor", "m_s2", parameters);
      Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
      EXPECT_THROW(driver.SetRosNode(node.get()), std::invalid_argument);
    }
  }
  auto parameters = Calibration();
  parameters[1] = rclcpp::Parameter("imu_calibration_broadcast_code", "");
  auto node = Node("sensor", "m_s2", parameters);
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  EXPECT_THROW(driver.SetRosNode(node.get()), std::invalid_argument);
  auto custom_node = Node("sensor", "m_s2", Calibration());
  Lddc custom_driver(1, 0, kSourceRawLidar, 0, 10., frame);
  EXPECT_THROW(custom_driver.SetRosNode(custom_node.get()), std::invalid_argument);
  auto g_node = Node("sensor", "g", Calibration());
  Lddc g_driver(0, 0, kSourceRawLidar, 0, 10., frame);
  EXPECT_THROW(g_driver.SetRosNode(g_node.get()), std::invalid_argument);
}

TEST_F(DriverOutput, RejectsInvalidAndUnsupportedConfigurationBeforeSdkStart) {
  std::string frame = "livox_frame";
  for (const auto mode : {"bad", "host_offset"}) {
    auto node = Node(mode, "m_s2");
    Lddc driver(1, 0, kSourceRawLidar, 0, 10., frame);
    EXPECT_THROW(driver.SetRosNode(node.get()), std::invalid_argument);
  }
  auto node = Node("sensor", "bad");
  Lddc driver(0, 0, kSourceRawLidar, 0, 10., frame);
  EXPECT_THROW(driver.SetRosNode(node.get()), std::invalid_argument);
}
}  // namespace livox_ros
