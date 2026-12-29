// Copyright 2026 Thornbots
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Runs the unmodified sllidar_node work loop against a scripted driver.

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "sdkcommon.h"  // NOLINT(build/include_subdir)

#define main sllidar_node_main
#include "../src/sllidar_node.cpp"  // NOLINT(build/include)
#undef main

namespace sl
{
Result<ILidarDriver *> createSdkLidarDriver();
}

namespace
{
using Node = sl_lidar_response_measurement_node_hq_t;
using Sweep = std::vector<Node>;
using sensor_msgs::msg::LaserScan;

// A sweep of evenly spaced samples; distance 0 is what the A2M8 reports for no return.
Sweep sweep(size_t count, float metres)
{
  Sweep nodes(count);
  for (size_t i = 0; i < count; ++i) {
    nodes[i].angle_z_q14 = static_cast<sl_u16>(i * 65536 / count);
    nodes[i].dist_mm_q2 = static_cast<sl_u32>(metres * 4000);
    nodes[i].quality = metres > 0 ? 47 << 2 : 0;
    nodes[i].flag = i == 0 ? 1 : 2;
  }
  return nodes;
}

// One scripted read: how long it blocks, and how old the first sample is when it returns.
struct Read
{
  int blocks_ms;
  int age_ms;
};

int64_t systemNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

// Hands out the scripted sweeps (an empty one is a read timeout), then asks the node to exit.
class FakeDriver : public ILidarDriver
{
public:
  std::deque<Sweep> sweeps;
  std::chrono::milliseconds read_time{0};  // How long every other read blocks.
  std::function<bool()> repeat_sweep;  // While true, the first sweep is handed out again.
  std::vector<Read> reads;  // Scripts timing per read, in place of read_time.
  std::function<sl_u64(sl_u64)> corrupt_stamp;  // Replaces the SDK's first-sample time.
  std::vector<int64_t> read_ns;  // System time when each scripted read began.
  std::vector<int64_t> acquired_ns;  // System time of each scripted sweep's first sample.
  int grabs = 0;
  int starts = 0;
  int failing_starts = 0;
  int failing_mode_queries = 0;
  bool motor_on = false;
  bool scanning = false;

  sl_result connect(IChannel *) override {return SL_RESULT_OK;}
  void disconnect() override {}
  bool isConnected() override {return true;}
  sl_result reset(sl_u32) override {return SL_RESULT_OK;}
  sl_result getAllSupportedScanModes(std::vector<LidarScanMode> & modes, sl_u32) override
  {
    if (failing_mode_queries-- > 0) {return SL_RESULT_OPERATION_TIMEOUT;}
    modes.push_back(express());
    return SL_RESULT_OK;
  }
  sl_result getTypicalScanMode(sl_u16 & mode, sl_u32) override
  {
    mode = express().id;
    return SL_RESULT_OK;
  }
  sl_result startScan(bool, bool, sl_u32, LidarScanMode * used) override {return start(used);}
  sl_result startScanExpress(bool, sl_u16, sl_u32, LidarScanMode * used, sl_u32) override
  {
    return start(used);
  }
  sl_result getHealth(sl_lidar_response_device_health_t & health, sl_u32) override
  {
    health = {};
    return SL_RESULT_OK;
  }
  sl_result getDeviceInfo(sl_lidar_response_device_info_t & info, sl_u32) override
  {
    info = {};
    return SL_RESULT_OK;
  }
  sl_result checkMotorCtrlSupport(MotorCtrlSupport &, sl_u32) override {return SL_RESULT_OK;}
  sl_result getFrequency(const LidarScanMode &, const Node *, size_t, float &) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  sl_result setLidarIpConf(const sl_lidar_ip_conf_t &, sl_u32) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  sl_result getLidarIpConf(sl_lidar_ip_conf_t &, sl_u32) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  sl_result getDeviceMacAddr(sl_u8 *, sl_u32) override {return SL_RESULT_OPERATION_NOT_SUPPORT;}
  sl_result stop(sl_u32) override
  {
    scanning = false;
    return SL_RESULT_OK;
  }
  sl_result grabScanDataHq(Node * nodes, size_t & count, sl_u32 timeout) override
  {
    sl_u64 stamp;
    return grabScanDataHqWithTimeStamp(nodes, count, stamp, timeout);
  }
  sl_result grabScanDataHqWithTimeStamp(
    Node * nodes, size_t & count, sl_u64 & stamp, sl_u32) override
  {
    ++grabs;
    stamp = 0;
    if (sweeps.empty()) {
      need_exit = true;
      return SL_RESULT_OPERATION_TIMEOUT;
    }
    if (static_cast<size_t>(grabs) <= reads.size()) {
      const Read & read = reads[grabs - 1];
      read_ns.push_back(systemNs());
      std::this_thread::sleep_for(std::chrono::milliseconds(read.blocks_ms));
      acquired_ns.push_back(systemNs() - read.age_ms * 1000000LL);
      stamp = getus() - read.age_ms * 1000;  // The clock the SDK's unpackers use.
      if (corrupt_stamp) {stamp = corrupt_stamp(stamp);}
    } else if (grabs % 2 == 0) {std::this_thread::sleep_for(read_time);}
    if (sweeps.front().empty()) {
      sweeps.pop_front();
      return SL_RESULT_OPERATION_TIMEOUT;
    }
    count = sweeps.front().size();
    std::copy(sweeps.front().begin(), sweeps.front().end(), nodes);
    if (!repeat_sweep || !repeat_sweep()) {sweeps.pop_front();}
    return SL_RESULT_OK;
  }
  sl_result ascendScanData(Node * nodes, size_t count) override
  {
    return sdk_->ascendScanData(nodes, count);
  }
  sl_result getScanDataWithIntervalHq(Node *, size_t &) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  sl_result setMotorSpeed(sl_u16 speed) override
  {
    motor_on = speed != 0;
    return SL_RESULT_OK;
  }
  sl_result getMotorInfo(LidarMotorInfo &, sl_u32) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  sl_result negotiateSerialBaudRate(sl_u32, sl_u32 *) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }
  LIDARTechnologyType getLIDARTechnologyType(const sl_lidar_response_device_info_t *) override
  {
    return LIDAR_TECHNOLOGY_TRIANGULATION;
  }
  LIDARMajorType getLIDARMajorType(const sl_lidar_response_device_info_t *) override
  {
    return LIDAR_MAJOR_TYPE_A_SERIES;
  }
  sl_result getModelNameDescriptionString(
    std::string &, bool, const sl_lidar_response_device_info_t *, sl_u32) override
  {
    return SL_RESULT_OPERATION_NOT_SUPPORT;
  }

private:
  // 4000 samples/s, which gives the robot's 720 compensated beams.
  static LidarScanMode express()
  {
    LidarScanMode mode{};
    mode.id = 2;
    mode.us_per_sample = 250;
    mode.max_distance = 12;
    snprintf(mode.scan_mode, sizeof(mode.scan_mode), "Express");
    return mode;
  }
  sl_result start(LidarScanMode * used)
  {
    ++starts;
    motor_on = true;  // The SDK spins the motor up before it sends the scan command.
    if (failing_starts-- > 0) {return SL_RESULT_OPERATION_TIMEOUT;}
    scanning = true;
    *used = express();
    return SL_RESULT_OK;
  }
  std::unique_ptr<ILidarDriver> sdk_{*createSdkLidarDriver()};
};

FakeDriver * fake = nullptr;

class SllidarNode : public ::testing::Test
{
protected:
  void SetUp() override
  {
    need_exit = false;
    driver = std::make_unique<FakeDriver>();
    fake = driver.get();
  }
  void TearDown() override {rclcpp::shutdown();}

  // For nodes that must exist before run() initializes the default context.
  static rclcpp::Context::SharedPtr context()
  {
    auto own = std::make_shared<rclcpp::Context>();
    own->init(0, nullptr);
    return own;
  }

  // Runs work_loop() with these parameters and returns its exit code.
  int run(std::vector<std::string> parameters = {"angle_compensate:=true"})
  {
    std::vector<std::string> words{"test", "--ros-args"};
    for (const auto & parameter : parameters) {
      words.insert(words.end(), {"-p", parameter});
    }
    std::vector<const char *> argv;
    for (const auto & word : words) {argv.push_back(word.c_str());}
    rclcpp::init(static_cast<int>(argv.size()), argv.data());

    const size_t expected = std::count_if(
      driver->sweeps.begin(), driver->sweeps.end(), [](const Sweep & s) {return !s.empty();});
    auto node = std::make_shared<SLlidarNode>();
    auto listener = std::make_shared<rclcpp::Node>("listener");
    auto sub = listener->create_subscription<LaserScan>(
      "scan", 10, [this](LaserScan::ConstSharedPtr m) {scans.push_back(*m);});
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    const auto waiting = [&] {return std::chrono::steady_clock::now() < deadline;};
    while ((node->count_subscribers("scan") == 0 || sub->get_publisher_count() == 0) &&
      waiting())
    {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const int code = node->work_loop();
    while (scans.size() < expected && code == 0 && waiting()) {
      rclcpp::spin_some(listener);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return code;
  }

  std::unique_ptr<FakeDriver> driver;
  std::vector<LaserScan> scans;
};

void expectSameGrid(const LaserScan & a, const LaserScan & b)
{
  EXPECT_EQ(a.ranges.size(), b.ranges.size());
  EXPECT_EQ(a.intensities.size(), b.intensities.size());
  EXPECT_EQ(a.angle_min, b.angle_min);
  EXPECT_EQ(a.angle_max, b.angle_max);
  EXPECT_EQ(a.angle_increment, b.angle_increment);
}

size_t returns(const LaserScan & scan)
{
  return std::count_if(
    scan.ranges.begin(), scan.ranges.end(), [](float r) {return std::isfinite(r);});
}

TEST_F(SllidarNode, CompensatedGridSurvivesEmptySweeps)
{
  // Real sweeps vary in length; empty first and mid-stream.
  driver->sweeps = {sweep(357, 0), sweep(355, 2), sweep(360, 0), sweep(353, 2)};
  EXPECT_EQ(run(), 0);
  ASSERT_EQ(scans.size(), 4u);
  EXPECT_EQ(scans[1].ranges.size(), 720u);
  EXPECT_NEAR(scans[1].angle_min, -M_PI, 1e-6);
  EXPECT_NEAR(scans[1].angle_max, M_PI, 1e-6);
  EXPECT_GT(returns(scans[1]), 700u);
  EXPECT_GT(returns(scans[3]), 700u);
  for (const size_t empty : {0u, 2u}) {
    SCOPED_TRACE(empty);
    expectSameGrid(scans[empty], scans[1]);
    EXPECT_EQ(returns(scans[empty]), 0u);
  }
  expectSameGrid(scans[3], scans[1]);
  EXPECT_FALSE(driver->motor_on);
}

TEST_F(SllidarNode, UncompensatedEmptySweepTerminates)
{
  driver->sweeps = {sweep(357, 0), sweep(355, 2)};
  EXPECT_EQ(run({"angle_compensate:=false"}), 0);
  ASSERT_EQ(scans.size(), 2u);
  EXPECT_EQ(scans[0].ranges.size(), 357u);
  EXPECT_EQ(returns(scans[0]), 0u);
  EXPECT_EQ(returns(scans[1]), 355u);
}

TEST_F(SllidarNode, PeriodDoesNotDependOnReadLatency)
{
  // The first and third sweeps are already waiting in the SDK; the second blocks.
  driver->sweeps = {sweep(357, 2), sweep(355, 2), sweep(357, 0)};
  driver->read_time = std::chrono::milliseconds(200);
  EXPECT_EQ(run(), 0);
  ASSERT_EQ(scans.size(), 3u);
  const double periods[] = {357 * 250e-6, 355 * 250e-6, 357 * 250e-6};
  for (size_t i = 0; i < 3; ++i) {
    SCOPED_TRACE(i);
    EXPECT_NEAR(scans[i].scan_time, periods[i], 1e-6);
    EXPECT_NEAR(std::abs(scans[i].time_increment), periods[i] / 719, 1e-8);
  }
}

TEST_F(SllidarNode, TimeIncrementFollowsMeasurementOrder)
{
  // Each sample's distance grows with measurement order, so the ranges show the ray order.
  Sweep ramp = sweep(360, 1);
  for (size_t i = 0; i < ramp.size(); ++i) {
    ramp[i].dist_mm_q2 = 4000 + 40 * i;
  }
  for (const char * compensate : {"true", "false"}) {
    for (const bool inverted : {false, true}) {
      SCOPED_TRACE(std::string("compensate ") + compensate + (inverted ? ", inverted" : ""));
      SetUp();
      scans.clear();
      driver->sweeps = {ramp};
      EXPECT_EQ(
        run({std::string("angle_compensate:=") + compensate,
          std::string("inverted:=") + (inverted ? "true" : "false")}), 0);
      ASSERT_EQ(scans.size(), 1u);
      const LaserScan & scan = scans[0];
      const size_t n = scan.ranges.size();
      const bool first_ray_first = scan.ranges[n / 4] < scan.ranges[3 * n / 4];
      EXPECT_EQ(first_ray_first, inverted);
      EXPECT_EQ(scan.time_increment > 0, first_ray_first);
      EXPECT_NEAR(std::abs(scan.time_increment) * (n - 1), scan.scan_time, 1e-6);
      EXPECT_GT(scan.scan_time, 0);
      rclcpp::shutdown();
    }
  }
}

// An 89 ms sweep: already waiting, just finished, after a long block, then waiting again.
const std::vector<Read> kReads = {{0, 150}, {100, 95}, {200, 95}, {0, 180}};
constexpr double kToleranceMs = 15;

double msBetween(int64_t from_ns, const LaserScan & scan)
{
  return (rclcpp::Time(scan.header.stamp).nanoseconds() - from_ns) * 1e-6;
}

TEST_F(SllidarNode, FirstSampleStampTracksAcquisition)
{
  for (const char * compensate : {"true", "false"}) {
    for (const char * inverted : {"true", "false"}) {
      SCOPED_TRACE(std::string("compensate ") + compensate + ", inverted " + inverted);
      SetUp();
      scans.clear();
      driver->sweeps.assign(kReads.size(), sweep(355, 2));
      driver->reads = kReads;
      EXPECT_EQ(
        run({"stamp_from_first_sample:=true", std::string("angle_compensate:=") + compensate,
          std::string("inverted:=") + inverted}), 0);
      ASSERT_EQ(scans.size(), kReads.size());
      for (size_t i = 0; i < scans.size(); ++i) {
        EXPECT_NEAR(msBetween(driver->acquired_ns[i], scans[i]), 0, kToleranceMs) << "read " << i;
      }
      rclcpp::shutdown();
    }
  }
}

TEST_F(SllidarNode, DefaultStampIsTheReadStart)
{
  driver->sweeps.assign(kReads.size(), sweep(355, 2));
  driver->reads = kReads;
  EXPECT_EQ(run(), 0);
  ASSERT_EQ(scans.size(), kReads.size());
  for (size_t i = 0; i < scans.size(); ++i) {
    EXPECT_NEAR(msBetween(driver->read_ns[i], scans[i]), 0, kToleranceMs) << "read " << i;
  }
}

TEST_F(SllidarNode, UnusableFirstSampleTimeFallsBackToTheReadStart)
{
  const std::vector<std::function<sl_u64(sl_u64)>> corruptions = {
    [](sl_u64) {return 0;},
    [](sl_u64 stamp) {return stamp + 1000000;},
    [](sl_u64 stamp) {return stamp - 10000000;},
  };
  const char * reasons[] = {"the SDK gave none", "it is in the future", "it is too old"};
  for (size_t c = 0; c < corruptions.size(); ++c) {
    SCOPED_TRACE(c);
    SetUp();
    scans.clear();
    driver->sweeps = {sweep(355, 2)};
    driver->reads = {{100, 95}};
    driver->corrupt_stamp = corruptions[c];
    testing::internal::CaptureStderr();
    EXPECT_EQ(run({"stamp_from_first_sample:=true"}), 0);
    const std::string log = testing::internal::GetCapturedStderr();
    EXPECT_NE(log.find(reasons[c]), std::string::npos) << log;
    ASSERT_EQ(scans.size(), 1u);
    EXPECT_NEAR(msBetween(driver->read_ns[0], scans[0]), 0, kToleranceMs);
    rclcpp::shutdown();
  }
}

TEST_F(SllidarNode, SimulatedTimeIsNotMixedWithTheSdkClock)
{
  driver->sweeps = {sweep(355, 2)};
  driver->reads = {{0, 95}};
  EXPECT_EQ(run({"stamp_from_first_sample:=true", "use_sim_time:=true"}), 0);
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(rclcpp::Time(scans[0].header.stamp).nanoseconds(), 0);  // No /clock here.
}

TEST_F(SllidarNode, UnsupportedModeStopsTheMotorAndFails)
{
  EXPECT_NE(run({"scan_mode:=Boost"}), 0);
  EXPECT_EQ(driver->starts, 0);
  EXPECT_EQ(driver->grabs, 0);
  EXPECT_FALSE(driver->motor_on);
}

TEST_F(SllidarNode, FailedStartIsRetriedThenStopsTheMotorAndFails)
{
  for (const char * mode : {"''", "Express"}) {
    SCOPED_TRACE(mode);
    driver->starts = 0;
    driver->failing_starts = 100;
    EXPECT_NE(run({std::string("scan_mode:=") + mode}), 0);
    EXPECT_EQ(driver->starts, 3);
    EXPECT_EQ(driver->grabs, 0);
    EXPECT_FALSE(driver->motor_on);
    EXPECT_FALSE(driver->scanning);
    rclcpp::shutdown();
  }
}

TEST_F(SllidarNode, FailedModeQueryFails)
{
  driver->failing_mode_queries = 100;
  EXPECT_NE(run({"scan_mode:=Express"}), 0);
  EXPECT_EQ(driver->starts, 0);
  EXPECT_EQ(driver->grabs, 0);
  EXPECT_FALSE(driver->motor_on);
}

TEST_F(SllidarNode, TransientStartFailureRecovers)
{
  driver->failing_mode_queries = 1;
  driver->failing_starts = 1;
  driver->sweeps = {sweep(355, 2)};
  EXPECT_EQ(run({"scan_mode:=Express", "angle_compensate:=true"}), 0);
  EXPECT_EQ(driver->starts, 2);
  ASSERT_EQ(scans.size(), 1u);
  EXPECT_EQ(scans[0].ranges.size(), 720u);
}

TEST_F(SllidarNode, LostScansStopTheMotorAndFail)
{
  driver->sweeps = {sweep(355, 2), sweep(355, 2)};
  driver->sweeps.resize(20);  // The port is gone: every later read times out.
  EXPECT_NE(run(), 0);
  EXPECT_EQ(driver->grabs, 5);
  EXPECT_FALSE(driver->motor_on);
  EXPECT_FALSE(driver->scanning);
}

TEST_F(SllidarNode, IsolatedTimeoutsKeepRunning)
{
  driver->sweeps = {{}, {}, sweep(355, 2), {}, {}, sweep(355, 2), {}, {}};
  EXPECT_EQ(run(), 0);
  EXPECT_EQ(scans.size(), 2u);
}

TEST_F(SllidarNode, StoppedMotorIsNotALostLidar)
{
  auto caller = std::make_shared<rclcpp::Node>("caller", rclcpp::NodeOptions().context(context()));
  auto stop = caller->create_client<std_srvs::srv::Empty>("stop_motor");
  driver->sweeps = {sweep(355, 2)};
  driver->sweeps.resize(20);
  // A request sent before the node has matched the client is lost, so repeat it, and
  // hold back the timeouts until the motor has stopped.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  driver->repeat_sweep = [&] {
      if (!driver->motor_on || std::chrono::steady_clock::now() > deadline) {return false;}
      stop->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      return true;
    };
  EXPECT_EQ(run(), 0);
  EXPECT_FALSE(driver->motor_on);
  EXPECT_TRUE(driver->sweeps.empty());
}
}  // namespace

namespace sl
{
Result<ILidarDriver *> createLidarDriver() {return static_cast<ILidarDriver *>(fake);}
}
