// rsf_library - unit tests.
//
// SPDX-License-Identifier: Apache-2.0
//
// Dependency free on purpose: the library has no test framework requirement and
// this binary is runnable straight from a build tree or from ctest.

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rsf/rsf.hpp"

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <winsock2.h>
#  include <ws2tcpip.h>
#  ifdef _MSC_VER
#    pragma comment(lib, "Ws2_32.lib")
#  endif
#else
#  include <arpa/inet.h>
#  include <netinet/in.h>
#  include <sys/socket.h>
#  include <unistd.h>
#endif

namespace {

int g_failures = 0;
int g_checks = 0;

void report(bool passed, const char* expression, const char* file, int line) {
  ++g_checks;
  if (!passed) {
    ++g_failures;
    std::printf("FAIL %s:%d: %s\n", file, line, expression);
  }
}

#define CHECK(expression) report((expression), #expression, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, tolerance) \
  report(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (tolerance), \
         #a " ~= " #b, __FILE__, __LINE__)

// Builds a DATA frame the way the sensor would, for a given wire dialect.
std::vector<std::uint8_t> makeFrame(rsf::DataType type, const std::vector<std::uint8_t>& payload,
                                    const rsf::FrameLayout& layout, std::uint32_t sequence = 1) {
  std::vector<std::uint8_t> frame;
  rsf::Timestamp stamp;
  stamp.sec = 1774483200;
  stamp.nsec = 123456789;
  rsf::encodeFrame(rsf::MessageType::kData, static_cast<std::uint8_t>(type), stamp, sequence,
                   payload.empty() ? nullptr : payload.data(), payload.size(), layout, frame);
  return frame;
}

void appendF32(std::vector<std::uint8_t>& buffer, float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  buffer.push_back(static_cast<std::uint8_t>(bits & 0xFF));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 8) & 0xFF));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 16) & 0xFF));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 24) & 0xFF));
}

void appendF64(std::vector<std::uint8_t>& buffer, double value) {
  std::uint64_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  for (int i = 0; i < 8; ++i) {
    buffer.push_back(static_cast<std::uint8_t>((bits >> (8 * i)) & 0xFF));
  }
}

void appendU32(std::vector<std::uint8_t>& buffer, std::uint32_t value) {
  for (int i = 0; i < 4; ++i) {
    buffer.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFF));
  }
}

// ******************** CRC ********************

void testCrc() {
  // Reference vector for CRC-16/CCITT-FALSE.
  const char* check = "123456789";
  const std::uint16_t crc =
      rsf::crc16Ccitt(reinterpret_cast<const std::uint8_t*>(check), std::strlen(check));
  CHECK(crc == 0x29B1);

  // Continuing a computation must equal hashing the whole buffer at once.
  const std::uint8_t data[] = {1, 2, 3, 4, 5, 6, 7, 8};
  const std::uint16_t whole = rsf::crc16Ccitt(data, sizeof(data));
  const std::uint16_t partial = rsf::crc16Ccitt(data + 3, 5, rsf::crc16Ccitt(data, 3));
  CHECK(whole == partial);
}

// ******************** Byte order ********************

void testByteOrder() {
  const std::uint8_t bytes[] = {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
  CHECK(rsf::readU16(bytes, rsf::ByteOrder::kLittle) == 0x0201);
  CHECK(rsf::readU16(bytes, rsf::ByteOrder::kBig) == 0x0102);
  CHECK(rsf::readU32(bytes, rsf::ByteOrder::kLittle) == 0x04030201u);
  CHECK(rsf::readU32(bytes, rsf::ByteOrder::kBig) == 0x01020304u);
  CHECK(rsf::readU64(bytes, rsf::ByteOrder::kLittle) == 0x0807060504030201ull);
  CHECK(rsf::readU64(bytes, rsf::ByteOrder::kBig) == 0x0102030405060708ull);

  std::uint8_t out[8] = {};
  rsf::writeU32(out, 0x04030201u, rsf::ByteOrder::kLittle);
  CHECK(std::memcmp(out, bytes, 4) == 0);
  rsf::writeU32(out, 0x01020304u, rsf::ByteOrder::kBig);
  CHECK(std::memcmp(out, bytes, 4) == 0);

  // A reader must refuse to run past the end instead of reading garbage.
  rsf::ByteReader reader(bytes, 6);
  CHECK(reader.u32() == 0x04030201u);
  CHECK(reader.ok());
  reader.u32();
  CHECK(!reader.ok());
}

// ******************** Header codec ********************

void testHeaderRoundTrip() {
  for (const rsf::FrameLayout& layout : rsf::candidateLayouts(rsf::specificationLayout())) {
    std::vector<std::uint8_t> frame;
    rsf::Timestamp stamp;
    stamp.sec = 1234567890;
    stamp.nsec = 987654321;
    rsf::encodeCommand(rsf::CommandType::kStartRsf, stamp, 42, layout, frame);

    CHECK(frame.size() == rsf::kHeaderSize + rsf::kCrcSize);
    CHECK(frame[0] == 'S' && frame[1] == 'P');

    rsf::MessageHeader header;
    CHECK(rsf::decodeHeader(frame.data(), layout, header));
    CHECK(header.message_type == rsf::MessageType::kCmd);
    CHECK(header.commandType() == rsf::CommandType::kStartRsf);
    CHECK(header.sequence == 42);
    CHECK(header.stamp.sec == 1234567890u);
    CHECK(header.stamp.nsec == 987654321u);

    const std::size_t expected_length =
        layout.length_convention == rsf::LengthConvention::kExcludesCrc
            ? rsf::kHeaderSize
            : rsf::kHeaderSize + rsf::kCrcSize;
    CHECK(header.length == expected_length);

    const std::uint16_t crc = rsf::crc16Ccitt(frame.data(), rsf::kHeaderSize);
    CHECK(rsf::readU16(frame.data() + rsf::kHeaderSize, layout.crc_order) == crc);
  }
}

// ******************** Payload decoding ********************

void testOdometryDecode() {
  std::vector<std::uint8_t> payload;
  appendF32(payload, 1.5f);
  appendF32(payload, -2.5f);
  appendF32(payload, 3.25f);
  appendF32(payload, 0.0f);
  appendF32(payload, 0.0f);
  appendF32(payload, 0.0f);
  appendF32(payload, 1.0f);
  for (int i = 0; i < 36; ++i) {
    appendF32(payload, static_cast<float>(i));
  }
  appendF32(payload, 0.5f);
  appendF32(payload, 0.25f);
  appendF32(payload, 0.125f);
  appendF32(payload, 0.0625f);
  appendF32(payload, 0.03125f);
  appendF32(payload, 0.015625f);
  for (int i = 0; i < 36; ++i) {
    appendF32(payload, static_cast<float>(100 + i));
  }

  CHECK(payload.size() == rsf::payload_size::kOdometry);

  rsf::Odometry odometry;
  CHECK(rsf::decode::odometry(payload.data(), payload.size(), odometry));
  CHECK_NEAR(odometry.position.x, 1.5, 1e-6);
  CHECK_NEAR(odometry.position.y, -2.5, 1e-6);
  CHECK_NEAR(odometry.position.z, 3.25, 1e-6);
  CHECK_NEAR(odometry.orientation.w, 1.0, 1e-6);
  CHECK_NEAR(odometry.pose_covariance[35], 35.0, 1e-6);
  CHECK_NEAR(odometry.linear_velocity.x, 0.5, 1e-6);
  CHECK_NEAR(odometry.angular_velocity.z, 0.015625, 1e-9);
  CHECK_NEAR(odometry.velocity_covariance[0], 100.0, 1e-6);
  CHECK_NEAR(odometry.velocity_covariance[35], 135.0, 1e-6);

  // A truncated payload must be rejected rather than read out of bounds.
  payload.pop_back();
  CHECK(!rsf::decode::odometry(payload.data(), payload.size(), odometry));
}

void testPointCloudDecode() {
  // Specification form: a bare POINTXYZIT array.
  std::vector<std::uint8_t> bare;
  for (int i = 0; i < 3; ++i) {
    appendF32(bare, static_cast<float>(i));
    appendF32(bare, static_cast<float>(i) + 0.5f);
    appendF32(bare, static_cast<float>(i) + 0.25f);
    appendF32(bare, static_cast<float>(10 * i));
    appendU32(bare, 1774483200u + static_cast<std::uint32_t>(i));
    appendU32(bare, 500u);
  }
  CHECK(bare.size() == 3 * rsf::payload_size::kPoint);

  rsf::PointCloud cloud;
  CHECK(rsf::decode::pointCloud(bare.data(), bare.size(), cloud));
  CHECK(cloud.points.size() == 3);
  CHECK_NEAR(cloud.points[2].x, 2.0, 1e-6);
  CHECK_NEAR(cloud.points[2].intensity, 20.0, 1e-6);
  CHECK(cloud.points[2].sec == 1774483202u);
  CHECK(cloud.points[1].nsec == 500u);

  // Legacy form: a Uint32 point count in front of the same array.
  std::vector<std::uint8_t> counted;
  appendU32(counted, 3);
  counted.insert(counted.end(), bare.begin(), bare.end());

  rsf::PointCloud counted_cloud;
  CHECK(rsf::decode::pointCloud(counted.data(), counted.size(), counted_cloud));
  CHECK(counted_cloud.points.size() == 3);
  CHECK_NEAR(counted_cloud.points[2].x, 2.0, 1e-6);

  // A count that disagrees with the payload length is not a valid legacy frame.
  counted[0] = 9;
  CHECK(!rsf::decode::pointCloud(counted.data(), counted.size(), counted_cloud));

  // An empty cloud is legal.
  CHECK(rsf::decode::pointCloud(bare.data(), 0, cloud));
  CHECK(cloud.points.empty());
}

void testNavSatFixDecode() {
  std::vector<std::uint8_t> payload;
  appendF64(payload, 35.6812362);
  appendF64(payload, 139.7671248);
  appendF64(payload, 40.5);
  for (int i = 0; i < 9; ++i) {
    appendF64(payload, static_cast<double>(i) * 0.5);
  }
  payload.push_back(static_cast<std::uint8_t>(0xFF));  // status = -1
  payload.push_back(0x03);                            // service low byte
  payload.push_back(0x00);                            // service high byte
  payload.push_back(2);                               // covariance type

  CHECK(payload.size() == rsf::payload_size::kNavSatFix);

  rsf::NavSatFix fix;
  CHECK(rsf::decode::navSatFix(payload.data(), payload.size(), fix));
  CHECK_NEAR(fix.latitude, 35.6812362, 1e-9);
  CHECK_NEAR(fix.longitude, 139.7671248, 1e-9);
  CHECK_NEAR(fix.altitude, 40.5, 1e-9);
  CHECK(fix.status == -1);
  CHECK(!fix.hasFix());
  CHECK(fix.service == (rsf::kServiceGps | rsf::kServiceGlonass));
  CHECK(fix.position_covariance_type == 2);
  CHECK_NEAR(fix.position_covariance[8], 4.0, 1e-9);
}

void testGgaDecode() {
  std::vector<std::uint8_t> payload;
  const char* id = "$GPGGA";
  payload.insert(payload.end(), id, id + 6);
  appendF64(payload, 12345.0);
  appendF64(payload, 3540.87417);   // 35 deg 40.87417 min
  appendF64(payload, 13946.02749);  // 139 deg 46.02749 min
  payload.push_back('N');
  payload.push_back('E');
  payload.push_back('M');
  payload.push_back('M');
  appendU32(payload, 4);   // RTK fixed
  appendU32(payload, 21);  // satellites
  appendF32(payload, 0.8f);
  appendF32(payload, 40.5f);
  appendF32(payload, 36.7f);
  appendU32(payload, 3);
  const char* station = "0123\0\0\0\0";
  payload.insert(payload.end(), station, station + 8);

  CHECK(payload.size() == rsf::payload_size::kGga);

  rsf::GgaSentence gga;
  CHECK(rsf::decode::gga(payload.data(), payload.size(), gga));
  CHECK(gga.message_id == "$GPGGA");
  CHECK(gga.num_satellites == 21);
  CHECK(gga.quality() == rsf::GgaQuality::kRtkFixed);
  CHECK(std::string(gga.qualityName()) == "rtk-fixed");
  CHECK(gga.station_id == "0123");
  CHECK(gga.altitude_units == 'M');
  CHECK(gga.undulation_units == 'M');
  CHECK(gga.diff_age == 3);
  CHECK_NEAR(gga.undulation, 36.7, 1e-5);
  // ddmm.mmmm must be converted to signed decimal degrees.
  CHECK_NEAR(gga.latitudeDegrees(), 35.6812361667, 1e-7);
  CHECK_NEAR(gga.longitudeDegrees(), 139.7671248333, 1e-7);

  // The southern and western hemispheres come out negative.
  gga.latitude_direction = 'S';
  gga.longitude_direction = 'W';
  CHECK(gga.latitudeDegrees() < 0.0);
  CHECK(gga.longitudeDegrees() < 0.0);
}

void testRmcDecode() {
  std::vector<std::uint8_t> payload;
  const char* id = "$GPRMC";
  payload.insert(payload.end(), id, id + 6);
  appendF64(payload, 12345.0);
  appendF64(payload, 35.6812362);   // section 3.8.5 declares degrees, not ddmm
  appendF64(payload, 139.7671248);
  payload.push_back('N');
  payload.push_back('E');
  appendF64(payload, 10.0);   // knots
  appendF64(payload, 92.5);   // track
  const char* date = "120326\0\0\0\0\0\0\0\0\0\0";
  payload.insert(payload.end(), date, date + 16);
  appendF64(payload, 7.5);  // magnetic variation
  payload.push_back('W');
  payload.push_back('V');
  payload.push_back('R');  // RTK fix

  CHECK(payload.size() == rsf::payload_size::kRmc);

  rsf::RmcSentence rmc;
  CHECK(rsf::decode::rmc(payload.data(), payload.size(), rmc));
  CHECK(rmc.message_id == "$GPRMC");
  CHECK(rmc.date == "120326");
  CHECK(rmc.mode == 'R');
  CHECK(std::string(rmc.modeName()) == "rtk-fixed");
  CHECK(rmc.status == 'V');
  CHECK_NEAR(rmc.magnetic_variation, 7.5, 1e-9);
  CHECK(rmc.magnetic_variation_direction == 'W');
  CHECK_NEAR(rmc.latitudeDegrees(), 35.6812362, 1e-9);
  CHECK_NEAR(rmc.longitudeDegrees(), 139.7671248, 1e-9);
  CHECK_NEAR(rmc.speedMetersPerSecond(), 5.14444, 1e-5);

  rmc.longitude_direction = 'W';
  CHECK(rmc.longitudeDegrees() < 0.0);
}

void testZdaDecode() {
  std::vector<std::uint8_t> payload;
  const char* id = "$GPZDA";
  payload.insert(payload.end(), id, id + 6);
  appendU32(payload, 45296);  // utc seconds
  payload.push_back(12);      // day
  payload.push_back(3);       // month
  payload.push_back(0xEA);    // year 2026, little-endian
  payload.push_back(0x07);
  payload.push_back(0);  // hour offset, always 0
  payload.push_back(0);  // minute offset, always 0

  CHECK(payload.size() == rsf::payload_size::kZda);

  rsf::ZdaSentence zda;
  CHECK(rsf::decode::zda(payload.data(), payload.size(), zda));
  CHECK(zda.message_id == "$GPZDA");
  CHECK(zda.utc_second == 45296u);
  CHECK(zda.day == 12);
  CHECK(zda.month == 3);
  CHECK(zda.year == 2026);
  CHECK(zda.hour_offset_gmt == 0);
  CHECK(zda.minute_offset_gmt == 0);

  // One byte short must be rejected, not read past the end.
  payload.pop_back();
  CHECK(!rsf::decode::zda(payload.data(), payload.size(), zda));
}

void testImuDecode() {
  std::vector<std::uint8_t> payload;
  appendF32(payload, 0.0f);  // orientation, unsupported by the sensor
  appendF32(payload, 0.0f);
  appendF32(payload, 0.0f);
  appendF32(payload, 1.0f);
  appendF32(payload, 0.1f);  // angular velocity
  appendF32(payload, 0.2f);
  appendF32(payload, 0.3f);
  appendF32(payload, 0.0f);  // linear acceleration
  appendF32(payload, 0.0f);
  appendF32(payload, 9.81f);
  for (int i = 0; i < 27; ++i) {
    appendF32(payload, static_cast<float>(i));
  }

  CHECK(payload.size() == rsf::payload_size::kImu);

  rsf::Imu imu;
  CHECK(rsf::decode::imu(payload.data(), payload.size(), imu));
  CHECK_NEAR(imu.angular_velocity.x, 0.1, 1e-6);
  CHECK_NEAR(imu.angular_velocity.z, 0.3, 1e-6);
  CHECK_NEAR(imu.linear_acceleration.z, 9.81, 1e-5);
  CHECK_NEAR(imu.orientation.w, 1.0, 1e-6);
  CHECK_NEAR(imu.orientation_covariance[0], 0.0, 1e-6);
  CHECK_NEAR(imu.angular_velocity_covariance[0], 9.0, 1e-6);
  CHECK_NEAR(imu.linear_acceleration_covariance[8], 26.0, 1e-6);

  // The measured rates are in the IMU frame; the LiDAR x axis reads IMU z.
  const rsf::Vector3f lidar_rates = rsf::imuToLidarFrame(imu.angular_velocity);
  CHECK_NEAR(lidar_rates.x, 0.3, 1e-6);
}

void testDiagnosticsDecode() {
  std::vector<std::uint8_t> payload;
  payload.push_back(192);
  payload.push_back(168);
  payload.push_back(0);
  payload.push_back(100);
  payload.push_back(0xBC);  // port 10940 little-endian
  payload.push_back(0x2A);
  const char* product = "RSF-X001";
  payload.insert(payload.end(), product, product + 8);
  payload.push_back(1);
  payload.push_back(2);
  payload.push_back(3);
  const char* device = "SN000042";
  payload.insert(payload.end(), device, device + 8);
  payload.push_back(0);  // healthy
  appendU32(payload, 47);
  payload.push_back(33);
  for (int i = 0; i < 8; ++i) {
    payload.push_back(i == 0 ? 200 : 0);  // elapsed time = 200 s
  }
  payload.push_back(2);  // odometry state: normal
  payload.push_back(1);  // odometry type: LIO (switch)
  payload.push_back(3);  // gnss state: good
  payload.push_back(2);  // gnss type: GNSS (switch)

  CHECK(payload.size() == rsf::payload_size::kDiagnostics);

  rsf::Diagnostics diagnostics;
  CHECK(rsf::decode::diagnostics(payload.data(), payload.size(), diagnostics));
  CHECK(diagnostics.ip_address == "192.168.0.100");
  CHECK(diagnostics.port == 10940);
  CHECK(diagnostics.product_name == "RSF-X001");
  CHECK(diagnostics.softwareVersion() == "1.2.3");
  CHECK(diagnostics.device_id == "SN000042");
  CHECK(diagnostics.healthy());
  CHECK(diagnostics.device_temperature == 47);
  CHECK(diagnostics.cpu_usage == 33);
  CHECK(diagnostics.elapsed_time == 200);
  CHECK(diagnostics.odometryState() == rsf::StabilityState::kNormal);
  CHECK(diagnostics.odometrySource().kind == rsf::SourceKind::kLio);
  CHECK(diagnostics.gnssState() == rsf::StabilityState::kGood);
  CHECK(diagnostics.gnssSource().kind == rsf::SourceKind::kGnss);
}

// ******************** State strings ********************

void testGnssNames() {
  CHECK(std::string(rsf::toString(rsf::GgaQuality::kRtkFixed)) == "rtk-fixed");
  CHECK(std::string(rsf::toString(rsf::GgaQuality::kInvalid)) == "invalid");
  CHECK(std::string(rsf::toString(static_cast<rsf::GgaQuality>(99))) == "unknown");

  CHECK(std::string(rsf::toString(rsf::FixStatus::kNoFix)) == "no-fix");
  CHECK(std::string(rsf::toString(rsf::FixStatus::kGbasFix)) == "gbas-fix");
  CHECK(std::string(rsf::toString(rsf::CovarianceType::kDiagonalKnown)) == "diagonal-known");

  // Section 3.8.5 positioning modes.
  CHECK(std::string(rsf::rmcModeName('R')) == "rtk-fixed");
  CHECK(std::string(rsf::rmcModeName('F')) == "rtk-float");
  CHECK(std::string(rsf::rmcModeName('N')) == "no-fix");
  CHECK(std::string(rsf::rmcModeName('E')) == "dead-reckoning");
  CHECK(std::string(rsf::rmcModeName('A')) == "single");
  CHECK(std::string(rsf::rmcModeName('D')) == "dgps");
  CHECK(std::string(rsf::rmcModeName('\0')) == "unknown");
  CHECK(std::string(rsf::rmcModeName('Z')) == "unknown");

  // Section 3.8.3 service bit flags.
  CHECK(rsf::gnssServiceToString(0) == "none");
  CHECK(rsf::gnssServiceToString(rsf::kServiceGps) == "GPS");
  CHECK(rsf::gnssServiceToString(rsf::kServiceGps | rsf::kServiceGlonass) == "GPS|GLONASS");
  CHECK(rsf::gnssServiceToString(rsf::kServiceBeidou | rsf::kServiceGalileo) == "BeiDou|GALILEO");
  CHECK(rsf::gnssServiceToString(0x000F) == "GPS|GLONASS|BeiDou|GALILEO");
  // An undefined bit must be visible rather than silently dropped.
  CHECK(rsf::gnssServiceToString(rsf::kServiceGps | 0x0100) == "GPS|?");
  CHECK(rsf::gnssServiceToString(0x0100) == "?");
}

void testStateStrings() {
  CHECK(rsf::parseStabilityState("abnormal") == rsf::StabilityState::kAbnormal);
  CHECK(rsf::parseStabilityState("be careful") == rsf::StabilityState::kBeCareful);
  CHECK(rsf::parseStabilityState("normal") == rsf::StabilityState::kNormal);
  CHECK(rsf::parseStabilityState("good") == rsf::StabilityState::kGood);
  CHECK(rsf::parseStabilityState("  GOOD\n") == rsf::StabilityState::kGood);
  CHECK(rsf::parseStabilityState("nonsense") == rsf::StabilityState::kUnknown);

  const rsf::SourceInfo lio_raw = rsf::parseSourceInfo("LIO raw");
  CHECK(lio_raw.selection == rsf::SourceSelection::kRaw);
  CHECK(lio_raw.kind == rsf::SourceKind::kLio);

  const rsf::SourceInfo gnss_raw = rsf::parseSourceInfo("GNSS raw");
  CHECK(gnss_raw.selection == rsf::SourceSelection::kRaw);
  CHECK(gnss_raw.kind == rsf::SourceKind::kGnss);

  CHECK(rsf::parseSourceInfo("LIO (switch)").selection == rsf::SourceSelection::kLioSwitched);
  CHECK(rsf::parseSourceInfo("GNSS (switch)").selection == rsf::SourceSelection::kGnssSwitched);

  // Spacing inside the literals of table 3-13 must not matter.
  const rsf::SourceInfo lio_abnormal = rsf::parseSourceInfo("LIO ( gnss is abnormal )");
  CHECK(lio_abnormal.selection == rsf::SourceSelection::kLioGnssAbnormal);
  CHECK(lio_abnormal.kind == rsf::SourceKind::kLio);

  const rsf::SourceInfo gnss_abnormal = rsf::parseSourceInfo("GNSS ( lio is abnormal )");
  CHECK(gnss_abnormal.selection == rsf::SourceSelection::kGnssLioAbnormal);
  CHECK(gnss_abnormal.kind == rsf::SourceKind::kGnss);
}

void testImuAxes() {
  // Section 3.8.7: IMU (x, y, z) corresponds to LiDAR (y, z, x), so the LiDAR x
  // rate is the IMU z rate.
  rsf::Vector3f imu_rates;
  imu_rates.x = 1.0f;
  imu_rates.y = 2.0f;
  imu_rates.z = 3.0f;
  const rsf::Vector3f lidar = rsf::imuToLidarFrame(imu_rates);
  CHECK_NEAR(lidar.x, 3.0, 1e-6);
  CHECK_NEAR(lidar.y, 1.0, 1e-6);
  CHECK_NEAR(lidar.z, 2.0, 1e-6);
}

// ******************** Encoding ********************

void testByteWriter() {
  std::vector<std::uint8_t> buffer;
  rsf::ByteWriter w(buffer);
  w.u8(0x12);
  w.i8(-2);
  w.u16(0x3456);
  w.u32(0x789ABCDEu);
  w.u64(0x0102030405060708ull);
  w.f32(1.5f);
  w.f64(-2.25);
  w.fixedString("ab", 4);
  CHECK(buffer.size() == 1 + 1 + 2 + 4 + 8 + 4 + 8 + 4);

  rsf::ByteReader r(buffer.data(), buffer.size());
  CHECK(r.u8() == 0x12);
  CHECK(r.i8() == -2);
  CHECK(r.u16() == 0x3456);
  CHECK(r.u32() == 0x789ABCDEu);
  CHECK(r.u64() == 0x0102030405060708ull);
  CHECK_NEAR(r.f32(), 1.5, 1e-9);
  CHECK_NEAR(r.f64(), -2.25, 1e-12);
  CHECK(r.fixedString(4) == "ab");  // the field is NUL padded to its width
  CHECK(r.ok());
  CHECK(r.remaining() == 0);

  // A string longer than the field is truncated rather than overrunning it.
  std::vector<std::uint8_t> narrow;
  rsf::ByteWriter(narrow).fixedString("abcdefgh", 3);
  CHECK(narrow.size() == 3);
  CHECK(std::string(narrow.begin(), narrow.end()) == "abc");
}

// Every payload must survive encode -> decode unchanged, which also pins the
// field order of the encoders to that of the decoders.
void testEncodeDecodeRoundTrip() {
  std::vector<std::uint8_t> payload;

  {
    rsf::Odometry original;
    original.position = {1.5f, -2.5f, 3.25f};
    original.orientation = {0.0f, 0.0f, 0.7071068f, 0.7071068f};
    original.linear_velocity = {0.5f, 0.25f, 0.125f};
    original.angular_velocity = {0.0625f, 0.03125f, 0.015625f};
    for (std::size_t i = 0; i < 36; ++i) {
      original.pose_covariance[i] = static_cast<float>(i);
      original.velocity_covariance[i] = static_cast<float>(100 + i);
    }

    rsf::encode::odometry(original, payload);
    CHECK(payload.size() == rsf::payload_size::kOdometry);

    rsf::Odometry decoded;
    CHECK(rsf::decode::odometry(payload.data(), payload.size(), decoded));
    CHECK_NEAR(decoded.position.x, original.position.x, 1e-6);
    CHECK_NEAR(decoded.position.z, original.position.z, 1e-6);
    CHECK_NEAR(decoded.orientation.w, original.orientation.w, 1e-6);
    CHECK_NEAR(decoded.angular_velocity.z, original.angular_velocity.z, 1e-9);
    CHECK_NEAR(decoded.pose_covariance[35], 35.0, 1e-6);
    CHECK_NEAR(decoded.velocity_covariance[35], 135.0, 1e-6);
  }

  {
    rsf::PointCloud original;
    original.points.resize(4);
    for (std::size_t i = 0; i < original.points.size(); ++i) {
      original.points[i].x = static_cast<float>(i);
      original.points[i].y = static_cast<float>(i) * 2.0f;
      original.points[i].z = static_cast<float>(i) * 3.0f;
      original.points[i].intensity = static_cast<float>(i) * 10.0f;
      original.points[i].sec = 1774483200u + static_cast<std::uint32_t>(i);
      original.points[i].nsec = 500u;
    }

    rsf::encode::pointCloud(original, payload);
    CHECK(payload.size() == 4 * rsf::payload_size::kPoint);

    rsf::PointCloud decoded;
    CHECK(rsf::decode::pointCloud(payload.data(), payload.size(), decoded));
    CHECK(decoded.points.size() == 4);
    CHECK_NEAR(decoded.points[3].z, 9.0, 1e-6);
    CHECK(decoded.points[3].sec == 1774483203u);
  }

  {
    rsf::NavSatFix original;
    original.latitude = 35.6812362;
    original.longitude = 139.7671248;
    original.altitude = 40.5;
    original.status = static_cast<std::int8_t>(rsf::FixStatus::kGbasFix);
    original.service = rsf::kServiceGps | rsf::kServiceGalileo;
    original.position_covariance_type = 3;
    original.position_covariance[8] = 9.0;

    rsf::encode::navSatFix(original, payload);
    CHECK(payload.size() == rsf::payload_size::kNavSatFix);

    rsf::NavSatFix decoded;
    CHECK(rsf::decode::navSatFix(payload.data(), payload.size(), decoded));
    CHECK_NEAR(decoded.latitude, original.latitude, 1e-12);
    CHECK_NEAR(decoded.longitude, original.longitude, 1e-12);
    CHECK(decoded.status == original.status);
    CHECK(decoded.service == original.service);
    CHECK(decoded.position_covariance_type == 3);
    CHECK_NEAR(decoded.position_covariance[8], 9.0, 1e-12);
  }

  {
    rsf::GgaSentence original;
    original.message_id = "$GPGGA";
    original.utc_second = 123519.0;
    original.latitude = 3540.87417;
    original.longitude = 13946.02749;
    original.latitude_direction = 'N';
    original.longitude_direction = 'E';
    original.altitude_units = 'M';
    original.undulation_units = 'M';
    original.position_status = 4;
    original.num_satellites = 21;
    original.hdop = 0.8f;
    original.altitude = 40.5f;
    original.undulation = 36.7f;
    original.diff_age = 3;
    original.station_id = "0123";

    rsf::encode::gga(original, payload);
    CHECK(payload.size() == rsf::payload_size::kGga);

    rsf::GgaSentence decoded;
    CHECK(rsf::decode::gga(payload.data(), payload.size(), decoded));
    CHECK(decoded.message_id == original.message_id);
    CHECK(decoded.station_id == original.station_id);
    CHECK(decoded.num_satellites == 21);
    CHECK(decoded.quality() == rsf::GgaQuality::kRtkFixed);
    CHECK_NEAR(decoded.latitude, original.latitude, 1e-9);
    CHECK_NEAR(decoded.undulation, original.undulation, 1e-5);
    CHECK(decoded.diff_age == 3);
  }

  {
    rsf::RmcSentence original;
    original.message_id = "$GPRMC";
    original.utc_second = 123519.0;
    original.latitude = 35.6812362;
    original.longitude = 139.7671248;
    original.latitude_direction = 'N';
    original.longitude_direction = 'E';
    original.speed = 10.0;
    original.track = 92.5;
    original.date = "120326";
    original.magnetic_variation = 7.5;
    original.magnetic_variation_direction = 'W';
    original.status = 'V';
    original.mode = 'R';

    rsf::encode::rmc(original, payload);
    CHECK(payload.size() == rsf::payload_size::kRmc);

    rsf::RmcSentence decoded;
    CHECK(rsf::decode::rmc(payload.data(), payload.size(), decoded));
    CHECK(decoded.message_id == original.message_id);
    CHECK(decoded.date == original.date);
    CHECK(decoded.mode == 'R');
    CHECK(decoded.status == 'V');
    CHECK(decoded.magnetic_variation_direction == 'W');
    CHECK_NEAR(decoded.speed, 10.0, 1e-12);
    CHECK_NEAR(decoded.track, 92.5, 1e-12);
  }

  {
    rsf::ZdaSentence original;
    original.message_id = "$GPZDA";
    original.utc_second = 45296;
    original.day = 12;
    original.month = 3;
    original.year = 2026;

    rsf::encode::zda(original, payload);
    CHECK(payload.size() == rsf::payload_size::kZda);

    rsf::ZdaSentence decoded;
    CHECK(rsf::decode::zda(payload.data(), payload.size(), decoded));
    CHECK(decoded.message_id == original.message_id);
    CHECK(decoded.utc_second == 45296u);
    CHECK(decoded.year == 2026);
    CHECK(decoded.month == 3);
    CHECK(decoded.day == 12);
  }

  {
    rsf::Imu original;
    original.angular_velocity = {0.1f, 0.2f, 0.3f};
    original.linear_acceleration = {0.0f, 0.0f, 9.81f};
    original.angular_velocity_covariance[4] = 0.5f;

    rsf::encode::imu(original, payload);
    CHECK(payload.size() == rsf::payload_size::kImu);

    rsf::Imu decoded;
    CHECK(rsf::decode::imu(payload.data(), payload.size(), decoded));
    CHECK_NEAR(decoded.angular_velocity.z, 0.3, 1e-6);
    CHECK_NEAR(decoded.linear_acceleration.z, 9.81, 1e-5);
    CHECK_NEAR(decoded.angular_velocity_covariance[4], 0.5, 1e-6);
  }

  {
    rsf::Diagnostics original;
    original.ip_address_raw = 192u | (168u << 8) | (0u << 16) | (100u << 24);
    original.port = 10940;
    original.product_name = "RSF-X001";
    original.software_major = 1;
    original.software_minor = 0;
    original.software_patch = 3;
    original.device_id = "SN000042";
    original.device_status = 0;
    original.device_temperature = 47;
    original.cpu_usage = 33;
    original.elapsed_time = 123456;
    original.odometry_state = 2;
    original.odometry_type = 1;
    original.gnss_state = 3;
    original.gnss_type = 2;

    rsf::encode::diagnostics(original, payload);
    CHECK(payload.size() == rsf::payload_size::kDiagnostics);

    rsf::Diagnostics decoded;
    CHECK(rsf::decode::diagnostics(payload.data(), payload.size(), decoded));
    // The octets travel in order, so the dotted quad comes back intact.
    CHECK(decoded.ip_address == "192.168.0.100");
    CHECK(decoded.port == 10940);
    CHECK(decoded.product_name == "RSF-X001");
    CHECK(decoded.device_id == "SN000042");
    CHECK(decoded.softwareVersion() == "1.0.3");
    CHECK(decoded.elapsed_time == 123456u);
    CHECK(decoded.odometryState() == rsf::StabilityState::kNormal);
    CHECK(decoded.gnssSource().kind == rsf::SourceKind::kGnss);
  }

  {
    rsf::encode::text("GNSS (switch)", payload);
    std::string decoded;
    CHECK(rsf::decode::text(payload.data(), payload.size(), decoded));
    CHECK(decoded == "GNSS (switch)");
  }
}

// ******************** Frame parsing ********************

std::vector<std::uint8_t> makeOdometryPayload(float x) {
  std::vector<std::uint8_t> payload;
  appendF32(payload, x);
  payload.resize(rsf::payload_size::kOdometry, 0);
  return payload;
}

void testParserSingleFrame() {
  for (const rsf::FrameLayout& layout : rsf::candidateLayouts(rsf::specificationLayout())) {
    const std::vector<std::uint8_t> frame =
        makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(7.5f), layout);

    rsf::FrameParser parser;
    parser.append(frame.data(), frame.size());

    rsf::FrameView view;
    CHECK(parser.next(view));
    CHECK(view.isData());
    CHECK(view.dataType() == rsf::DataType::kSwitchOdom);
    CHECK(view.payload_size == rsf::payload_size::kOdometry);
    CHECK(view.header.stamp.sec == 1774483200u);

    rsf::Odometry odometry;
    CHECK(rsf::decode::odometry(view.payload, view.payload_size, odometry));
    CHECK_NEAR(odometry.position.x, 7.5, 1e-6);

    CHECK(!parser.next(view));
    CHECK(parser.stats().frames_accepted == 1);
    CHECK(parser.stats().crc_errors == 0);
  }
}

void testParserByteAtATime() {
  // The stream splits wherever TCP feels like it, including in the middle of a
  // header, so feeding one byte at a time must still produce the frame.
  const rsf::FrameLayout layout = rsf::specificationLayout();
  const std::vector<std::uint8_t> frame =
      makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(1.0f), layout);

  rsf::FrameParser parser;
  rsf::FrameView view;
  int decoded = 0;
  for (std::size_t i = 0; i < frame.size(); ++i) {
    parser.append(frame.data() + i, 1);
    while (parser.next(view)) {
      ++decoded;
    }
  }
  CHECK(decoded == 1);
}

void testParserMultipleFramesAndDialectLatch() {
  const rsf::FrameLayout layout = rsf::legacyLayout();
  std::vector<std::uint8_t> stream;
  for (int i = 0; i < 10; ++i) {
    const std::vector<std::uint8_t> frame = makeFrame(
        rsf::DataType::kUtmOdom, makeOdometryPayload(static_cast<float>(i)), layout,
        static_cast<std::uint32_t>(i));
    stream.insert(stream.end(), frame.begin(), frame.end());
  }

  rsf::FrameParser parser;
  parser.append(stream.data(), stream.size());

  int decoded = 0;
  rsf::FrameView view;
  while (parser.next(view)) {
    rsf::Odometry odometry;
    CHECK(rsf::decode::odometry(view.payload, view.payload_size, odometry));
    CHECK_NEAR(odometry.position.x, static_cast<double>(decoded), 1e-6);
    ++decoded;
  }

  CHECK(decoded == 10);
  // The legacy dialect must have been detected and latched from the wire.
  CHECK(parser.layoutResolved());
  CHECK(parser.layout() == layout);
  CHECK(parser.stats().resyncs == 0);
}

void testParserResynchronises() {
  const rsf::FrameLayout layout = rsf::specificationLayout();
  const std::vector<std::uint8_t> good =
      makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(4.0f), layout);

  std::vector<std::uint8_t> stream;
  // Junk that even contains a false sync pattern.
  const std::uint8_t junk[] = {0x00, 'S', 'P', 0xFF, 0xFF, 0x12, 0x34};
  stream.insert(stream.end(), junk, junk + sizeof(junk));
  stream.insert(stream.end(), good.begin(), good.end());

  rsf::FrameParser parser;
  parser.append(stream.data(), stream.size());

  rsf::FrameView view;
  CHECK(parser.next(view));
  CHECK(view.dataType() == rsf::DataType::kSwitchOdom);
  CHECK(parser.stats().frames_accepted == 1);
  CHECK(parser.stats().bytes_discarded == sizeof(junk));
}

void testParserRejectsCorruptedPayload() {
  const rsf::FrameLayout layout = rsf::specificationLayout();
  std::vector<std::uint8_t> frame =
      makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(4.0f), layout);
  frame[rsf::kHeaderSize + 4] ^= 0xFF;  // flip a payload bit, leaving the CRC stale

  rsf::FrameParser parser;
  parser.append(frame.data(), frame.size());

  rsf::FrameView view;
  CHECK(!parser.next(view));
  CHECK(parser.stats().frames_accepted == 0);

  // The next good frame still gets through after the damaged one is skipped.
  const std::vector<std::uint8_t> good =
      makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(5.0f), layout);
  parser.append(good.data(), good.size());
  CHECK(parser.next(view));
  CHECK(view.dataType() == rsf::DataType::kSwitchOdom);
}

void testParserFixedLayoutMode() {
  // With detection off, a frame in the other dialect must not be accepted.
  rsf::ParserOptions options;
  options.auto_detect_layout = false;
  options.layout = rsf::specificationLayout();

  rsf::FrameParser parser(options);
  const std::vector<std::uint8_t> frame =
      makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(1.0f), rsf::legacyLayout());
  parser.append(frame.data(), frame.size());

  rsf::FrameView view;
  CHECK(!parser.next(view));
  CHECK(parser.layoutResolved());
  CHECK(parser.layout() == rsf::specificationLayout());
}

void testParserTextFrame() {
  const rsf::FrameLayout layout = rsf::specificationLayout();
  const std::string text = "GNSS ( lio is abnormal )";
  const std::vector<std::uint8_t> payload(text.begin(), text.end());
  const std::vector<std::uint8_t> frame =
      makeFrame(rsf::DataType::kSwitchFixType, payload, layout);

  rsf::FrameParser parser;
  parser.append(frame.data(), frame.size());

  rsf::FrameView view;
  CHECK(parser.next(view));
  CHECK(view.dataType() == rsf::DataType::kSwitchFixType);

  std::string decoded;
  CHECK(rsf::decode::text(view.payload, view.payload_size, decoded));
  CHECK(decoded == text);
  CHECK(rsf::parseSourceInfo(decoded).kind == rsf::SourceKind::kGnss);
}

// ******************** End to end over a loopback socket ********************

// A stand-in for the sensor: accepts one connection, streams a fixed set of
// frames, and parses whatever commands the client sends back. It exercises the
// socket layer and Client together, which no amount of buffer level testing
// covers.
class MockSensor {
 public:
#ifdef _WIN32
  using Handle = SOCKET;
  static constexpr Handle kInvalid = INVALID_SOCKET;
#else
  using Handle = int;
  static constexpr Handle kInvalid = -1;
#endif

  ~MockSensor() { stop(); }

  bool start() {
#ifdef _WIN32
    WSADATA data;
    ::WSAStartup(MAKEWORD(2, 2), &data);
#endif
    listener_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listener_ == kInvalid) {
      return false;
    }

    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = 0;  // let the OS pick a free port
    if (::bind(listener_, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
      return false;
    }
    if (::listen(listener_, 1) != 0) {
      return false;
    }

#ifdef _WIN32
    int length = sizeof(address);
#else
    socklen_t length = sizeof(address);
#endif
    if (::getsockname(listener_, reinterpret_cast<sockaddr*>(&address), &length) != 0) {
      return false;
    }
    port_ = ntohs(address.sin_port);
    return true;
  }

  std::uint16_t port() const { return port_; }

  void serve(std::vector<std::vector<std::uint8_t>> frames) {
    thread_ = std::thread([this, frames]() {
      // Bounded wait, so a client that never arrives fails the test instead of
      // wedging it in accept() forever.
      fd_set readable;
      FD_ZERO(&readable);
      FD_SET(listener_, &readable);
      timeval timeout;
      timeout.tv_sec = 5;
      timeout.tv_usec = 0;
      if (::select(static_cast<int>(listener_) + 1, &readable, nullptr, nullptr, &timeout) <= 0) {
        return;
      }

      client_ = ::accept(listener_, nullptr, nullptr);
      if (client_ == kInvalid) {
        return;
      }

      for (const std::vector<std::uint8_t>& frame : frames) {
        const char* cursor = reinterpret_cast<const char*>(frame.data());
        std::size_t remaining = frame.size();
        while (remaining > 0) {
          const int written = ::send(client_, cursor, static_cast<int>(remaining), 0);
          if (written <= 0) {
            return;
          }
          cursor += written;
          remaining -= static_cast<std::size_t>(written);
        }
      }

      // Collect the client's commands until it hangs up.
      char buffer[1024];
      for (;;) {
        const int count = ::recv(client_, buffer, sizeof(buffer), 0);
        if (count <= 0) {
          break;
        }
        command_parser_.append(reinterpret_cast<const std::uint8_t*>(buffer),
                               static_cast<std::size_t>(count));
        rsf::FrameView view;
        while (command_parser_.next(view)) {
          if (view.header.message_type == rsf::MessageType::kCmd) {
            std::lock_guard<std::mutex> lock(mutex_);
            commands_.push_back(view.header.commandType());
          }
        }
      }

      // The serving thread owns the accepted socket for its whole lifetime, so
      // stop() never closes it from underneath a recv in progress.
      closeHandle(client_);
      client_ = kInvalid;
    });
  }

  std::vector<rsf::CommandType> commands() {
    std::lock_guard<std::mutex> lock(mutex_);
    return commands_;
  }

  void stop() {
    // The recv loop ends when the client hangs up, so joining first is safe and
    // keeps the shutdown ordered.
    if (thread_.joinable()) {
      thread_.join();
    }
    if (listener_ != kInvalid) {
      closeHandle(listener_);
      listener_ = kInvalid;
    }
  }

 private:
  static void closeHandle(Handle handle) {
    if (handle == kInvalid) {
      return;
    }
#ifdef _WIN32
    ::shutdown(handle, SD_BOTH);
    ::closesocket(handle);
#else
    ::shutdown(handle, SHUT_RDWR);
    ::close(handle);
#endif
  }

  Handle listener_ = kInvalid;
  Handle client_ = kInvalid;
  std::uint16_t port_ = 0;
  std::thread thread_;
  rsf::FrameParser command_parser_;
  std::mutex mutex_;
  std::vector<rsf::CommandType> commands_;
};

void testClientOverLoopback() {
  const rsf::FrameLayout layout = rsf::specificationLayout();

  MockSensor sensor;
  if (!sensor.start()) {
    std::printf("SKIP loopback test: could not open a listening socket\n");
    return;
  }

  std::vector<std::vector<std::uint8_t>> frames;
  frames.push_back(makeFrame(rsf::DataType::kSwitchOdom, makeOdometryPayload(2.5f), layout));
  frames.push_back(makeFrame(rsf::DataType::kUtmOdom, makeOdometryPayload(3.5f), layout));

  const std::string text = "LIO (switch)";
  frames.push_back(makeFrame(rsf::DataType::kSwitchOdomType,
                             std::vector<std::uint8_t>(text.begin(), text.end()), layout));
  sensor.serve(frames);

  rsf::ClientConfig config;
  config.host = "127.0.0.1";
  config.port = sensor.port();
  config.auto_reconnect = false;
  config.layout_probe_interval = std::chrono::milliseconds(0);  // no probing needed here
  config.receive_timeout = std::chrono::milliseconds(50);

  int odometry_count = 0;
  int source_count = 0;
  float last_x = 0.0f;
  rsf::SourceKind last_kind = rsf::SourceKind::kUnknown;

  rsf::ClientCallbacks callbacks;
  callbacks.on_odometry = [&](const rsf::Odometry& odometry) {
    ++odometry_count;
    last_x = odometry.position.x;
  };
  callbacks.on_source = [&](const rsf::TextStatus&, const rsf::SourceInfo& info) {
    ++source_count;
    last_kind = info.kind;
  };

  rsf::Client client(config, callbacks);
  CHECK(client.connect());
  CHECK(client.isConnected());

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline && (odometry_count < 2 || source_count < 1)) {
    client.spinOnce(std::chrono::milliseconds(50));
  }

  CHECK(odometry_count == 2);
  CHECK(source_count == 1);
  CHECK_NEAR(last_x, 3.5, 1e-6);
  CHECK(last_kind == rsf::SourceKind::kLio);

  const rsf::ClientStats stats = client.stats();
  CHECK(stats.frames_received == 3);
  CHECK(stats.crc_errors == 0);
  CHECK(stats.data_type_counts[static_cast<unsigned>(rsf::DataType::kSwitchOdom)] == 1);
  CHECK(stats.data_type_counts[static_cast<unsigned>(rsf::DataType::kUtmOdom)] == 1);

  // disconnect() sends the shutdown commands before closing the socket.
  client.disconnect();
  CHECK(!client.isConnected());

  // Give the mock a moment to observe the closed connection and finish.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  sensor.stop();

  const std::vector<rsf::CommandType> commands = sensor.commands();
  CHECK(commands.size() == 4);
  if (commands.size() == 4) {
    CHECK(commands[0] == rsf::CommandType::kStartStreaming);
    CHECK(commands[1] == rsf::CommandType::kStartRsf);
    CHECK(commands[2] == rsf::CommandType::kStopRsf);
    CHECK(commands[3] == rsf::CommandType::kStopStreaming);
  }
}

}  // namespace

// ******************** CDR ********************

// The encapsulation header CDR_LE, which every ROS 2 payload starts with.
bool hasCdrHeader(const std::vector<std::uint8_t>& buffer) {
  return buffer.size() >= 4 && buffer[0] == 0x00 && buffer[1] == 0x01 && buffer[2] == 0x00 &&
         buffer[3] == 0x00;
}

std::uint32_t readCdrU32(const std::vector<std::uint8_t>& buffer, std::size_t offset) {
  return static_cast<std::uint32_t>(buffer[offset]) |
         (static_cast<std::uint32_t>(buffer[offset + 1]) << 8) |
         (static_cast<std::uint32_t>(buffer[offset + 2]) << 16) |
         (static_cast<std::uint32_t>(buffer[offset + 3]) << 24);
}

double readCdrF64(const std::vector<std::uint8_t>& buffer, std::size_t offset) {
  std::uint64_t bits = 0;
  for (int i = 7; i >= 0; --i) {
    bits = (bits << 8) | buffer[offset + static_cast<std::size_t>(i)];
  }
  double value = 0.0;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

void testCdrWriter() {
  // std_msgs/String "ab": 4 byte encapsulation, a length that counts the NUL,
  // the characters, then the NUL itself.
  std::vector<std::uint8_t> buffer;
  rsf::ros2::encodeString("ab", buffer);
  CHECK(hasCdrHeader(buffer));
  CHECK(buffer.size() == 4 + 4 + 3);
  CHECK(readCdrU32(buffer, 4) == 3);
  CHECK(buffer[8] == 'a');
  CHECK(buffer[9] == 'b');
  CHECK(buffer[10] == 0);

  // Alignment is counted from the first byte after the encapsulation header:
  // a uint8 followed by a uint32 leaves three bytes of padding.
  std::vector<std::uint8_t> aligned;
  {
    rsf::CdrWriter writer(aligned);
    writer.u8(0x11);
    writer.u32(0x44332211);
    writer.f64(1.0);
  }
  CHECK(aligned.size() == 4 + 1 + 3 + 4 + 8);
  CHECK(aligned[4] == 0x11);
  CHECK(aligned[5] == 0 && aligned[6] == 0 && aligned[7] == 0);
  CHECK(readCdrU32(aligned, 8) == 0x44332211u);
  CHECK_NEAR(readCdrF64(aligned, 12), 1.0, 0.0);
}

void testCdrNavSatFix() {
  rsf::NavSatFix fix;
  fix.stamp.sec = 1774483200;
  fix.stamp.nsec = 500;
  fix.latitude = 34.6937;
  fix.longitude = 135.5023;
  fix.altitude = 40.5;
  fix.status = static_cast<std::int8_t>(rsf::FixStatus::kGbasFix);
  fix.service = rsf::kServiceGps;
  fix.position_covariance_type = 2;
  fix.position_covariance[0] = 2.5;

  std::vector<std::uint8_t> buffer;
  rsf::ros2::encodeNavSatFix(fix, "g", buffer);

  // Laid out by hand from sensor_msgs/NavSatFix, with frame_id "g":
  //   time 8, string 4 + 2, int8 1, pad 1, uint16 2, pad 6,
  //   3 x float64, 9 x float64, uint8 1.
  CHECK(hasCdrHeader(buffer));
  CHECK(buffer.size() == 4 + 121);
  CHECK(readCdrU32(buffer, 4) == 1774483200u);   // sec
  CHECK(readCdrU32(buffer, 8) == 500u);          // nanosec
  CHECK(readCdrU32(buffer, 12) == 2u);           // frame_id length, NUL included
  CHECK(buffer[16] == 'g' && buffer[17] == 0);
  CHECK(static_cast<std::int8_t>(buffer[18]) == 2);  // status
  CHECK(buffer[20] == 1 && buffer[21] == 0);         // service, little-endian uint16
  CHECK_NEAR(readCdrF64(buffer, 4 + 24), 34.6937, 1e-12);
  CHECK_NEAR(readCdrF64(buffer, 4 + 32), 135.5023, 1e-12);
  CHECK_NEAR(readCdrF64(buffer, 4 + 40), 40.5, 1e-12);
  CHECK_NEAR(readCdrF64(buffer, 4 + 48), 2.5, 1e-12);  // covariance[0]
  CHECK(buffer[4 + 120] == 2);                          // position_covariance_type
}

void testCdrPointCloud() {
  rsf::PointCloud cloud;
  cloud.stamp.sec = 100;
  cloud.stamp.nsec = 0;
  cloud.points.resize(2);
  cloud.points[0].x = 1.0f;
  cloud.points[1].intensity = 7.0f;

  std::vector<std::uint8_t> buffer;
  rsf::ros2::encodePointCloud(cloud, "lidar", buffer);
  CHECK(hasCdrHeader(buffer));

  // height and width follow the header: 8 bytes of time, then a 5 character
  // frame_id as 4 + 6 bytes, padded back to a multiple of four.
  const std::size_t after_header = 4 + 8 + 4 + 6 + 2;
  CHECK(readCdrU32(buffer, after_header) == 1);      // height
  CHECK(readCdrU32(buffer, after_header + 4) == 2);  // width
  CHECK(readCdrU32(buffer, after_header + 8) == 6);  // six PointFields

  // The point data is the last variable length member; two points of 24 bytes
  // each, with is_dense following them.
  CHECK(buffer.size() > 48);
  CHECK(buffer[buffer.size() - 1] == 1);  // is_dense
}

void testRos2Registry() {
  for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
    const rsf::DataType type = static_cast<rsf::DataType>(i);
    CHECK(std::strlen(rsf::ros2::typeName(type)) > 0);
    CHECK(std::strlen(rsf::ros2::defaultTopic(type)) > 0);
    CHECK(std::strlen(rsf::ros2::schemaText(type)) > 0);
  }
  CHECK(std::string(rsf::ros2::typeName(rsf::DataType::kImu)) == "sensor_msgs/msg/Imu");
  CHECK(std::string(rsf::ros2::defaultTopic(rsf::DataType::kImu)) == "/rsf/imu");

  // Every schema that refers to another message carries its definition too,
  // which is what a reader without the message packages needs.
  const std::string odometry = rsf::ros2::schemaText(rsf::DataType::kSwitchOdom);
  CHECK(odometry.find("MSG: geometry_msgs/msg/PoseWithCovariance") != std::string::npos);
  CHECK(odometry.find("MSG: builtin_interfaces/msg/Time") != std::string::npos);
  CHECK(std::string(rsf::ros2::schemaText(rsf::DataType::kSwitchOdomState)) == "string data\n");
}

// ******************** MCAP ********************

std::vector<std::uint8_t> readFile(const std::string& path) {
  std::vector<std::uint8_t> contents;
  std::FILE* file = std::fopen(path.c_str(), "rb");
  if (file == nullptr) {
    return contents;
  }
  std::uint8_t buffer[4096];
  std::size_t read = 0;
  while ((read = std::fread(buffer, 1, sizeof(buffer), file)) > 0) {
    contents.insert(contents.end(), buffer, buffer + read);
  }
  std::fclose(file);
  return contents;
}

std::uint64_t readLeU64(const std::vector<std::uint8_t>& buffer, std::size_t offset) {
  std::uint64_t value = 0;
  for (int i = 7; i >= 0; --i) {
    value = (value << 8) | buffer[offset + static_cast<std::size_t>(i)];
  }
  return value;
}

std::uint32_t readLeU32(const std::vector<std::uint8_t>& buffer, std::size_t offset) {
  std::uint32_t value = 0;
  for (int i = 3; i >= 0; --i) {
    value = (value << 8) | buffer[offset + static_cast<std::size_t>(i)];
  }
  return value;
}

// What a reader finds in a bag. Chunk records are walked into, so the same
// call describes a chunked file and an unchunked one.
struct McapContents {
  int records[256] = {};  // indexed by opcode
  std::vector<std::uint64_t> log_times;
  std::vector<std::uint64_t> publish_times;
  bool walked_to_the_end = false;
};

void walkMcapRecords(const std::vector<std::uint8_t>& buffer, std::size_t begin, std::size_t end,
                     McapContents& contents) {
  std::size_t offset = begin;
  while (offset + 9 <= end) {
    const std::uint8_t opcode = buffer[offset];
    const std::uint64_t length = readLeU64(buffer, offset + 1);
    const std::size_t body = offset + 9;
    if (body + length > end) {
      return;
    }
    ++contents.records[opcode];
    if (opcode == 0x05) {
      contents.log_times.push_back(readLeU64(buffer, body + 6));
      contents.publish_times.push_back(readLeU64(buffer, body + 14));
    } else if (opcode == 0x06) {
      // Chunk: start, end, uncompressed_size, crc, compression, then the
      // records themselves behind their own length.
      const std::uint32_t compression = readLeU32(buffer, body + 28);
      const std::size_t records = body + 28 + 4 + compression + 8;
      const std::uint64_t records_length = readLeU64(buffer, body + 28 + 4 + compression);
      walkMcapRecords(buffer, records, records + static_cast<std::size_t>(records_length),
                      contents);
    }
    offset = body + static_cast<std::size_t>(length);
    if (opcode == 0x02) {
      contents.walked_to_the_end = true;
      return;
    }
  }
}

McapContents readMcap(const std::string& path) {
  const std::vector<std::uint8_t> file = readFile(path);
  McapContents contents;
  if (file.size() > 16) {
    walkMcapRecords(file, 8, file.size() - 8, contents);
  }
  return contents;
}

// The unchunked layout: every message is a record of its own in the data
// section, which is what makes a killed recording readable up to its last byte.
void testMcapWriter() {
  const std::string path = "rsf_test_output.mcap";
  rsf::McapWriter writer;
  std::string error;
  writer.setChunked(false);
  CHECK(writer.open(path, rsf::kMcapProfileRos2, "rsf_library test", error));
  CHECK(!writer.chunked());

  const std::uint16_t schema =
      writer.addSchema("std_msgs/msg/String", rsf::kMcapEncodingRos2Msg, "string data\n");
  CHECK(schema == 1);
  // The same definition registered twice stays one schema, which is what lets
  // the four state topics share theirs.
  CHECK(writer.addSchema("std_msgs/msg/String", rsf::kMcapEncodingRos2Msg, "string data\n") == 1);

  const std::uint16_t channel = writer.addChannel("/rsf/test", schema, rsf::kMcapEncodingCdr);
  CHECK(channel == 1);

  const std::uint8_t payload[4] = {1, 2, 3, 4};
  CHECK(writer.write(channel, 0, 1000, 1000, payload, sizeof(payload)));
  CHECK(writer.write(channel, 1, 2000, 2000, payload, sizeof(payload)));
  CHECK(!writer.write(99, 0, 3000, 3000, payload, sizeof(payload)));  // unknown channel
  CHECK(writer.messageCount() == 2);
  CHECK(writer.messageCountFor(channel) == 2);
  CHECK(writer.startTime() == 1000);
  CHECK(writer.endTime() == 2000);
  CHECK(writer.close());

  const std::vector<std::uint8_t> file = readFile(path);
  CHECK(file.size() > 16);

  // The file opens and closes with the MCAP magic.
  const std::uint8_t magic[8] = {0x89, 'M', 'C', 'A', 'P', '0', '\r', '\n'};
  CHECK(std::memcmp(file.data(), magic, sizeof(magic)) == 0);
  CHECK(std::memcmp(file.data() + file.size() - sizeof(magic), magic, sizeof(magic)) == 0);

  // Walk the records and count what the reader would find.
  int header_count = 0, schema_count = 0, channel_count = 0, message_count = 0;
  int data_end_count = 0, statistics_count = 0, footer_count = 0, summary_offsets = 0;
  std::size_t offset = sizeof(magic);
  bool walked_to_the_end = false;
  while (offset + 9 <= file.size() - sizeof(magic)) {
    const std::uint8_t opcode = file[offset];
    const std::uint64_t length = readLeU64(file, offset + 1);
    const std::size_t body = offset + 9;
    if (body + length > file.size()) {
      break;
    }
    switch (opcode) {
      case 0x01: ++header_count; break;
      case 0x02: ++footer_count; break;
      case 0x03: ++schema_count; break;
      case 0x04: ++channel_count; break;
      case 0x05: {
        ++message_count;
        // channel_id, sequence, log_time, publish_time, then the payload.
        CHECK(length == 2 + 4 + 8 + 8 + sizeof(payload));
        CHECK(file[body + 22] == 1 && file[body + 25] == 4);
        break;
      }
      case 0x0B: ++statistics_count; break;
      case 0x0E: ++summary_offsets; break;
      case 0x0F: ++data_end_count; break;
      default: break;
    }
    offset = body + static_cast<std::size_t>(length);
    if (opcode == 0x02) {
      walked_to_the_end = true;
      break;
    }
  }
  CHECK(walked_to_the_end);
  CHECK(header_count == 1);
  CHECK(message_count == 2);
  CHECK(data_end_count == 1);
  CHECK(statistics_count == 1);
  CHECK(footer_count == 1);
  // Schemas, channels and statistics, with no chunk index to point at.
  CHECK(summary_offsets == 3);
  CHECK(writer.chunkCount() == 0);
  // Schemas and channels appear once in the data section and once in the
  // summary, which is what makes the summary usable on its own.
  CHECK(schema_count == 2);
  CHECK(channel_count == 2);

  std::remove(path.c_str());
}

// The chunked layout: messages go into Chunk records, each followed by one
// MessageIndex per channel, and the summary gains a ChunkIndex for each. That
// index is what rosbag2 looks for when it reads in receive timestamp order,
// and what it warns about the absence of.
void testMcapWriterChunked() {
  const std::string path = "rsf_test_chunked.mcap";
  rsf::McapWriter writer;
  std::string error;
  // A chunk size small enough that a handful of messages fills several.
  writer.setChunked(true, 256);
  CHECK(writer.open(path, rsf::kMcapProfileRos2, "rsf_library test", error));
  CHECK(writer.chunked());

  const std::uint16_t schema =
      writer.addSchema("std_msgs/msg/String", rsf::kMcapEncodingRos2Msg, "string data\n");
  const std::uint16_t first = writer.addChannel("/rsf/one", schema, rsf::kMcapEncodingCdr);
  const std::uint16_t second = writer.addChannel("/rsf/two", schema, rsf::kMcapEncodingCdr);

  // 131 bytes per record against a 256 byte chunk, so a chunk fills every two
  // messages and an odd count leaves one buffered for close() to deal with.
  std::vector<std::uint8_t> payload(100, 0x7F);
  const int count = 21;
  for (int i = 0; i < count; ++i) {
    const std::uint64_t stamp = 1000 + static_cast<std::uint64_t>(i);
    const std::uint16_t channel = (i % 2 == 0) ? first : second;
    CHECK(writer.write(channel, static_cast<std::uint32_t>(i), stamp, stamp, payload.data(),
                       payload.size()));
  }
  CHECK(writer.messageCount() == 21);
  CHECK(writer.startTime() == 1000);
  CHECK(writer.endTime() == 1020);
  const std::uint64_t chunks = writer.chunkCount();
  CHECK(chunks > 1);  // the messages did not all land in one chunk
  CHECK(writer.close());
  // The message still buffered was flushed by close(), not dropped.
  CHECK(writer.chunkCount() == chunks + 1);

  const McapContents contents = readMcap(path);
  CHECK(contents.walked_to_the_end);
  CHECK(contents.records[0x01] == 1);  // Header
  CHECK(contents.records[0x02] == 1);  // Footer
  CHECK(contents.records[0x0F] == 1);  // DataEnd
  CHECK(contents.records[0x0B] == 1);  // Statistics

  // Every message is inside a chunk, and every chunk is indexed.
  CHECK(contents.log_times.size() == 21);
  CHECK(contents.records[0x06] == static_cast<int>(writer.chunkCount()));
  CHECK(contents.records[0x08] == static_cast<int>(writer.chunkCount()));
  // Both channels appear in a chunk, so no chunk holds fewer indexes than it
  // has channels, and none holds more than the two that exist.
  CHECK(contents.records[0x07] >= contents.records[0x06]);
  CHECK(contents.records[0x07] <= 2 * contents.records[0x06]);
  // Schemas and channels stay outside the chunks, once in the data section and
  // once in the summary, so a reader can resolve a channel before it decodes.
  CHECK(contents.records[0x03] == 2);
  CHECK(contents.records[0x04] == 4);
  // Schemas, channels, chunk indexes, statistics.
  CHECK(contents.records[0x0E] == 4);

  for (std::size_t i = 0; i < contents.log_times.size(); ++i) {
    CHECK(contents.log_times[i] == 1000 + i);
    CHECK(contents.publish_times[i] == 1000 + i);
  }

  std::remove(path.c_str());
}

// ******************** Recorder configuration ********************

void testRecorderConfigParsing() {
  const std::string text =
      "recorder:\n"
      "  output_dir: \"./records\"   # trailing comment\n"
      "  name: run_%Y\n"
      "  formats: [mcap]\n"
      "  ros_distro: humble\n"
      "  chunked: false\n"
      "  duration: 5m\n"
      "  max_size_mb: 10\n"
      "\n"
      "frames:\n"
      "  lidar: my_lidar\n"
      "\n"
      "defaults:\n"
      "  enabled: false\n"
      "\n"
      "data:\n"
      "  - type: IMU\n"
      "    max_rate: 50\n"
      "    max_messages: 100\n"
      "  - type: cloud\n"
      "    topic: /my/cloud\n"
      "    decimate: 2\n";

  rsf::RecorderConfig config;
  std::string error;
  CHECK(rsf::parseRecorderConfig(text, config, error));
  CHECK(error.empty());

  CHECK(config.output_dir == "./records");
  CHECK(config.name == "run_%Y");
  CHECK(config.mcap && !config.text);
  CHECK(config.distro == rsf::RosDistro::kHumble);
  CHECK(!config.chunked);
  CHECK_NEAR(config.duration, 300.0, 1e-9);
  CHECK(config.max_bytes == 10000000u);
  CHECK(config.frames.lidar == "my_lidar");

  // defaults switch everything off, and a listed type turns itself back on.
  CHECK(!config.rule(rsf::DataType::kFix).enabled);
  CHECK(config.rule(rsf::DataType::kImu).enabled);
  CHECK_NEAR(config.rule(rsf::DataType::kImu).max_rate, 50.0, 1e-9);
  CHECK(config.rule(rsf::DataType::kImu).max_messages == 100u);
  CHECK(config.rule(rsf::DataType::kHokuyoCloud2).enabled);
  CHECK(config.rule(rsf::DataType::kHokuyoCloud2).topic == "/my/cloud");
  CHECK(config.rule(rsf::DataType::kHokuyoCloud2).decimate == 2u);

  // A mistake is reported with the line it is on rather than ignored.
  rsf::RecorderConfig rejected;
  std::string reason;
  CHECK(!rsf::parseRecorderConfig("recorder:\n  bogus: 1\n", rejected, reason));
  CHECK(reason.find("line 2") != std::string::npos);
  CHECK(!rsf::parseRecorderConfig("data:\n  - type: NOPE\n", rejected, reason));
  CHECK(reason.find("NOPE") != std::string::npos);

  // The shipped default configuration has to parse, or --write-config would
  // hand out a broken file.
  // Indexed output is the default, so a bag is seekable unless asked otherwise.
  rsf::RecorderConfig untouched;
  CHECK(untouched.chunked);
  CHECK(rsf::parseRecorderConfig("recorder:\n  chunked: false\n", untouched, reason));
  CHECK(!untouched.chunked);
  CHECK(!rsf::parseRecorderConfig("recorder:\n  chunked: maybe\n", rejected, reason));
  CHECK(reason.find("true or false") != std::string::npos);

  rsf::RecorderConfig defaults;
  CHECK(rsf::parseRecorderConfig(rsf::defaultRecorderConfigText(), defaults, reason));

  rsf::DataType type = rsf::DataType::kFix;
  CHECK(rsf::parseDataType("switch_odom", type) && type == rsf::DataType::kSwitchOdom);
  CHECK(rsf::parseDataType("DIAGNOSTICS_ARRAY", type) && type == rsf::DataType::kDiagnosticsArray);
  CHECK(!rsf::parseDataType("nonsense", type));
}

// ******************** Recorder ********************

void testRecorderRules() {
  rsf::RecorderConfig config;
  config.output_dir = "rsf_test_records";
  config.name = "rules";
  config.text = true;
  config.mcap = true;
  for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
    config.rules[i].enabled = false;
  }
  rsf::RecordRule& imu = config.rule(rsf::DataType::kImu);
  imu.enabled = true;
  imu.decimate = 10;
  imu.max_messages = 5;

  rsf::Recorder recorder(config);
  std::string error;
  CHECK(recorder.open(error));
  CHECK(recorder.isOpen());

  rsf::Imu sample;
  sample.stamp.sec = 1774483200;
  sample.linear_acceleration.z = 9.81f;
  for (int i = 0; i < 200; ++i) {
    sample.stamp.nsec = static_cast<std::uint32_t>(i * 1000000);
    recorder.recordImu(sample);
  }

  // A disabled type is counted as seen but never written.
  rsf::PointCloud cloud;
  cloud.points.resize(1);
  recorder.recordPointCloud(cloud);

  const rsf::RecorderStats& stats = recorder.stats();
  CHECK(stats.recorded[static_cast<unsigned>(rsf::DataType::kImu)] == 5);
  CHECK(stats.seen[static_cast<unsigned>(rsf::DataType::kImu)] == 200);
  CHECK(stats.recorded[static_cast<unsigned>(rsf::DataType::kHokuyoCloud2)] == 0);
  CHECK(stats.seen[static_cast<unsigned>(rsf::DataType::kHokuyoCloud2)] == 1);
  // With the only enabled type finished, so is the recording.
  CHECK(recorder.finished());

  const std::string mcap_path = recorder.mcapPath();
  const std::string text_path = recorder.textPath();
  recorder.close();

  // The bag holds the five messages, and metadata.yaml describes them.
  const std::vector<std::uint8_t> bag = readFile(mcap_path);
  CHECK(bag.size() > 16);
  const std::vector<std::uint8_t> log = readFile(text_path);
  CHECK(!log.empty());
  CHECK(std::string(log.begin(), log.end()).find("IMU") != std::string::npos);

  const std::string metadata_path = recorder.directory() + "/metadata.yaml";
  const std::vector<std::uint8_t> metadata = readFile(metadata_path);
  const std::string metadata_text(metadata.begin(), metadata.end());
  CHECK(metadata_text.find("storage_identifier: mcap") != std::string::npos);
  CHECK(metadata_text.find("type: sensor_msgs/msg/Imu") != std::string::npos);
  CHECK(metadata_text.find("name: /rsf/imu") != std::string::npos);
  CHECK(metadata_text.find("message_count: 5") != std::string::npos);
  CHECK(metadata_text.find("ros_distro: jazzy") != std::string::npos);

  std::remove(mcap_path.c_str());
  std::remove(text_path.c_str());
  std::remove(metadata_path.c_str());
}

// rosbag2 plays a bag by its MCAP log_time and reads this writer's files in
// the order they were written, so the recorder has to stamp log_time with the
// arrival time rather than with what the sensor sent. The sensor's own clock
// will not do: the first messages after a connection carry a stale stamp, and
// one message stamped minutes before the run starts makes `ros2 bag play` wait
// out that whole gap - publishing nothing and ignoring Ctrl+C - before the rest
// of the bag appears.
void testRecorderLogTimesArePlayable() {
  rsf::RecorderConfig config;
  config.output_dir = "rsf_test_records";
  config.name = "log_times";
  config.text = false;
  config.mcap = true;
  for (unsigned i = rsf::kMinDataType; i <= rsf::kMaxDataType; ++i) {
    config.rules[i].enabled = false;
  }
  config.rule(rsf::DataType::kImu).enabled = true;

  rsf::Recorder recorder(config);
  std::string error;
  CHECK(recorder.open(error));

  // Stamps as a sensor sends them at the start of a run: one from ten minutes
  // ago, one that walks backwards, and one that has no time at all yet.
  const std::uint64_t stale = 1774483200ULL;
  const std::uint64_t stamps[4] = {stale, stale + 600, stale + 1, 0};
  rsf::Imu sample;
  sample.linear_acceleration.z = 9.81f;
  for (const std::uint64_t seconds : stamps) {
    sample.stamp.sec = static_cast<std::uint32_t>(seconds);
    sample.stamp.nsec = 0;
    recorder.recordImu(sample);
  }

  const std::string mcap_path = recorder.mcapPath();
  const std::string metadata_path = recorder.directory() + "/metadata.yaml";
  recorder.close();

  const McapContents contents = readMcap(mcap_path);
  const std::vector<std::uint64_t>& log_times = contents.log_times;
  const std::vector<std::uint64_t>& publish_times = contents.publish_times;
  CHECK(contents.walked_to_the_end);
  CHECK(log_times.size() == 4);

  // Written in arrival order, so a reader that walks the file walks the clock.
  for (std::size_t i = 1; i < log_times.size(); ++i) {
    CHECK(log_times[i] >= log_times[i - 1]);
  }

  // Every log time is the arrival time, whatever the sensor claimed. A minute
  // of slack keeps this from turning into a timing test.
  const std::uint64_t now = rsf::Timestamp::now().toNanoseconds();
  const std::uint64_t minute = 60ULL * rsf::Timestamp::kNanosPerSecond;
  for (const std::uint64_t log_time : log_times) {
    CHECK(log_time + minute > now && log_time < now + minute);
  }
  // The whole bag spans the run, not the ten minutes between the stamps.
  CHECK(log_times.back() - log_times.front() < minute);

  // The sensor stamp is not thrown away; it stays as publish_time, and a zero
  // stamp falls back to the arrival time so that nothing sits at the epoch.
  CHECK(publish_times[0] == stale * rsf::Timestamp::kNanosPerSecond);
  CHECK(publish_times[1] == (stale + 600) * rsf::Timestamp::kNanosPerSecond);
  CHECK(publish_times[2] == (stale + 1) * rsf::Timestamp::kNanosPerSecond);
  CHECK(publish_times[3] == log_times[3]);

  // metadata.yaml has to agree, or `ros2 bag play` waits on the stale time
  // before it opens the file at all.
  const std::vector<std::uint8_t> metadata = readFile(metadata_path);
  const std::string metadata_text(metadata.begin(), metadata.end());
  char expected[64];
  std::snprintf(expected, sizeof(expected), "nanoseconds_since_epoch: %llu",
                static_cast<unsigned long long>(log_times.front()));
  CHECK(metadata_text.find(expected) != std::string::npos);

  std::remove(mcap_path.c_str());
  std::remove(metadata_path.c_str());
}

void testRecorderAttachChainsCallbacks() {
  rsf::RecorderConfig config;
  config.output_dir = "rsf_test_records";
  config.name = "attach";
  config.text = false;
  config.mcap = true;

  rsf::Recorder recorder(config);
  std::string error;
  CHECK(recorder.open(error));

  int display_calls = 0;
  rsf::ClientCallbacks callbacks;
  callbacks.on_imu = [&display_calls](const rsf::Imu&) { ++display_calls; };
  recorder.attach(callbacks);

  rsf::Imu sample;
  sample.stamp.sec = 1774483200;
  callbacks.on_imu(sample);
  callbacks.on_imu(sample);

  // The callback that was already installed keeps running alongside the
  // recorder, which is what rsf_driver relies on.
  CHECK(display_calls == 2);
  CHECK(recorder.stats().recorded[static_cast<unsigned>(rsf::DataType::kImu)] == 2);

  const std::string mcap_path = recorder.mcapPath();
  recorder.close();
  std::remove(mcap_path.c_str());
  std::remove((recorder.directory() + "/metadata.yaml").c_str());
}
int main() {
  testCrc();
  testByteOrder();
  testHeaderRoundTrip();
  testOdometryDecode();
  testPointCloudDecode();
  testNavSatFixDecode();
  testGgaDecode();
  testRmcDecode();
  testZdaDecode();
  testImuDecode();
  testDiagnosticsDecode();
  testGnssNames();
  testStateStrings();
  testImuAxes();
  testByteWriter();
  testEncodeDecodeRoundTrip();
  testParserSingleFrame();
  testParserByteAtATime();
  testParserMultipleFramesAndDialectLatch();
  testParserResynchronises();
  testParserRejectsCorruptedPayload();
  testParserFixedLayoutMode();
  testParserTextFrame();
  testClientOverLoopback();

  testCdrWriter();
  testCdrNavSatFix();
  testCdrPointCloud();
  testRos2Registry();
  testMcapWriter();
  testMcapWriterChunked();
  testRecorderConfigParsing();
  testRecorderRules();
  testRecorderLogTimesArePlayable();
  testRecorderAttachChainsCallbacks();

  std::printf("%d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
