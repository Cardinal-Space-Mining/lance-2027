// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <lance_msgs/msg/lidar_scan.hpp>

#include "common/ros/convert.hpp"
#include "lidar/bench_scan.hpp"
#include "link/encoders.hpp"
#include "link/scan_codec/scan_codec.hpp"


namespace lance::link
{

using ImuMsg = sensor_msgs::msg::Imu;

namespace
{

template<typename Message>
Message sendOver(Encoding encoding, const Message& message)
{
    rclcpp::Serialization<Message> serialization;
    rclcpp::SerializedMessage bytes;
    serialization.serialize_message(&message, &bytes);

    const Bytes sent = pack({1, 2, 3, {{1, encode(encoding, bytes)}}});
    const std::optional<Frame> frame = unpack(sent.data(), sent.size());
    const rclcpp::SerializedMessage got =
        decode(encoding, frame->entries.at(0).payload);
    Message result;
    serialization.deserialize_message(&got, &result);
    return result;
}

}  // namespace


TEST(Link, AScanArrivesWithinItsPrecision)
{
    LidarScanMsg scan =
        toMsg(lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], {1.5, 2.5, 0.3}, 42));
    scan.range_mm[100] = 2501;
    scan.flags[100] = lidar::FLAG_REFLECTOR;
    scan.range_mm[101] = 0;
    scan.flags[102] = lidar::FLAG_GHOST;  // stays behind

    const LidarScanMsg got = sendOver(Encoding::Scan, scan);
    EXPECT_EQ(got.header.stamp, scan.header.stamp);
    EXPECT_EQ(got.flags[100], lidar::FLAG_REFLECTOR);
    EXPECT_EQ(got.range_mm[102], 0);
    scan.range_mm[102] = 0;

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        EXPECT_NEAR(got.range_mm[beam], scan.range_mm[beam], 1);
    }
}

// Real scans come from a network: nothing in them may crash mission control, and a
// robot with other tables must not draw nonsense.
TEST(Link, ADamagedScanIsRefusedOrStillAScan)
{
    const lidar::Scan scan =
        lidar::makeBenchScan(LANCE2, ALL_ARENAS[0], {1.5, 2.5, 0.3}, 42);
    const std::vector<uint8_t> good = encodeScan(scan);
    lidar::Scan got;
    ASSERT_TRUE(decodeScan(good.data(), good.size(), got));

    for (size_t i = 0; i < good.size(); i++)
    {
        std::vector<uint8_t> bad = good;
        bad[i] ^= 0x41;
        const bool is_taken = decodeScan(bad.data(), bad.size(), got);
        EXPECT_FALSE(is_taken && i < 6) << "byte " << i;
        EXPECT_FALSE(decodeScan(good.data(), i, got)) << "length " << i;
    }
}

TEST(Link, AnImuSampleArrivesWithinItsPrecision)
{
    ImuMsg imu;
    imu.orientation.w = 0.6;
    imu.orientation.y = -0.8;
    imu.linear_acceleration.z = 9.81;
    const ImuMsg got = sendOver(Encoding::Imu, imu);
    EXPECT_NEAR(got.orientation.y, -0.8, 1e-4);
    EXPECT_NEAR(got.linear_acceleration.z, 9.81, 1e-3);
}

// What comes over the radio is never trusted.
TEST(Link, BrokenFramesAreRefused)
{
    Bytes bytes = pack({1, 2, 3, {{1, Bytes(500, 7)}}});
    EXPECT_FALSE(unpack(bytes.data(), 0));
    for (size_t size = 1; size < bytes.size(); size++)
    {
        EXPECT_FALSE(unpack(bytes.data(), size));
    }

    bytes[0] = FRAME_VERSION + 1;
    EXPECT_FALSE(unpack(bytes.data(), bytes.size()));
}

}  // namespace lance::link
