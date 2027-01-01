// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "link/encoders.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <rclcpp/serialization.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <lance_msgs/msg/lidar_scan.hpp>
#include <lance_msgs/msg/terrain_grid.hpp>

#include "lidar/scan.hpp"


namespace lance::link
{

using LidarScanMsg = lance_msgs::msg::LidarScan;
using TerrainGridMsg = lance_msgs::msg::TerrainGrid;
using ImuMsg = sensor_msgs::msg::Imu;

namespace
{

using Stamp = builtin_interfaces::msg::Time;

template<typename Message>
Message read(const rclcpp::SerializedMessage& bytes)
{
    Message message;
    rclcpp::Serialization<Message>{}.deserialize_message(&bytes, &message);
    return message;
}

template<typename Message>
rclcpp::SerializedMessage write(const Message& message)
{
    rclcpp::SerializedMessage bytes;
    rclcpp::Serialization<Message>{}.serialize_message(&message, &bytes);
    return bytes;
}

Bytes toBytes(const rclcpp::SerializedMessage& message)
{
    const rcl_serialized_message_t& raw = message.get_rcl_serialized_message();
    return {raw.buffer, raw.buffer + raw.buffer_length};
}

rclcpp::SerializedMessage fromBytes(const uint8_t* data, size_t size)
{
    rclcpp::SerializedMessage message{size};
    rcl_serialized_message_t& raw = message.get_rcl_serialized_message();
    std::memcpy(raw.buffer, data, size);
    raw.buffer_length = size;
    return message;
}


// --- LiDAR scan --------------------------------------------------------------
// PLACEHOLDER. TO PORT: ms136_codec from lance-2026's net-adapter, which needs
// 3.3 to 3.5 kB a scan and is right to 1 mm. This one needs about 3.6 kB on
// KSC's recordings and is right to 2 mm only.
// Here: 4 mm steps, each distance as the difference to its neighbour's, low
// and high bytes apart so that zstd finds something to do.

constexpr int SCAN_STEP_MM = 4;

Bytes encodeScan(const LidarScanMsg& scan)
{
    Bytes bytes(sizeof(Stamp) + 3 * lidar::NUM_BEAMS);
    std::memcpy(bytes.data(), &scan.header.stamp, sizeof(Stamp));
    uint8_t* low = bytes.data() + sizeof(Stamp);
    uint8_t* high = low + lidar::NUM_BEAMS;
    uint8_t* flags = high + lidar::NUM_BEAMS;
    int last = 0;

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        const int step =
            (scan.range_mm[beam] + SCAN_STEP_MM / 2) / SCAN_STEP_MM;
        const int difference = step - last;
        const auto folded = static_cast<uint16_t>(
            difference >= 0 ? 2 * difference : -2 * difference - 1);
        low[beam] = static_cast<uint8_t>(folded & 0xff);
        high[beam] = static_cast<uint8_t>(folded >> 8);
        flags[beam] = scan.flags[beam];
        last = step;
    }

    return bytes;
}

LidarScanMsg decodeScan(const Bytes& bytes)
{
    LidarScanMsg scan;

    if (bytes.size() != sizeof(Stamp) + 3 * lidar::NUM_BEAMS)
    {
        return scan;
    }

    std::memcpy(&scan.header.stamp, bytes.data(), sizeof(Stamp));
    scan.header.frame_id = "lidar_link";
    const uint8_t* low = bytes.data() + sizeof(Stamp);
    const uint8_t* high = low + lidar::NUM_BEAMS;
    const uint8_t* flags = high + lidar::NUM_BEAMS;
    int step = 0;

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        const int folded = low[beam] | (high[beam] << 8);
        step += (folded & 1) ? -(folded + 1) / 2 : folded / 2;
        scan.range_mm[beam] = static_cast<uint16_t>(step * SCAN_STEP_MM);
        scan.flags[beam] = flags[beam];
    }

    return scan;
}


// --- IMU ---------------------------------------------------------------------

constexpr double TURN_SCALE = 32767.;
constexpr double ACCELERATION_SCALE = 1000.;  // mm/s^2, up to 3.3 g

struct SmallImu
{
    int32_t sec;
    uint32_t nanosec;
    int16_t turn[4];
    int16_t acceleration[3];
};

Bytes encodeImu(const ImuMsg& imu)
{
    const auto shrink = [](double value, double scale)
    {
        return static_cast<int16_t>(
            std::lround(std::clamp(value * scale, -32767., 32767.)));
    };
    const SmallImu small{
        imu.header.stamp.sec,
        imu.header.stamp.nanosec,
        {shrink(imu.orientation.w, TURN_SCALE),
                               shrink(imu.orientation.x, TURN_SCALE),
                               shrink(imu.orientation.y, TURN_SCALE),
                               shrink(imu.orientation.z, TURN_SCALE)},
        {shrink(imu.linear_acceleration.x, ACCELERATION_SCALE),
                               shrink(imu.linear_acceleration.y, ACCELERATION_SCALE),
                               shrink(imu.linear_acceleration.z, ACCELERATION_SCALE)}
    };
    Bytes bytes(sizeof(SmallImu));
    std::memcpy(bytes.data(), &small, sizeof(SmallImu));
    return bytes;
}

ImuMsg decodeImu(const Bytes& bytes)
{
    ImuMsg imu;

    if (bytes.size() != sizeof(SmallImu))
    {
        return imu;
    }

    SmallImu small{};
    std::memcpy(&small, bytes.data(), sizeof(SmallImu));
    imu.header.stamp.sec = small.sec;
    imu.header.stamp.nanosec = small.nanosec;
    imu.header.frame_id = "lidar_link";
    imu.orientation.w = small.turn[0] / TURN_SCALE;
    imu.orientation.x = small.turn[1] / TURN_SCALE;
    imu.orientation.y = small.turn[2] / TURN_SCALE;
    imu.orientation.z = small.turn[3] / TURN_SCALE;
    imu.linear_acceleration.x = small.acceleration[0] / ACCELERATION_SCALE;
    imu.linear_acceleration.y = small.acceleration[1] / ACCELERATION_SCALE;
    imu.linear_acceleration.z = small.acceleration[2] / ACCELERATION_SCALE;
    imu.angular_velocity_covariance[0] = -1.;  // not sent
    return imu;
}


// --- Terrain -----------------------------------------------------------------

TerrainGridMsg forTheJudges(TerrainGridMsg grid)
{
    std::fill(
        grid.height_mm.begin(),
        grid.height_mm.end(),
        TerrainGridMsg::HEIGHT_UNKNOWN);

    for (uint8_t& cost : grid.cost)
    {
        cost = cost >= 254 ? cost : static_cast<uint8_t>(cost & 0xe0);
    }

    return grid;
}

}  // namespace


Bytes encode(Encoding encoding, const rclcpp::SerializedMessage& message)
{
    switch (encoding)
    {
        case Encoding::Scan:
            return encodeScan(read<LidarScanMsg>(message));
        case Encoding::Imu:
            return encodeImu(read<ImuMsg>(message));
        case Encoding::Terrain:
            return toBytes(write(forTheJudges(read<TerrainGridMsg>(message))));
        default:
            return toBytes(message);
    }
}

rclcpp::SerializedMessage decode(Encoding encoding, const Bytes& bytes)
{
    switch (encoding)
    {
        case Encoding::Scan:
            return write(decodeScan(bytes));
        case Encoding::Imu:
            return write(decodeImu(bytes));
        default:
            return fromBytes(bytes.data(), bytes.size());
    }
}

}  // namespace lance::link
