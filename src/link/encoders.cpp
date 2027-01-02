// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "link/encoders.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <rclcpp/serialization.hpp>

#include "common/log.hpp"
#include "common/ros/convert.hpp"
#include "link/scan_codec/scan_codec.hpp"


namespace lance::link
{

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

Bytes encodeScanMsg(const LidarScanMsg& msg)
{
    Bytes bytes(sizeof(Stamp));
    std::memcpy(bytes.data(), &msg.header.stamp, sizeof(Stamp));
    const Bytes scan = encodeScan(fromMsg(msg));
    bytes.insert(bytes.end(), scan.begin(), scan.end());
    return bytes;
}

LidarScanMsg decodeScanMsg(const Bytes& bytes)
{
    lidar::Scan scan;

    if (bytes.size() < sizeof(Stamp) || !decodeScan(
                                            bytes.data() + sizeof(Stamp),
                                            bytes.size() - sizeof(Stamp),
                                            scan))
    {
        LOG_WARN_EVERY(
            5.,
            "link",
            "a scan that can't be read: do both sides run the same version?");
        scan = {};
    }

    LidarScanMsg msg = toMsg(scan);
    std::memcpy(
        &msg.header.stamp,
        bytes.data(),
        std::min(bytes.size(), sizeof(Stamp)));
    return msg;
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

/* Blocked, unknown, rough or easy, and why. Mission control has heights of its
 * own. Finer costs are mostly noise, and take half of the bytes. */
TerrainGridMsg forTheJudges(TerrainGridMsg grid)
{
    constexpr uint8_t ROUGH = 0x80;
    constexpr uint8_t STEPS =
        TerrainGridMsg::KIND_STEP_UP | TerrainGridMsg::KIND_STEP_DOWN;

    std::ranges::fill(grid.height_mm, TerrainGridMsg::HEIGHT_UNKNOWN);
    std::ranges::fill(grid.num_hits, 0);

    for (uint8_t& cost : grid.cost)
    {
        cost = cost >= 254 ? cost : static_cast<uint8_t>(cost & ROUGH);
    }

    for (uint8_t& kind : grid.kind)
    {
        kind &= static_cast<uint8_t>(~STEPS);
    }

    return grid;
}

}  // namespace


Bytes encode(Encoding encoding, const rclcpp::SerializedMessage& message)
{
    switch (encoding)
    {
        case Encoding::Scan:
            return encodeScanMsg(read<LidarScanMsg>(message));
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
            return write(decodeScanMsg(bytes));
        case Encoding::Imu:
            return write(decodeImu(bytes));
        default:
            return fromBytes(bytes.data(), bytes.size());
    }
}

}  // namespace lance::link
