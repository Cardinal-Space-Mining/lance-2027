// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The multiScan136's "Compact" telegrams: a twelfth of a turn, or one reading of
// its IMU. Format: SICK's operating instructions 8027119, section 12.4.1.4.
//
// A telegram is checked as a whole before any of it is used: length, CRC, sizes,
// and that its beams point where scan.hpp says they do.

#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

#include <Eigen/Geometry>

#include "lidar/scan.hpp"


namespace lance::lidar::sick
{

using Bytes = std::span<const uint8_t>;

inline constexpr size_t SEGMENTS_PER_TURN = 12;
inline constexpr size_t SEGMENT_COLUMNS = NUM_COLUMNS / SEGMENTS_PER_TURN;
inline constexpr size_t SEGMENT_BEAMS = NUM_LAYERS * SEGMENT_COLUMNS;

/* A twelfth of a turn. All times are by the sensor's clock, which starts at 0
 * when it is switched on. */
struct Segment
{
    uint64_t telegram_counter{0};
    uint64_t turn{0};
    size_t index{0};  // in the turn, in the order they are fired
    uint64_t first_beam_us{0};
    uint64_t sent_us{0};

    // Layer * SEGMENT_COLUMNS + column. Distance 0: no return
    std::array<uint16_t, SEGMENT_BEAMS> range_mm{};
    std::array<uint16_t, SEGMENT_BEAMS> intensity{};
    std::array<uint8_t, SEGMENT_BEAMS> flags{};
};

struct ImuReading
{
    Eigen::Vector3f acceleration_mps2;
    Eigen::Vector3f turn_rate_radps;
    Eigen::Quaternionf orientation;
    uint64_t sensor_time_us{0};
};

bool isImuTelegram(Bytes telegram);

/* Return "" when fine, otherwise what is wrong with the telegram. */
std::string_view read(Bytes telegram, Segment& segment);
std::string_view read(Bytes telegram, ImuReading& reading);

}  // namespace lance::lidar::sick
