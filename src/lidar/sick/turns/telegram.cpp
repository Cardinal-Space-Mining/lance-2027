// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/turns/telegram.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numbers>
#include <vector>


namespace lance::lidar::sick
{

namespace
{

constexpr uint32_t SCAN_TYPE = 1;
constexpr uint32_t SCAN_VERSION = 4;
constexpr uint32_t IMU_TYPE = 2;
constexpr uint32_t IMU_VERSION = 1;

constexpr size_t CRC_BYTES = 4;
constexpr size_t SCAN_HEADER_BYTES = 32;
constexpr size_t IMU_TELEGRAM_BYTES = 64;

// A module: its head, arrays with a value per line, its tail, then the beams
constexpr size_t MODULE_HEAD_BYTES = 32;
constexpr size_t MODULE_LINE_BYTES = 28;
constexpr size_t MODULE_TAIL_BYTES = 12;
constexpr uint32_t MAX_LINES = 16;
constexpr uint32_t MAX_BEAMS = 4096;
constexpr uint32_t MAX_ECHOES = 3;

constexpr uint8_t HAS_DISTANCE = 1;
constexpr uint8_t HAS_INTENSITY = 2;
constexpr uint8_t HAS_PROPERTIES = 1;
constexpr uint8_t HAS_AZIMUTH = 2;
constexpr uint8_t IS_REFLECTOR = 1;

// Ours are met to 0.2 mrad. Interlacing shifts a turn by 2.2
constexpr float DIRECTION_TOLERANCE_RAD = 0.001f;

template<typename T>
T load(const uint8_t* bytes)
{
    T value;
    std::memcpy(&value, bytes, sizeof(T));
    return value;
}

/* The usual CRC-32, as in zip. */
uint32_t crcOf(Bytes bytes)
{
    static const auto TABLE = []()
    {
        std::array<uint32_t, 256> table{};
        for (uint32_t i = 0; i < table.size(); i++)
        {
            uint32_t value = i;

            for (int bit = 0; bit < 8; bit++)
            {
                value = (value >> 1) ^ ((value & 1) ? 0xEDB88320u : 0u);
            }

            table[i] = value;
        }

        return table;
    }();

    uint32_t crc = 0xFFFFFFFFu;

    for (const uint8_t byte : bytes)
    {
        crc = (crc >> 8) ^ TABLE[(crc ^ byte) & 0xFF];
    }

    return ~crc;
}

uint32_t typeOf(Bytes telegram)
{
    constexpr uint32_t START = 0x02020202;
    return telegram.size() >= 8 && load<uint32_t>(telegram.data()) == START
               ? load<uint32_t>(telegram.data() + 4)
               : 0;
}

std::string_view checkFrame(Bytes telegram, uint32_t type, size_t min_bytes)
{
    if (telegram.size() < min_bytes)
    {
        return "too short";
    }
    if (typeOf(telegram) != type)
    {
        return "not the expected kind of telegram";
    }

    const size_t num_bytes = telegram.size() - CRC_BYTES;
    const uint32_t crc = load<uint32_t>(telegram.data() + num_bytes);
    return crc == crcOf(telegram.first(num_bytes)) ? "" : "damaged (CRC)";
}

/* Layers that share their timing. A line is one layer's part of it. */
struct Module
{
    const uint8_t* start;
    uint32_t num_lines;
    uint32_t num_beams;
    uint32_t num_echoes;
    float millimetres_per_count;
    uint32_t next_module_bytes;
    uint8_t echo_content;
    uint8_t beam_content;

    size_t echoBytes() const
    {
        return ((this->echo_content & HAS_DISTANCE) ? 2 : 0) +
               ((this->echo_content & HAS_INTENSITY) ? 2 : 0);
    }

    size_t beamBytes() const
    {
        return this->echoBytes() * this->num_echoes +
               ((this->beam_content & HAS_PROPERTIES) ? 1 : 0) +
               ((this->beam_content & HAS_AZIMUTH) ? 2 : 0);
    }

    size_t headBytes() const
    {
        return MODULE_HEAD_BYTES + this->num_lines * MODULE_LINE_BYTES +
               MODULE_TAIL_BYTES;
    }

    size_t bytes() const
    {
        return this->headBytes() +
               this->beamBytes() * this->num_lines * this->num_beams;
    }

    /* The arrays with a value per line, in their order. */
    uint64_t startTimeUs(size_t line) const
    {
        return load<uint64_t>(this->start + MODULE_HEAD_BYTES + line * 8);
    }
    float elevationRad(size_t line) const  // down is positive there
    {
        return -load<float>(
            this->start + MODULE_HEAD_BYTES + this->num_lines * 16 + line * 4);
    }
    float firstAzimuthRad(size_t line) const
    {
        return load<float>(
            this->start + MODULE_HEAD_BYTES + this->num_lines * 20 + line * 4);
    }
};

std::string_view readModule(Bytes bytes, size_t num_bytes, Module& module)
{
    if (num_bytes > bytes.size() || num_bytes < MODULE_HEAD_BYTES)
    {
        return "a module ends outside of it";
    }

    module.start = bytes.data();
    module.num_lines = load<uint32_t>(module.start + 20);
    module.num_beams = load<uint32_t>(module.start + 24);
    module.num_echoes = load<uint32_t>(module.start + 28);
    if (module.num_lines - 1 >= MAX_LINES ||
        module.num_beams - 1 >= MAX_BEAMS ||
        module.num_echoes - 1 >= MAX_ECHOES || module.headBytes() > num_bytes)
    {
        return "a module of impossible size";
    }

    const uint8_t* tail = module.start + module.headBytes() - MODULE_TAIL_BYTES;
    module.millimetres_per_count = load<float>(tail);
    module.next_module_bytes = load<uint32_t>(tail + 4);
    module.echo_content = tail[9];
    module.beam_content = tail[10];

    if (module.bytes() != num_bytes)
    {
        return "a module's size doesn't fit what is in it";
    }

    return module.echo_content & HAS_DISTANCE ? "" : "no distances";
}

/* Which of our layers a line is, or NUM_LAYERS if it is none of them. */
size_t layerOf(const Module& module, size_t line, size_t segment_index)
{
    constexpr float TURN_RAD = 2.f * std::numbers::pi_v<float>;
    const float segment_rad =
        static_cast<float>(segment_index) * TURN_RAD / SEGMENTS_PER_TURN;

    for (size_t layer = 0; layer < NUM_LAYERS; layer++)
    {
        const LayerDirection& ours = layerDirection(layer);
        const float azimuth_error_rad = std::remainder(
            module.firstAzimuthRad(line) - segment_rad - ours.first_azimuth_rad,
            TURN_RAD);

        if (std::abs(module.elevationRad(line) - ours.elevation_rad) <
                DIRECTION_TOLERANCE_RAD &&
            std::abs(azimuth_error_rad) < DIRECTION_TOLERANCE_RAD)
        {
            return layer;
        }
    }

    return NUM_LAYERS;
}

/* Copies one line's beams. The sensor is told to send only the last echo. */
void readLine(const Module& module, size_t line, size_t layer, Segment& segment)
{
    const uint8_t* beam =
        module.start + module.headBytes() + line * module.beamBytes();
    const size_t properties_at = module.echoBytes() * module.num_echoes;

    for (size_t column = 0; column < SEGMENT_COLUMNS; column++)
    {
        const size_t to = layer * SEGMENT_COLUMNS + column;
        const float range_mm = module.millimetres_per_count *
                               static_cast<float>(load<uint16_t>(beam));
        segment.range_mm[to] =
            static_cast<uint16_t>(std::clamp(range_mm + 0.5f, 0.f, 65535.f));

        if (module.echo_content & HAS_INTENSITY)
        {
            segment.intensity[to] = load<uint16_t>(beam + 2);
        }
        if ((module.beam_content & HAS_PROPERTIES) &&
            (beam[properties_at] & IS_REFLECTOR))
        {
            segment.flags[to] = FLAG_REFLECTOR;
        }

        beam += module.beamBytes() * module.num_lines;
    }
}

}  // namespace


bool isImuTelegram(Bytes telegram) { return typeOf(telegram) == IMU_TYPE; }

std::string_view read(Bytes telegram, Segment& segment)
{
    const std::string_view problem =
        checkFrame(telegram, SCAN_TYPE, SCAN_HEADER_BYTES + CRC_BYTES);
    if (!problem.empty())
    {
        return problem;
    }
    if (load<uint32_t>(telegram.data() + 24) != SCAN_VERSION)
    {
        return "another version of the format";
    }

    segment = Segment{};
    segment.telegram_counter = load<uint64_t>(telegram.data() + 8);
    segment.sent_us = load<uint64_t>(telegram.data() + 16);

    Bytes rest = telegram.subspan(SCAN_HEADER_BYTES);
    rest = rest.first(rest.size() - CRC_BYTES);
    size_t module_bytes = load<uint32_t>(telegram.data() + 28);
    uint32_t layers_seen = 0;

    while (module_bytes > 0)
    {
        Module module;
        const std::string_view problem = readModule(rest, module_bytes, module);
        if (!problem.empty())
        {
            return problem;
        }

        segment.index = load<uint64_t>(module.start);
        segment.turn = load<uint64_t>(module.start + 8);
        if (segment.index >= SEGMENTS_PER_TURN)
        {
            return "a segment outside of the turn";
        }

        // The two fine layers have eight times as many beams
        const size_t num_lines =
            module.num_beams == SEGMENT_COLUMNS ? module.num_lines : 0;
        for (size_t line = 0; line < num_lines; line++)
        {
            const size_t layer = layerOf(module, line, segment.index);
            if (layer == NUM_LAYERS)
            {
                return "beams that point elsewhere: who changed its settings?";
            }

            readLine(module, line, layer, segment);
            layers_seen |= 1u << layer;

            if (layer == 0)
            {
                segment.first_beam_us = module.startTimeUs(line);
            }
        }

        rest = rest.subspan(module_bytes);
        module_bytes = module.next_module_bytes;
    }

    if (!rest.empty())
    {
        return "more in it than its modules";
    }

    return layers_seen == (1u << NUM_LAYERS) - 1
               ? ""
               : "layers are missing: who changed its settings?";
}

std::string_view read(Bytes telegram, ImuReading& reading)
{
    const std::string_view problem =
        checkFrame(telegram, IMU_TYPE, IMU_TELEGRAM_BYTES);
    if (!problem.empty())
    {
        return problem;
    }
    if (telegram.size() != IMU_TELEGRAM_BYTES ||
        load<uint32_t>(telegram.data() + 8) != IMU_VERSION)
    {
        return "another version of the format";
    }

    const auto value = [telegram](size_t i)
    { return load<float>(telegram.data() + 12 + i * 4); };
    reading.acceleration_mps2 = {value(0), value(1), value(2)};
    reading.turn_rate_radps = {value(3), value(4), value(5)};
    reading.orientation = {value(6), value(7), value(8), value(9)};
    reading.sensor_time_us = load<uint64_t>(telegram.data() + 52);
    return "";
}

}  // namespace lance::lidar::sick
