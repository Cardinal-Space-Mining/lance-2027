// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What goes over the radio: one frame per 50 ms and direction, with everything
// that is due. Small messages ride along with the LiDAR scan, because every
// packet of their own would cost 60 bytes and more of headers: at today's 340
// messages a second that alone is about 0.2 Mbps, or 5 points.

#pragma once

#include <cstdint>
#include <optional>
#include <vector>


namespace lance::link
{

using Bytes = std::vector<uint8_t>;

struct Entry
{
    uint8_t channel{0};
    Bytes payload;
};

struct Frame
{
    uint32_t sequence{0};
    int64_t sent_ns{0};  // the sender's clock
    int64_t echo_ns{0};  // newest sent_ns of the other side, for the delay
    std::vector<Entry> entries;
};

/* Both ends have to be the same version: a frame of another one is refused. */
inline constexpr uint8_t FRAME_VERSION = 1;

Bytes pack(const Frame& frame);
std::optional<Frame> unpack(const uint8_t* data, size_t size);

/* How much of a packed frame is due to each of its entries. It is compressed as a
 * whole, so they share it by what each would need alone: a scan is dense already,
 * and a grid shrinks to a tenth. */
std::vector<double> sharesOf(const Frame& frame);

}  // namespace lance::link
