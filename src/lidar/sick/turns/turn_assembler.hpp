// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Puts a turn of the sensor together from its twelve telegrams.
//
// A turn is done with its last segment. If telegrams are lost, it is done when
// the next one begins, and the missing columns have no returns.

#pragma once

#include <cstdint>
#include <optional>

#include "lidar/scan.hpp"
#include "lidar/sick/turns/telegram.hpp"


namespace lance::lidar::sick
{

class TurnAssembler
{
public:
    struct Counts
    {
        uint64_t turns{0};
        uint64_t incomplete_turns{0};
        uint64_t missed_turns{0};
        uint64_t lost_telegrams{0};
    };

public:
    /* Adds a segment and returns the turn that it ends, if it ends one.
     * `host_minus_sensor_ns` takes the sensor's times to ours. */
    std::optional<Scan> add(
        const Segment& segment,
        int64_t host_minus_sensor_ns);

    /* For when the sensor starts again. The counts go on. */
    void reset();

    const Counts& counts() const { return this->so_far; }

protected:
    void countTelegram(uint64_t counter);
    std::optional<Scan> leaveTurn(uint64_t next_turn);
    void beginTurn(const Segment& segment, int64_t host_minus_sensor_ns);
    void copyIn(const Segment& segment);

protected:
    Counts so_far;
    std::optional<uint64_t> telegram_counter;

    std::optional<uint64_t> turn;  // the newest that was begun
    bool is_open{false};           // and not yet returned
    bool is_joined_midway{false};
    uint32_t segments_seen{0};
    Scan scan;
};

}  // namespace lance::lidar::sick
