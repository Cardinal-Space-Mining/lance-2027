// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "lidar/sick/turns/turn_assembler.hpp"

#include <algorithm>


namespace lance::lidar::sick
{

namespace
{

constexpr uint32_t ALL_SEGMENTS = (1u << SEGMENTS_PER_TURN) - 1;
constexpr int64_t SEGMENT_TIME_NS =
    static_cast<int64_t>(TURN_TIME_S * 1e9) / SEGMENTS_PER_TURN;

}  // namespace


std::optional<Scan> TurnAssembler::add(
    const Segment& segment,
    int64_t host_minus_sensor_ns)
{
    // Turns and telegrams count from 0 again after the sensor was off
    if (this->turn && segment.turn + 2 < *this->turn)
    {
        this->reset();
    }

    this->countTelegram(segment.telegram_counter);

    const uint32_t segment_bit = 1u << segment.index;
    const bool is_new_turn = !this->turn || segment.turn > *this->turn;
    std::optional<Scan> ended;

    if (is_new_turn)
    {
        ended = this->leaveTurn(segment.turn);
        this->beginTurn(segment, host_minus_sensor_ns);
    }
    else if (
        segment.turn < *this->turn || !this->is_open ||
        (this->segments_seen & segment_bit))
    {
        return std::nullopt;  // the network delivered it late, or twice
    }

    this->copyIn(segment);
    this->segments_seen |= segment_bit;

    if (this->segments_seen == ALL_SEGMENTS)
    {
        this->is_open = false;
        this->so_far.turns++;
        return this->scan;
    }

    return ended;
}

void TurnAssembler::reset()
{
    this->telegram_counter.reset();
    this->turn.reset();
    this->is_open = false;
}

void TurnAssembler::countTelegram(uint64_t counter)
{
    if (this->telegram_counter && counter > *this->telegram_counter)
    {
        this->so_far.lost_telegrams += counter - *this->telegram_counter - 1;
    }

    this->telegram_counter =
        std::max(counter, this->telegram_counter.value_or(0));
}

/* What there is of the current turn, unless the stream was interrupted: then
 * it is old by now. Nor the turn that we came into the middle of. */
std::optional<Scan> TurnAssembler::leaveTurn(uint64_t next_turn)
{
    if (!this->turn)
    {
        return std::nullopt;
    }

    const uint64_t num_missed = next_turn - *this->turn - 1;
    this->so_far.missed_turns += num_missed;

    if (!this->is_open || this->is_joined_midway || num_missed > 0)
    {
        return std::nullopt;
    }

    this->so_far.turns++;
    this->so_far.incomplete_turns++;
    return this->scan;
}

void TurnAssembler::beginTurn(
    const Segment& segment,
    int64_t host_minus_sensor_ns)
{
    this->is_joined_midway = !this->turn && segment.index > 0;
    this->turn = segment.turn;
    this->is_open = true;
    this->segments_seen = 0;

    this->scan = Scan{};
    this->scan.stamp_ns = static_cast<int64_t>(segment.first_beam_us) * 1000 +
                          host_minus_sensor_ns -
                          static_cast<int64_t>(segment.index) * SEGMENT_TIME_NS;
}

void TurnAssembler::copyIn(const Segment& segment)
{
    const auto copy = [&segment](const auto& from, auto& to)
    {
        for (size_t layer = 0; layer < NUM_LAYERS; layer++)
        {
            std::copy_n(
                from.begin() + layer * SEGMENT_COLUMNS,
                SEGMENT_COLUMNS,
                to.begin() + layer * NUM_COLUMNS +
                    segment.index * SEGMENT_COLUMNS);
        }
    };

    copy(segment.range_mm, this->scan.range_mm);
    copy(segment.intensity, this->scan.intensity);
    copy(segment.flags, this->scan.flags);
}

}  // namespace lance::lidar::sick
