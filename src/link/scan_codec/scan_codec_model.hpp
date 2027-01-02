// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What is sent of a scan, and which table of probabilities each piece has. The
// encoder, the decoder and the trainer all go through here: if they saw
// different things, nothing would decode.
//
// Beams go layer by layer from the lowest, and in a layer by column. The decoder
// knows everything before the beam X that it is at:
//
//     this layer         L   X
//     the layer below    UL  U  UR      the whole layer is known
//
// Each layer begins at another azimuth, so U isn't the same column, but the one
// that points closest to X: SHIFTS further.
//
// Anything changed here? Train new tables, and count FORMAT up.

#pragma once

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <numbers>

#include "lidar/scan.hpp"


namespace lance::link::scan_model
{

using lidar::NUM_BEAMS;
using lidar::NUM_COLUMNS;
using lidar::NUM_LAYERS;

// --- Distances ---------------------------------------------------------------

constexpr uint32_t STEP_MM = 2;
constexpr uint32_t MOST_STEPS = 16384;  // 15 bits
constexpr uint32_t BITS_OF_STEPS = 15;
constexpr uint32_t MOST_MM = 32767;

/* 0 stays "no return". An odd number of mm lies between two steps, and goes to the
 * even one of them: always up would make every distance 0.5 mm too long. */
constexpr uint16_t toSteps(uint32_t range_mm)
{
    static_assert(STEP_MM == 2);

    const uint32_t whole = range_mm / STEP_MM;
    const uint32_t is_between_and_odd = range_mm & whole & 1u;
    const uint32_t steps = whole + is_between_and_odd + (range_mm == 1);
    return static_cast<uint16_t>(range_mm > MOST_MM ? 0 : steps);
}

constexpr uint16_t toMm(uint32_t steps)
{
    return static_cast<uint16_t>(std::min(steps * STEP_MM, MOST_MM));
}


// --- Errors ------------------------------------------------------------------
// The error of a prediction is folded to 0, -1, +1, -2, +2 ... = 0, 1, 2, 3, 4.
// Sent are how many bits that has (from a table), and the bits below the first
// (as they are: they are noise).

constexpr uint32_t fold(int32_t error)
{
    return error >= 0 ? static_cast<uint32_t>(error) * 2
                      : static_cast<uint32_t>(-error) * 2 - 1;
}

constexpr int32_t unfold(uint32_t folded)
{
    return folded % 2 == 1 ? -static_cast<int32_t>((folded + 1) / 2)
                           : static_cast<int32_t>(folded / 2);
}

constexpr uint32_t sizeOf(uint32_t folded)
{
    return static_cast<uint32_t>(std::bit_width(folded));
}


// --- Tables ------------------------------------------------------------------
// A row has the share of each symbol, in 4096ths, all at least 1.

constexpr uint32_t SHARE_BITS = 12;
constexpr uint32_t ALL_SHARES = 1u << SHARE_BITS;

constexpr size_t NUM_RETURN_CASES = 16;    // which of four beams have returns
constexpr size_t NUM_REFLECTOR_CASES = 9;  // L and U: none, normal, reflector
constexpr size_t NUM_ROUGHNESS = 15;       // 0: unknown, then log2
constexpr size_t NUM_DISTANCES = 15;       // log2
constexpr size_t NUM_ERROR_CASES = NUM_ROUGHNESS * NUM_DISTANCES * 2;
constexpr size_t NUM_ERROR_SIZES = BITS_OF_STEPS + 1;

using YesNoShares = std::array<uint16_t, 2>;
using SizeShares = std::array<uint16_t, NUM_ERROR_SIZES>;


// --- What is known about a beam ----------------------------------------------

/* The scan as the decoder has it: steps of distance, and reflectors. */
struct Known
{
    std::array<uint16_t, NUM_BEAMS> steps{};
    std::array<uint8_t, NUM_BEAMS> is_reflector{};
    uint16_t last{0};  // the last beam with a return
};

struct Expectation
{
    uint32_t steps;  // 0: nothing to go by, at the scan's first return
    size_t return_case;
    size_t reflector_case;
    size_t error_case;
};

/* How many columns further the layer below points to the same side. */
inline std::array<size_t, NUM_LAYERS> computeShifts()
{
    constexpr double TURN_RAD = 2. * std::numbers::pi;
    std::array<size_t, NUM_LAYERS> shifts{};

    for (size_t layer = 1; layer < NUM_LAYERS; layer++)
    {
        const double apart_rad = std::remainder(
            lidar::layerDirection(layer).first_azimuth_rad -
                lidar::layerDirection(layer - 1).first_azimuth_rad,
            TURN_RAD);
        const long columns =
            std::lround(apart_rad / TURN_RAD * double{NUM_COLUMNS});
        shifts[layer] =
            static_cast<size_t>(columns + long{NUM_COLUMNS}) % NUM_COLUMNS;
    }

    return shifts;
}

inline const std::array<size_t, NUM_LAYERS> SHIFTS = computeShifts();

/* Which column further round, for columns up to a turn too far. */
inline size_t within(size_t column)
{
    return column < NUM_COLUMNS ? column : column - NUM_COLUMNS;
}

inline uint32_t floorLog2(uint32_t value)
{
    return static_cast<uint32_t>(std::bit_width(value)) - 1;
}

/* Only looks at beams before this one. */
inline Expectation expect(const Known& known, size_t layer, size_t column)
{
    const size_t beam = layer * NUM_COLUMNS + column;
    const auto at = [](const auto& values, bool is_known, size_t i)
    { return is_known ? uint32_t{values[i]} : 0u; };

    const bool has_left = column > 0;
    const bool has_below = layer > 0;
    const size_t row = has_below ? (layer - 1) * NUM_COLUMNS : 0;
    const size_t u = within(column + SHIFTS[layer]);
    const size_t ul = within(u + NUM_COLUMNS - 1);
    const size_t ur = within(u + 1);

    const uint32_t L = at(known.steps, has_left, beam - 1);
    const uint32_t U = at(known.steps, has_below, row + u);
    const uint32_t UL = at(known.steps, has_below && has_left, row + ul);
    const uint32_t UR =
        at(known.steps, has_below && column + 1 < NUM_COLUMNS, row + ur);
    const uint32_t L_reflects = at(known.is_reflector, has_left, beam - 1);
    const uint32_t U_reflects = at(known.is_reflector, has_below, row + u);

    Expectation expected{};
    expected.return_case =
        (L > 0) + (U > 0) * 2 + (UR > 0) * 4 + (known.last > 0) * 8;
    expected.reflector_case =
        (L ? 1 + L_reflects : 0) * 3 + (U ? 1 + U_reflects : 0);

    // The plane through L, U and UL, unless there is an edge between them: then
    // the nearer or farther of both (the predictor of JPEG-LS)
    const bool has_all = L && U && UL;
    const uint32_t farther = std::max(L, U);
    const uint32_t nearer = std::min(L, U);

    if (has_all)
    {
        expected.steps = UL >= farther  ? nearer
                         : UL <= nearer ? farther
                                        : L + U - UL;
    }
    else
    {
        expected.steps = L ? L : U ? U : known.last;
    }

    const auto apart = [](uint32_t a, uint32_t b)
    { return a > b ? a - b : b - a; };
    size_t roughness = 0;

    if (L && U)
    {
        const uint32_t gradient =
            has_all ? apart(L, UL) + apart(U, UL) : apart(L, U);
        roughness =
            std::min<size_t>(1 + floorLog2(gradient + 1), NUM_ROUGHNESS - 1);
    }

    const size_t distance =
        expected.steps
            ? std::min<size_t>(floorLog2(expected.steps), NUM_DISTANCES - 1)
            : 0;
    expected.error_case =
        (roughness * NUM_DISTANCES + distance) * 2 + (has_all ? 1 : 0);
    return expected;
}

inline Known toKnown(const lidar::Scan& scan)
{
    Known known;

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        const uint16_t steps =
            scan.isSolid(beam) ? toSteps(scan.range_mm[beam]) : 0;
        known.steps[beam] = steps;
        known.is_reflector[beam] =
            steps > 0 && (scan.flags[beam] & lidar::FLAG_REFLECTOR);
    }

    return known;
}

/* One beam, and moves known.last on. */
template<typename Listener>
inline void
    describeBeam(Known& known, size_t layer, size_t column, Listener& listener)
{
    const size_t beam = layer * NUM_COLUMNS + column;
    const uint16_t steps = known.steps[beam];
    const Expectation expected = expect(known, layer, column);

    listener.hasReturn(expected.return_case, steps > 0);
    if (steps == 0)
    {
        return;
    }

    listener.isReflector(expected.reflector_case, known.is_reflector[beam]);

    if (expected.steps == 0)
    {
        listener.looseBits(steps, BITS_OF_STEPS);
    }
    else
    {
        const uint32_t error =
            fold(int32_t{steps} - static_cast<int32_t>(expected.steps));
        const uint32_t size = sizeOf(error);
        listener.errorSize(expected.error_case, size);
        if (size > 1)
        {
            listener.looseBits(error - (1u << (size - 1)), size - 1);
        }
    }

    known.last = steps;
}

/* Everything that is sent of a scan, in its order. The encoder writes it down,
 * the trainer counts it. */
template<typename Listener>
void describe(const lidar::Scan& scan, Listener& listener)
{
    Known known = toKnown(scan);

    for (size_t layer = 0; layer < NUM_LAYERS; layer++)
    {
        for (size_t column = 0; column < NUM_COLUMNS; column++)
        {
            describeBeam(known, layer, column, listener);
        }
    }
}

}  // namespace lance::link::scan_model
