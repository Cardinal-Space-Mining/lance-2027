// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "link/scan_codec/scan_codec.hpp"

#include <algorithm>
#include <array>

#include "link/scan_codec/scan_codec_model.hpp"
#include "link/scan_codec/scan_codec_tables.hpp"


namespace lance::link
{

using namespace scan_model;

namespace
{

// Bytes: FORMAT, STEP_MM, TABLES_VERSION (2), length of the coded part (2), the
// coded part, then the loose bits. Numbers begin with their low byte.
constexpr uint8_t FORMAT = 1;
constexpr size_t HEADER_BYTES = 6;


// --- Tables ------------------------------------------------------------------

/* Where each symbol's shares begin, and after the last one, ALL_SHARES. */
template<size_t N>
using Begins = std::array<uint16_t, N + 1>;

template<size_t ROWS, size_t N>
constexpr std::array<Begins<N>, ROWS> beginsOf(
    const std::array<std::array<uint16_t, N>, ROWS>& shares)
{
    std::array<Begins<N>, ROWS> begins{};
    for (size_t row = 0; row < ROWS; row++)
    {
        for (size_t symbol = 0; symbol < N; symbol++)
        {
            begins[row][symbol + 1] = static_cast<uint16_t>(
                begins[row][symbol] + shares[row][symbol]);
        }
    }

    return begins;
}

/* A symbol without a share couldn't be sent, and a row that doesn't add up
 * couldn't be read. */
template<size_t ROWS, size_t N>
constexpr bool isUsable(const std::array<std::array<uint16_t, N>, ROWS>& shares)
{
    return std::ranges::all_of(
        shares,
        [](const auto& row)
        {
            uint32_t sum = 0;

            for (const uint16_t share : row)
            {
                sum += share > 0 ? share : 2 * ALL_SHARES;
            }

            return sum == ALL_SHARES;
        });
}

static_assert(isUsable(RETURN_SHARES));
static_assert(isUsable(REFLECTOR_SHARES));
static_assert(isUsable(ERROR_SIZE_SHARES));

constexpr auto RETURN_BEGINS = beginsOf(RETURN_SHARES);
constexpr auto REFLECTOR_BEGINS = beginsOf(REFLECTOR_SHARES);
constexpr auto ERROR_SIZE_BEGINS = beginsOf(ERROR_SIZE_SHARES);


// --- Entropy coder -----------------------------------------------------------
// rANS (J. Duda 2009) in its usual form with bytes, as in F. Giesen's public
// rans_byte.h. All symbols go into one number x. A symbol with the share f / M and
// the begin c makes it
//
//     x' = (x / f) * M + x % f + c        so it grows by log2(M / f) bits
//
// and from x' both the symbol and x can be read back. x stays between 2^23 and
// 2^31 by moving bytes out and in. The last symbol in is the first one out, so
// the encoder collects them and works from the end.

constexpr uint32_t LEAST_X = 1u << 23;

class SymbolWriter
{
public:
    template<size_t SIZE>
    void add(const std::array<uint16_t, SIZE>& begins, uint32_t symbol)
    {
        this->symbols[this->num_symbols++] = {
            begins[symbol],
            static_cast<uint16_t>(begins[symbol + 1] - begins[symbol])};
    }

    /* Appends them to the bytes. */
    void finish(std::vector<uint8_t>& bytes) const
    {
        // A symbol takes two bytes at most, and x four at the end
        std::array<uint8_t, 2 * MOST_SYMBOLS + 4> buffer;
        uint8_t* first = buffer.data() + buffer.size();
        uint32_t x = LEAST_X;

        for (size_t i = this->num_symbols; i-- > 0;)
        {
            const auto& [begin, share] = this->symbols[i];
            while (x >= (LEAST_X >> SHARE_BITS << 8) * share)
            {
                *--first = static_cast<uint8_t>(x);
                x >>= 8;
            }

            x = ((x / share) << SHARE_BITS) + x % share + begin;
        }
        for (const int shift : {24, 16, 8, 0})
        {
            *--first = static_cast<uint8_t>(x >> shift);
        }

        bytes.insert(bytes.end(), first, buffer.data() + buffer.size());
    }

protected:
    struct Symbol
    {
        uint16_t begin;
        uint16_t share;
    };

    static constexpr size_t MOST_SYMBOLS = 3 * NUM_BEAMS;
    std::array<Symbol, MOST_SYMBOLS> symbols;
    size_t num_symbols{0};
};

/* Reads past nothing: when the bytes run out, or make no sense, is_good turns
 * false and stays so. */
class SymbolReader
{
public:
    SymbolReader(const uint8_t* begin, const uint8_t* end) : at{begin}, end{end}
    {
        if (end - begin >= 4)
        {
            this->x = static_cast<uint32_t>(begin[0]) |
                      static_cast<uint32_t>(begin[1]) << 8 |
                      static_cast<uint32_t>(begin[2]) << 16 |
                      static_cast<uint32_t>(begin[3]) << 24;
            this->at += 4;
            this->is_good = this->x >= LEAST_X;
        }
    }

public:
    template<size_t SIZE>
    uint32_t next(const std::array<uint16_t, SIZE>& begins)
    {
        const uint32_t place = this->x % ALL_SHARES;
        uint32_t symbol = 0;
        while (begins[symbol + 1] <= place)
        {
            symbol++;
        }

        const uint32_t share = begins[symbol + 1] - begins[symbol];
        this->x =
            share * (this->x >> SHARE_BITS) + place - uint32_t{begins[symbol]};
        while (this->x < LEAST_X && this->is_good)
        {
            this->is_good = this->at != this->end;
            this->x = this->x << 8 | (this->is_good ? *this->at++ : 0u);
        }

        return symbol;
    }

    /* The encoder began with LEAST_X: damaged bytes hardly ever end there. */
    bool isDone() const
    {
        return this->is_good && this->at == this->end && this->x == LEAST_X;
    }

public:
    bool is_good{false};

protected:
    const uint8_t* at;
    const uint8_t* const end;
    uint32_t x{0};
};


// --- Loose bits --------------------------------------------------------------

class BitWriter
{
public:
    void add(uint32_t value, uint32_t num_bits)
    {
        this->waiting |= uint64_t{value} << this->num_waiting;
        this->num_waiting += num_bits;
        while (this->num_waiting >= 8)
        {
            this->bytes[this->num_bytes++] =
                static_cast<uint8_t>(this->waiting);
            this->waiting >>= 8;
            this->num_waiting -= 8;
        }
    }

    /* Appends them to other bytes. */
    void finish(std::vector<uint8_t>& bytes)
    {
        if (this->num_waiting > 0)
        {
            this->add(0, 8 - this->num_waiting);
        }

        bytes.insert(
            bytes.end(),
            this->bytes.data(),
            this->bytes.data() + this->num_bytes);
    }

protected:
    // Of a beam there are less than two bytes
    std::array<uint8_t, 2 * NUM_BEAMS> bytes;
    size_t num_bytes{0};
    uint64_t waiting{0};
    uint32_t num_waiting{0};
};

class BitReader
{
public:
    BitReader(const uint8_t* begin, const uint8_t* end) : at{begin}, end{end} {}

public:
    uint32_t next(uint32_t num_bits)
    {
        while (this->num_waiting < num_bits && this->is_good)
        {
            this->is_good = this->at != this->end;
            this->waiting |= uint64_t{this->is_good ? *this->at++ : uint8_t{0}}
                             << this->num_waiting;
            this->num_waiting += 8;
        }

        const auto value =
            static_cast<uint32_t>(this->waiting & ((1ull << num_bits) - 1));
        this->waiting >>= num_bits;
        this->num_waiting -= std::min(num_bits, this->num_waiting);
        return value;
    }

    bool isDone() const
    {
        return this->is_good && this->at == this->end && this->waiting == 0;
    }

public:
    bool is_good{true};

protected:
    const uint8_t* at;
    const uint8_t* const end;
    uint64_t waiting{0};
    uint32_t num_waiting{0};
};

/* Adds one beam to what is known. False if it makes no sense. */
bool readBeam(
    SymbolReader& symbols,
    BitReader& bits,
    Known& known,
    size_t layer,
    size_t column)
{
    const Expectation expected = expect(known, layer, column);
    if (symbols.next(RETURN_BEGINS[expected.return_case]) == 0)
    {
        return true;
    }

    const size_t beam = layer * NUM_COLUMNS + column;
    known.is_reflector[beam] =
        symbols.next(REFLECTOR_BEGINS[expected.reflector_case]) == 1;
    int64_t steps = 0;

    if (expected.steps == 0)
    {
        steps = bits.next(BITS_OF_STEPS);
    }
    else
    {
        const uint32_t size =
            symbols.next(ERROR_SIZE_BEGINS[expected.error_case]);
        const uint32_t error =
            size > 1 ? (1u << (size - 1) | bits.next(size - 1)) : size;
        steps = int64_t{expected.steps} + unfold(error);
    }
    if (steps < 1 || steps > MOST_STEPS || !bits.is_good)
    {
        return false;
    }

    known.steps[beam] = static_cast<uint16_t>(steps);
    known.last = known.steps[beam];
    return true;
}

}  // namespace


std::vector<uint8_t> encodeScan(const lidar::Scan& scan)
{
    struct
    {
        void hasReturn(size_t row, bool is_true)
        {
            this->symbols.add(RETURN_BEGINS[row], is_true);
        }
        void isReflector(size_t row, bool is_true)
        {
            this->symbols.add(REFLECTOR_BEGINS[row], is_true);
        }
        void errorSize(size_t row, uint32_t size)
        {
            this->symbols.add(ERROR_SIZE_BEGINS[row], size);
        }
        void looseBits(uint32_t value, uint32_t num_bits)
        {
            this->bits.add(value, num_bits);
        }

        SymbolWriter symbols;
        BitWriter bits;
    } writer;
    describe(scan, writer);

    std::vector<uint8_t> bytes{
        FORMAT,
        static_cast<uint8_t>(STEP_MM),
        static_cast<uint8_t>(TABLES_VERSION),
        static_cast<uint8_t>(TABLES_VERSION >> 8),
        0,
        0};
    writer.symbols.finish(bytes);

    const size_t coded_bytes = bytes.size() - HEADER_BYTES;
    bytes[4] = static_cast<uint8_t>(coded_bytes);
    bytes[5] = static_cast<uint8_t>(coded_bytes >> 8);

    writer.bits.finish(bytes);
    return bytes;
}

bool decodeScan(const uint8_t* data, size_t size, lidar::Scan& scan)
{
    if (size < HEADER_BYTES || data[0] != FORMAT || data[1] != STEP_MM ||
        (data[2] | data[3] << 8) != TABLES_VERSION)
    {
        return false;
    }

    const size_t coded_bytes = data[4] | static_cast<size_t>(data[5]) << 8;
    if (HEADER_BYTES + coded_bytes > size)
    {
        return false;
    }

    const uint8_t* const coded = data + HEADER_BYTES;
    SymbolReader symbols{coded, coded + coded_bytes};
    BitReader bits{coded + coded_bytes, data + size};
    Known known;

    for (size_t layer = 0; layer < NUM_LAYERS; layer++)
    {
        for (size_t column = 0; column < NUM_COLUMNS; column++)
        {
            if (!symbols.is_good ||
                !readBeam(symbols, bits, known, layer, column))
            {
                return false;
            }
        }
    }

    scan = {};

    for (size_t beam = 0; beam < NUM_BEAMS; beam++)
    {
        scan.range_mm[beam] = toMm(known.steps[beam]);
        scan.flags[beam] = known.is_reflector[beam] ? lidar::FLAG_REFLECTOR : 0;
    }

    return symbols.isDone() && bits.isDone();
}

}  // namespace lance::link
