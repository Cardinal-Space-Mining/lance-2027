// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "link/frame.hpp"

#include <cstring>

#include <zstd.h>

#include <algorithm>


namespace lance::link
{

namespace
{

constexpr int COMPRESSION_LEVEL = 3;
constexpr size_t MAX_FRAME_BYTES = 4 << 20;

template<typename T>
void append(Bytes& bytes, const T& value)
{
    const auto* data = reinterpret_cast<const uint8_t*>(&value);
    bytes.insert(bytes.end(), data, data + sizeof(T));
}

template<typename T>
bool take(const Bytes& bytes, size_t& at, T& value)
{
    if (at + sizeof(T) > bytes.size())
    {
        return false;
    }

    std::memcpy(&value, bytes.data() + at, sizeof(T));
    at += sizeof(T);
    return true;
}

}  // namespace


constexpr size_t ENTRY_HEADER_BYTES = sizeof(uint8_t) + sizeof(uint32_t);

std::vector<double> sharesOf(const Frame& frame)
{
    std::vector<double> shares;
    double total = 0.;

    for (const Entry& entry : frame.entries)
    {
        const Bytes& payload = entry.payload;
        Bytes alone(ZSTD_compressBound(payload.size()));
        const size_t size = ZSTD_compress(
            alone.data(),
            alone.size(),
            payload.data(),
            payload.size(),
            COMPRESSION_LEVEL);
        // Small ones don't get smaller, and each has its channel and length
        shares.push_back(
            static_cast<double>(
                std::min(size, payload.size()) + ENTRY_HEADER_BYTES));
        total += shares.back();
    }
    for (double& share : shares)
    {
        share /= total;
    }

    return shares;
}

Bytes pack(const Frame& frame)
{
    Bytes plain;
    append(plain, frame.sequence);
    append(plain, frame.sent_ns);
    append(plain, frame.echo_ns);
    for (const Entry& entry : frame.entries)
    {
        append(plain, entry.channel);
        append(plain, static_cast<uint32_t>(entry.payload.size()));
        plain.insert(plain.end(), entry.payload.begin(), entry.payload.end());
    }

    Bytes packed(1 + ZSTD_compressBound(plain.size()));
    packed[0] = FRAME_VERSION;
    const size_t size = ZSTD_compress(
        packed.data() + 1,
        packed.size() - 1,
        plain.data(),
        plain.size(),
        COMPRESSION_LEVEL);
    packed.resize(ZSTD_isError(size) ? 0 : size + 1);
    return packed;
}

std::optional<Frame> unpack(const uint8_t* data, size_t size)
{
    if (size < 2 || data[0] != FRAME_VERSION)
    {
        return std::nullopt;
    }

    const auto plain_size = ZSTD_getFrameContentSize(data + 1, size - 1);
    if (plain_size == ZSTD_CONTENTSIZE_ERROR ||
        plain_size == ZSTD_CONTENTSIZE_UNKNOWN || plain_size > MAX_FRAME_BYTES)
    {
        return std::nullopt;
    }

    Bytes plain(plain_size);
    const size_t got =
        ZSTD_decompress(plain.data(), plain.size(), data + 1, size - 1);
    if (ZSTD_isError(got) || got != plain.size())
    {
        return std::nullopt;
    }

    Frame frame;
    size_t at = 0;
    if (!take(plain, at, frame.sequence) || !take(plain, at, frame.sent_ns) ||
        !take(plain, at, frame.echo_ns))
    {
        return std::nullopt;
    }
    while (at < plain.size())
    {
        Entry entry;
        uint32_t length = 0;
        if (!take(plain, at, entry.channel) || !take(plain, at, length) ||
            at + length > plain.size())
        {
            return std::nullopt;
        }

        entry.payload.assign(
            plain.begin() + static_cast<std::ptrdiff_t>(at),
            plain.begin() + static_cast<std::ptrdiff_t>(at + length));
        at += length;
        frame.entries.push_back(std::move(entry));
    }

    return frame;
}

}  // namespace lance::link
