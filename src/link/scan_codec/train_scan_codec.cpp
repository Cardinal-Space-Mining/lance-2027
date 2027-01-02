// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Counts new tables for the scan codec (link/scan_codec/scan_codec.hpp):
//
//   train_scan_codec RECORDING...                         bytes a scan, old and new
//   train_scan_codec RECORDING... --write FILE.hpp VERSION
//
// The new tables are counted on all recordings but the last, and tried on the
// last one. With a single recording: on that one, which flatters them a little.
// Robot and mission control need the same tables, so deploy both together.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <format>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>

#include "common/ros/convert.hpp"
#include "common/ros/topics.hpp"
#include "link/scan_codec/scan_codec.hpp"
#include "link/scan_codec/scan_codec_model.hpp"


using namespace lance;
using namespace lance::link::scan_model;

namespace
{

template<size_t ROWS, size_t N>
using Counts = std::array<std::array<double, N>, ROWS>;

struct Counter
{
    void hasReturn(size_t row, bool is_true) { this->returns[row][is_true]++; }
    void isReflector(size_t row, bool is_true)
    {
        this->reflectors[row][is_true]++;
    }
    void errorSize(size_t row, uint32_t size) { this->sizes[row][size]++; }
    void looseBits(uint32_t, uint32_t num_bits) { this->num_loose += num_bits; }

    Counts<NUM_RETURN_CASES, 2> returns{};
    Counts<NUM_REFLECTOR_CASES, 2> reflectors{};
    Counts<NUM_ERROR_CASES, NUM_ERROR_SIZES> sizes{};
    double num_loose{0.};
    size_t num_scans{0};
};

/* Whole shares, at least 1 each, that add up to all. `doubt` is added to every
 * count: what never came may still come. */
template<size_t ROWS, size_t N>
std::array<std::array<uint16_t, N>, ROWS> toShares(
    const Counts<ROWS, N>& counts,
    double doubt)
{
    std::array<std::array<uint16_t, N>, ROWS> shares{};
    for (size_t row = 0; row < ROWS; row++)
    {
        double total = 0.;

        for (const double count : counts[row])
        {
            total += count + doubt;
        }

        int left = ALL_SHARES;

        for (size_t i = 0; i < N; i++)
        {
            const double share = (counts[row][i] + doubt) / total * ALL_SHARES;
            shares[row][i] =
                static_cast<uint16_t>(std::max(1l, std::lround(share)));
            left -= shares[row][i];
        }

        // The most likely one can best bear what rounding left over
        *std::ranges::max_element(shares[row]) += static_cast<uint16_t>(left);
    }

    return shares;
}

/* What an ideal coder needs. Ours needs at most a byte more a scan. */
template<size_t ROWS, size_t N>
double bitsFor(
    const Counts<ROWS, N>& counts,
    const std::array<std::array<uint16_t, N>, ROWS>& shares)
{
    double bits = 0.;

    for (size_t row = 0; row < ROWS; row++)
    {
        for (size_t i = 0; i < N; i++)
        {
            bits -= counts[row][i] *
                    std::log2(shares[row][i] / static_cast<double>(ALL_SHARES));
        }
    }

    return bits;
}

std::vector<lidar::Scan> readScans(const std::string& recording)
{
    rosbag2_cpp::Reader reader;
    reader.open(recording);
    std::vector<lidar::Scan> scans;
    rclcpp::Serialization<LidarScanMsg> serialization;

    while (reader.has_next())
    {
        const auto stored = reader.read_next();
        if (stored->topic_name == topics::LIDAR_SCAN)
        {
            const rclcpp::SerializedMessage bytes{*stored->serialized_data};
            LidarScanMsg msg;
            serialization.deserialize_message(&bytes, &msg);
            scans.push_back(fromMsg(msg));
        }
    }

    return scans;
}

template<size_t ROWS, size_t N>
void writeTable(
    std::ostream& out,
    const char* type,
    const char* dimension,
    const char* name,
    const std::array<std::array<uint16_t, N>, ROWS>& shares)
{
    out << std::format(
        "inline constexpr std::array<{}, {}> {}{{{{\n",
        type,
        dimension,
        name);

    for (const auto& row : shares)
    {
        out << "    {";

        for (size_t i = 0; i < N; i++)
        {
            out << (i ? ", " : "") << row[i];
        }

        out << "},\n";
    }

    out << "}};\n\n";
}

}  // namespace


int main(int argc, char** argv)
{
    std::vector<std::string> arguments{argv + 1, argv + argc};
    const auto write = std::ranges::find(arguments, "--write");
    const std::vector<std::string> recordings{arguments.begin(), write};
    if (recordings.empty() ||
        (write != arguments.end() && arguments.end() - write != 3))
    {
        std::cerr << "train_scan_codec RECORDING... "
                     "[--write FILE.hpp VERSION]\n";
        return 2;
    }

    Counter trained;
    Counter tried;
    double bytes_now = 0.;

    for (size_t i = 0; i < recordings.size(); i++)
    {
        const bool is_last = i + 1 == recordings.size();

        for (const lidar::Scan& scan : readScans(recordings[i]))
        {
            if (!is_last || recordings.size() == 1)
            {
                describe(scan, trained);
                trained.num_scans++;
            }
            if (is_last)
            {
                describe(scan, tried);
                tried.num_scans++;
                bytes_now += static_cast<double>(link::encodeScan(scan).size());
            }
        }
    }

    const auto returns = toShares(trained.returns, 0.5);
    const auto reflectors = toShares(trained.reflectors, 0.5);
    const auto sizes = toShares(trained.sizes, 0.05);  // many rows, few counts
    const double bits = tried.num_loose + bitsFor(tried.returns, returns) +
                        bitsFor(tried.reflectors, reflectors) +
                        bitsFor(tried.sizes, sizes);
    const auto num_tried = static_cast<double>(tried.num_scans);
    std::cout << std::format(
        "{}: {} scans, {:.0f} bytes each now, {:.0f} with new tables from {} "
        "scans\n",
        recordings.back(),
        tried.num_scans,
        bytes_now / num_tried,
        bits / 8. / num_tried + 10.5,  // header, last state, filling up a byte
        trained.num_scans);

    if (write == arguments.end())
    {
        return 0;
    }

    std::ofstream file{write[1]};
    file << "// Cardinal Space Mining Club, LANCE 2027. MIT license.\n\n"
            "// GENERATED by `train_scan_codec`, don't edit. Counted in "
         << trained.num_scans << " scans of:\n";

    for (const std::string& recording : recordings)
    {
        file << "//   " << recording.substr(recording.rfind('/') + 1) << "\n";
    }

    file
        << "\n#pragma once\n\n#include \"link/scan_codec/scan_codec_model.hpp\"\n\n\n"
           "namespace lance::link::scan_model\n{\n\n"
           "inline constexpr uint16_t TABLES_VERSION = "
        << write[2] << ";\n\n// clang-format off\n";
    writeTable(
        file,
        "YesNoShares",
        "NUM_RETURN_CASES",
        "RETURN_SHARES",
        returns);
    writeTable(
        file,
        "YesNoShares",
        "NUM_REFLECTOR_CASES",
        "REFLECTOR_SHARES",
        reflectors);
    writeTable(
        file,
        "SizeShares",
        "NUM_ERROR_CASES",
        "ERROR_SIZE_SHARES",
        sizes);
    file << "// clang-format on\n\n}  // namespace lance::link::scan_model\n";
    return 0;
}
