// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Gives a recording from tools/convert_2026_bag.py what our LiDAR driver does and
// the one of 2026 didn't: the IMU without its offset and level, ghosts and dust
// marked. Replayed, it is then like one of today.
//
//   complete_2026_recording CONVERTED.mcap OUT.mcap GHOST_WEIGHTS
//                           [START_S SECONDS]
//
// To get a piece, give it the whole recording and say which. What is up takes the
// IMU a while to find while the robot digs: a piece that was cut out first leaned
// by 12 degrees.

#include <cstdio>
#include <exception>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>

#include "common/ros/convert.hpp"
#include "common/ros/topics.hpp"
#include "lidar/filters/dust.hpp"
#include "lidar/filters/ghost_filter.hpp"
#include "lidar/sick/imu/orientation_correction.hpp"


using namespace lance;
namespace fs = std::filesystem;
using Record = rosbag2_storage::SerializedBagMessage;
using RecordPtr = std::shared_ptr<Record>;

namespace
{

// Of LANCE-2's sensor in May 2026 (csm-dev notebook/2026-12-lidar-imu)
const Eigen::Vector3d ACCELEROMETER_OFFSET_MPS2{0.681, -0.245, -0.248};

class Completion
{
public:
    explicit Completion(const fs::path& ghost_weights) :
        ghost_filter{ghost_weights}
    {
    }

    RecordPtr complete(const RecordPtr& record)
    {
        if (record->topic_name == topics::LIDAR_IMU)
        {
            return write(
                *record,
                toMsg(this->level(fromMsg(read<ImuMsg>(*record)))));
        }
        if (record->topic_name == topics::LIDAR_SCAN)
        {
            lidar::Scan scan = fromMsg(read<LidarScanMsg>(*record));
            this->ghost_filter.mark(scan);
            lidar::markDust(scan, {});
            return write(*record, toMsg(scan));
        }

        return record;
    }

protected:
    template<typename Message>
    static Message read(const Record& record)
    {
        const rclcpp::SerializedMessage bytes{*record.serialized_data};
        Message message;
        rclcpp::Serialization<Message>{}.deserialize_message(&bytes, &message);
        return message;
    }

    template<typename Message>
    static RecordPtr write(const Record& record, const Message& message)
    {
        rclcpp::SerializedMessage bytes;
        rclcpp::Serialization<Message>{}.serialize_message(&message, &bytes);
        auto written = std::make_shared<Record>(record);
        written->serialized_data = std::make_shared<rcutils_uint8_array_t>(
            bytes.release_rcl_serialized_message());
        return written;
    }

    lidar::ImuSample level(lidar::ImuSample sample)
    {
        sample.acceleration_mps2 -= ACCELEROMETER_OFFSET_MPS2;

        lidar::sick::ImuReading reading;
        reading.sensor_time_us = sample.stamp_ns / 1000;
        reading.acceleration_mps2 = sample.acceleration_mps2.cast<float>();
        reading.turn_rate_radps = sample.turn_rate_radps.cast<float>();
        reading.orientation = sample.orientation.cast<float>();
        this->orientation.correct(reading, Eigen::Vector3d::Zero());

        sample.orientation = reading.orientation.cast<double>();
        return sample;
    }

protected:
    lidar::GhostFilter ghost_filter;
    lidar::sick::OrientationCorrection orientation;
};

struct Piece
{
    double start_s{0.};
    double length_s{std::numeric_limits<double>::infinity()};
};

/* The writer makes a folder with the file in it: only the file is wanted. */
void complete(
    const fs::path& from,
    const fs::path& to,
    const fs::path& weights,
    const Piece& piece)
{
    const fs::path folder = to.string() + ".writing";
    Completion completion{weights};

    {
        rosbag2_cpp::Reader reader;
        reader.open(from);
        rosbag2_cpp::Writer writer;
        writer.open(
            {.uri = folder,
             .storage_id = "mcap",
             .storage_preset_profile = "zstd_fast"});

        for (const auto& topic : reader.get_all_topics_and_types())
        {
            writer.create_topic(topic);
        }

        std::optional<int64_t> first_ns;

        while (reader.has_next())
        {
            const RecordPtr record = completion.complete(reader.read_next());
            first_ns = first_ns.value_or(record->recv_timestamp);
            const double into_piece_s =
                static_cast<double>(record->recv_timestamp - *first_ns) * 1e-9 -
                piece.start_s;

            if (into_piece_s > piece.length_s)
            {
                break;
            }
            if (into_piece_s >= 0.)
            {
                writer.write(record);
            }
        }
    }

    for (const auto& entry : fs::directory_iterator{folder})
    {
        if (entry.path().extension() == ".mcap")
        {
            fs::rename(entry.path(), to);
        }
    }

    fs::remove_all(folder);
}

}  // namespace


int main(int argc, char** argv)
{
    if (argc != 4 && argc != 6)
    {
        std::fputs(
            "complete_2026_recording CONVERTED.mcap OUT.mcap GHOST_WEIGHTS "
            "[START_S SECONDS]\n",
            stderr);
        return 2;
    }

    try
    {
        const Piece piece =
            argc == 6 ? Piece{std::stod(argv[4]), std::stod(argv[5])} : Piece{};
        complete(argv[1], argv[2], argv[3], piece);
    }
    catch (const std::exception& error)
    {
        std::fprintf(stderr, "%s\n", error.what());
        return 1;
    }

    return 0;
}
