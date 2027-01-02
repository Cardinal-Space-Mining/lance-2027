// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Runs a recording through perception as fast as the machine can, without any
// node: the same code, the same inputs, the same result every time. Prints one
// line of JSON that eval/replay.py turns into a scorecard.
//
//   offline_replay RECORDING [--robot lance2] [--params resolved.yaml]
//                  [--trace trace.json] [--poses poses.csv]
//                  [--grid grid.csv [--grid-every SECONDS]]

#include <chrono>
#include <cstdio>
#include <format>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/topics.hpp"
#include "link/channels.hpp"
#include "link/encoders.hpp"
#include "perception/pipeline.hpp"


using namespace lance;

namespace
{

template<typename Message>
Message read(const rcutils_uint8_array_t& data)
{
    const rclcpp::SerializedMessage bytes{data};
    Message message;
    rclcpp::Serialization<Message>{}.deserialize_message(&bytes, &message);
    return message;
}

/* What a run costs on the radio, if all is sent as in CHANNELS: what was recorded,
 * and what perception makes of it here. */
class LinkMeter
{
public:
    template<typename Message>
    void take(const std::string& topic, const Message& message, int64_t time_ns)
    {
        rclcpp::SerializedMessage data;
        rclcpp::Serialization<Message>{}.serialize_message(&message, &data);
        this->take(topic, data.get_rcl_serialized_message(), time_ns);
    }

    void take(
        const std::string& topic,
        const rcutils_uint8_array_t& data,
        int64_t time_ns)
    {
        for (const link::Channel& channel : link::CHANNELS)
        {
            if (topic != channel.topic ||
                channel.direction != link::Direction::Down)
            {
                continue;
            }

            int64_t& last_ns = this->last_ns[channel.id];
            if (channel.max_hz > 0. &&
                static_cast<double>(time_ns - last_ns) < 0.9e9 / channel.max_hz)
            {
                return;
            }

            last_ns = time_ns;
            this->frame.entries.push_back(
                {channel.id,
                 link::encode(
                     channel.encoding,
                     rclcpp::SerializedMessage{data})});

            if (channel.starts_frame)
            {
                this->num_bytes += link::pack(this->frame).size() + 60;
                this->frame.entries.clear();
            }
        }
    }

    size_t numBytes() const { return this->num_bytes; }

protected:
    link::Frame frame;
    std::map<uint8_t, int64_t> last_ns;
    size_t num_bytes{0};
};

/* The cells that were seen, every few seconds and at the end, for
 * eval/terrain.py. */
class GridFile
{
public:
    GridFile(const std::string& file, double every_s) :
        every_ns{static_cast<int64_t>(every_s * 1e9)}
    {
        if (!file.empty())
        {
            this->out.open(file);
            this->out << "stamp_ns,x_m,y_m,height_mm,cost,kind\n";
        }
    }

    void add(const perception::TerrainGrid& grid)
    {
        this->last_ns = this->last_ns ? this->last_ns : grid.stamp_ns;

        if (grid.stamp_ns - this->last_ns >= this->every_ns)
        {
            this->write(grid);
        }
    }

    void addLast(const perception::TerrainGrid& grid)
    {
        if (grid.stamp_ns != this->last_ns)
        {
            this->write(grid);
        }
    }

protected:
    void write(const perception::TerrainGrid& grid)
    {
        this->last_ns = grid.stamp_ns;

        for (size_t cell = 0; cell < grid.cost.size(); cell++)
        {
            if (grid.height_mm[cell] == perception::HEIGHT_UNKNOWN)
            {
                continue;
            }

            const auto column = static_cast<double>(cell % grid.width);
            const auto row = static_cast<double>(cell / grid.width);
            this->out << std::format(
                "{},{:.3f},{:.3f},{},{},{}\n",
                grid.stamp_ns,
                grid.origin_x_m + (column + 0.5) * grid.resolution_m,
                grid.origin_y_m + (row + 0.5) * grid.resolution_m,
                grid.height_mm[cell],
                grid.cost[cell],
                grid.kind[cell]);
        }
    }

protected:
    const int64_t every_ns;
    int64_t last_ns{0};
    std::ofstream out;
};

/* Where the robot was at each scan, in the odometry's frame, and where that
 * frame's origin was in the arena (nan before the boards were found). */
class PoseFile
{
public:
    explicit PoseFile(const std::string& file)
    {
        if (!file.empty())
        {
            this->out.open(file);
            this->out << "stamp_ns,x_m,y_m,z_m,qw,qx,qy,qz,"
                         "map_x_m,map_y_m,map_z_m,map_heading_rad\n";
        }
    }

    void add(const perception::PoseEstimate& pose)
    {
        const Eigen::Vector3d place = pose.odom_from_base.translation();
        const Eigen::Quaterniond turn{pose.odom_from_base.linear()};
        const double unknown =
            pose.is_aligned ? 0. : std::numeric_limits<double>::quiet_NaN();
        const Eigen::Vector3d origin =
            pose.map_from_odom.translation().array() + unknown;
        const double heading_rad =
            toPose2(pose.map_from_odom).heading_rad + unknown;

        this->out << std::format(
            "{},{:.5f},{:.5f},{:.5f},{:.7f},{:.7f},{:.7f},{:.7f},"
            "{:.5f},{:.5f},{:.5f},{:.7f}\n",
            pose.stamp_ns,
            place.x(),
            place.y(),
            place.z(),
            turn.w(),
            turn.x(),
            turn.y(),
            turn.z(),
            origin.x(),
            origin.y(),
            origin.z(),
            heading_rad);
    }

protected:
    std::ofstream out;
};

struct Options
{
    std::string recording;
    std::string robot{"lance2"};
    std::string params_file;
    std::string trace_file;
    std::string grid_file;
    double grid_every_s{1e9};
    std::string poses_file;
};

/* What a run says about the code, for eval/replay.py. */
struct Result
{
    int num_scans{0};
    double length_s{0.};
    double path_m{0.};
    double link_kbps{0.};
    size_t num_ghosts{0};
    size_t num_dust{0};

    void countMarks(const lidar::Scan& scan)
    {
        for (const uint8_t flags : scan.flags)
        {
            this->num_ghosts += (flags & lidar::FLAG_GHOST) != 0;
            this->num_dust += (flags & lidar::FLAG_DUST) != 0;
        }
    }
};


Options parseOptions(int argc, char** argv)
{
    Options options;
    options.recording = argv[1];

    for (int i = 2; i + 1 < argc; i += 2)
    {
        const std::string name = argv[i];
        const std::string value = argv[i + 1];

        if (name == "--robot")
        {
            options.robot = value;
        }
        else if (name == "--params")
        {
            options.params_file = value;
        }
        else if (name == "--trace")
        {
            options.trace_file = value;
        }
        else if (name == "--grid")
        {
            options.grid_file = value;
        }
        else if (name == "--grid-every")
        {
            options.grid_every_s = std::stod(value);
        }
        else if (name == "--poses")
        {
            options.poses_file = value;
        }
        else
        {
            throw std::invalid_argument{"there is no option " + name};
        }
    }

    return options;
}

perception::PerceptionParams loadPerceptionParams(const std::string& file)
{
    perception::PerceptionParams params;

    if (file.empty())
    {
        return params;
    }

    ParamSet set;
    params.describe(set);
    const auto problems = loadParams(file, "perception", set);
    for (const std::string& problem : problems)
    {
        LOG_ERROR("replay", "{}", problem);
    }

    if (!problems.empty())
    {
        throw std::invalid_argument{file + " has wrong values"};
    }

    return params;
}

Result replay(const Options& options, perception::Pipeline& pipeline)
{
    PoseFile poses{options.poses_file};
    GridFile grids{options.grid_file, options.grid_every_s};
    Result result;
    LinkMeter meter;
    int64_t first_ns = 0;
    int64_t last_ns = 0;
    Eigen::Vector3d last_place = Eigen::Vector3d::Zero();

    rosbag2_cpp::Reader reader;
    reader.open(options.recording);

    while (reader.has_next())
    {
        const auto message = reader.read_next();
        const std::string& topic = message->topic_name;
        const rcutils_uint8_array_t& data = *message->serialized_data;

        meter.take(topic, data, message->recv_timestamp);

        if (topic == topics::LIDAR_IMU)
        {
            pipeline.addImu(fromMsg(read<ImuMsg>(data)));
        }
        else if (topic == topics::LIDAR_SCAN)
        {
            const lidar::Scan scan = fromMsg(read<LidarScanMsg>(data));
            pipeline.addScan(scan);
            meter.take(
                topics::PERCEPTION_POSE,
                toMsg(pipeline.pose()),
                message->recv_timestamp);

            if (pipeline.terrain().stamp_ns == scan.stamp_ns)
            {
                meter.take(
                    topics::PERCEPTION_TERRAIN,
                    toMsg(pipeline.terrain()),
                    message->recv_timestamp);
            }
            if (pipeline.pose().is_tracking)
            {
                poses.add(pipeline.pose());
                grids.add(pipeline.terrain());
            }

            const Eigen::Vector3d place =
                pipeline.pose().odom_from_base.translation();
            result.path_m += (place - last_place).norm();
            last_place = place;

            result.num_scans++;
            result.countMarks(scan);
            last_ns = scan.stamp_ns;

            first_ns = first_ns ? first_ns : scan.stamp_ns;
        }
    }

    grids.addLast(pipeline.terrain());

    result.length_s = static_cast<double>(last_ns - first_ns) * 1e-9;
    if (result.length_s > 0.)
    {
        result.link_kbps =
            static_cast<double>(meter.numBytes()) * 8e-3 / result.length_s;
    }

    return result;
}

void print(const Result& result, double took_s)
{
    std::cout << std::format(
        "{{\"scans\": {}, \"length_s\": {:.1f}, \"took_s\": {:.1f}, "
        "\"path_m\": {:.2f}, \"link_kbps\": {:.0f}, \"ghosts_per_scan\": {:.2f}, "
        "\"dust_per_scan\": {:.2f}, \"stages_ms\": {{",
        result.num_scans,
        result.length_s,
        took_s,
        result.path_m,
        result.link_kbps,
        static_cast<double>(result.num_ghosts) / result.num_scans,
        static_cast<double>(result.num_dust) / result.num_scans);

    std::string separator;

    for (const profile::StageSummary& stage : profile::takeSummary())
    {
        std::cout << std::format(
            "{}\"{}\": [{:.3f}, {:.3f}]",
            separator,
            stage.name,
            stage.median_ms,
            stage.slowest_ms);
        separator = ", ";
    }

    std::cout << "}}\n";
}

void run(const Options& options)
{
    const perception::PerceptionParams params =
        loadPerceptionParams(options.params_file);
    perception::Pipeline pipeline{findRobot(options.robot), params};

    profile::is_enabled = true;

    if (!options.trace_file.empty())
    {
        profile::startTrace(options.trace_file);
    }

    const auto began = std::chrono::steady_clock::now();
    const Result result = replay(options, pipeline);
    const std::chrono::duration<double> took =
        std::chrono::steady_clock::now() - began;
    profile::stopTrace();

    print(result, took.count());
}

}  // namespace


int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::fputs("offline_replay RECORDING [--robot NAME] ...\n", stderr);
        return 2;
    }

    try
    {
        run(parseOptions(argc, argv));
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("replay", "{}", error.what());
        return 1;
    }

    return 0;
}
