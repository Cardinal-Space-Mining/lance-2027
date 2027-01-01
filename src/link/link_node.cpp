// Cardinal Space Mining Club, LANCE 2027. MIT license.

// One end of the radio link. The same program on both sides: `side` says which.
//
// Takes the topics of its direction from CHANNELS, sends them in frames, and
// publishes what the other side sends under the same names. So a program never
// notices whether it runs on the robot or at mission control.

#include <deque>
#include <map>
#include <mutex>

#include <rclcpp/generic_publisher.hpp>
#include <rclcpp/generic_subscription.hpp>
#include <zenoh.hxx>

#include <lance_msgs/msg/link_stats.hpp>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/node_base.hpp"
#include "link/encoders.hpp"


namespace lance
{

using LinkChannelMsg = lance_msgs::msg::LinkChannel;
using LinkStatsMsg = lance_msgs::msg::LinkStats;

struct LinkParams
{
    std::string side{"robot"};
    std::string robot_address{""};
    int port{7447};

    void describe(ParamSet& set)
    {
        set.add("side", this->side, "'robot' or 'station'");
        set.add(
            "robot_address",
            this->robot_address,
            "Where the station finds the robot. The robot only listens");
        set.add("port", this->port, 1024, 65535, "TCP port of the robot");
    }
};

class LinkNode : public NodeBase
{
public:
    LinkNode() : NodeBase{"link"}
    {
        ParamSet set;
        this->params.describe(set);
        this->loadParams(set);
        this->is_robot = this->params.side == "robot";

        const link::Direction outgoing =
            this->is_robot ? link::Direction::Down : link::Direction::Up;
        for (const link::Channel& channel : link::CHANNELS)
        {
            this->kbit_per_channel[channel.id] = 0.;
            if (channel.direction == outgoing)
            {
                this->subscribe(channel);
            }
            else
            {
                this->publishers[channel.id] = this->create_generic_publisher(
                    channel.topic,
                    channel.type,
                    topics::every());
            }
        }

        this->stats_pub = this->create_publisher<LinkStatsMsg>(
            topics::STATION_LINK,
            topics::newest());

        this->connect();

        // Sends what no scan or operator input has taken along
        this->flush_timer = this->create_wall_timer(
            std::chrono::milliseconds{60},
            [this]()
            {
                if (steadyNs() - this->last_sent_ns > 55'000'000LL)
                {
                    this->sendFrame();
                }
            });
        this->stats_timer = this->create_wall_timer(
            std::chrono::seconds{1},
            [this]() { this->publishStats(); });
    }

protected:
    struct Outgoing
    {
        const link::Channel* channel;
        rclcpp::GenericSubscription::SharedPtr subscription;
        std::deque<link::Bytes> waiting;
        int64_t last_taken_ns{0};
    };

    static int64_t steadyNs()
    {
        return std::chrono::steady_clock::now().time_since_epoch().count();
    }

    void connect()
    {
        zenoh::Config config = zenoh::Config::create_default();
        config.insert_json5("mode", "\"peer\"");
        config.insert_json5("scouting/multicast/enabled", "false");
        const std::string port = std::to_string(this->params.port);
        config.insert_json5(
            "listen/endpoints",
            this->is_robot ? "[\"tcp/0.0.0.0:" + port + "\"]" : "[]");
        if (!this->is_robot)
        {
            config.insert_json5(
                "connect/endpoints",
                "[\"tcp/" + this->params.robot_address + ":" + port + "\"]");
            // Keep trying: the robot may start later than mission control
            config.insert_json5("connect/timeout_ms", "-1");
            config.insert_json5("connect/exit_on_failure", "false");
        }

        this->session = std::make_unique<zenoh::Session>(
            zenoh::Session::open(std::move(config)));

        const std::string out = this->is_robot ? "lance/down" : "lance/up";
        const std::string in = this->is_robot ? "lance/up" : "lance/down";

        // A frame that can't leave now is worth nothing later
        zenoh::Session::PublisherOptions options;
        options.congestion_control = Z_CONGESTION_CONTROL_DROP;
        options.is_express = true;
        this->frame_pub = std::make_unique<zenoh::Publisher>(
            this->session->declare_publisher(out, std::move(options)));
        this->frame_sub = std::make_unique<zenoh::Subscriber<void>>(
            this->session->declare_subscriber(
                in,
                [this](const zenoh::Sample& sample)
                { this->takeFrame(sample.get_payload().as_vector()); },
                []() {}));
    }

    void subscribe(const link::Channel& channel)
    {
        Outgoing& outgoing = this->outgoing[channel.id];
        outgoing.channel = &channel;
        outgoing.subscription = this->create_generic_subscription(
            channel.topic,
            channel.type,
            topics::every(),
            [this, &outgoing](
                std::shared_ptr<const rclcpp::SerializedMessage> message)
            { this->takeMessage(outgoing, *message); });
    }

    void takeMessage(
        Outgoing& outgoing,
        const rclcpp::SerializedMessage& message)
    {
        PROFILE_SCOPE("link/encode");
        const link::Channel& channel = *outgoing.channel;
        const int64_t now_ns = steadyNs();

        if (channel.max_hz > 0.)
        {
            // A little early is fine, or 20 Hz in would become 10 Hz out
            const auto pause_ns = static_cast<int64_t>(0.9e9 / channel.max_hz);
            if (now_ns - outgoing.last_taken_ns < pause_ns)
            {
                return;
            }

            outgoing.waiting.clear();
        }

        outgoing.last_taken_ns = now_ns;
        outgoing.waiting.push_back(link::encode(channel.encoding, message));
        if (outgoing.waiting.size() > 50)
        {
            outgoing.waiting.pop_front();
        }
        if (channel.starts_frame)
        {
            this->sendFrame();
        }
    }

    void sendFrame()
    {
        PROFILE_SCOPE("link/send");
        link::Frame frame;
        size_t plain_bytes = 0;

        for (auto& [id, outgoing] : this->outgoing)
        {
            for (link::Bytes& payload : outgoing.waiting)
            {
                plain_bytes += payload.size();
                frame.entries.push_back({id, std::move(payload)});
            }

            outgoing.waiting.clear();
        }

        frame.sequence = this->next_sequence++;
        frame.sent_ns = steadyNs();
        frame.echo_ns = this->other_side_ns;

        const link::Bytes bytes = link::pack(frame);
        this->countFrame(frame, bytes.size(), plain_bytes);
        this->frame_pub->put(zenoh::Bytes{std::vector<uint8_t>{bytes}});
        this->last_sent_ns = frame.sent_ns;
    }

    void takeFrame(const link::Bytes& bytes)
    {
        const std::optional<link::Frame> frame =
            link::unpack(bytes.data(), bytes.size());
        if (!frame)
        {
            LOG_WARN_EVERY(
                5.,
                "link",
                "can't read a frame: is the other side the same version?");
            return;
        }

        size_t plain_bytes = 0;

        for (const link::Entry& entry : frame->entries)
        {
            plain_bytes += entry.payload.size();
            const auto publisher = this->publishers.find(entry.channel);
            if (publisher != this->publishers.end())
            {
                publisher->second->publish(
                    link::decode(
                        link::findChannel(entry.channel)->encoding,
                        entry.payload));
            }
        }

        std::scoped_lock lock{this->stats_mutex};
        const int64_t now_ns = steadyNs();

        if (frame->echo_ns > 0)
        {
            this->round_trip_ms =
                static_cast<double>(now_ns - frame->echo_ns) * 1e-6;
        }
        if (this->num_received > 0 && frame->sequence > this->last_sequence)
        {
            this->num_lost += frame->sequence - this->last_sequence - 1;
        }

        this->last_sequence = frame->sequence;
        this->num_received++;
        this->other_side_ns = frame->sent_ns;
        this->last_heard_ns = now_ns;
        this->in_kbit += static_cast<double>(bytes.size()) * 8e-3;
        this->countEntries(*frame, bytes.size(), plain_bytes);
    }

    void countFrame(const link::Frame& frame, size_t size, size_t plain_bytes)
    {
        std::scoped_lock lock{this->stats_mutex};
        this->out_kbit += static_cast<double>(size) * 8e-3;
        this->countEntries(frame, size, plain_bytes);
    }

    /* A frame is compressed as a whole; each channel gets its share. */
    void countEntries(const link::Frame& frame, size_t size, size_t plain_bytes)
    {
        for (const link::Entry& entry : frame.entries)
        {
            this->kbit_per_channel[entry.channel] +=
                static_cast<double>(size) * 8e-3 *
                static_cast<double>(entry.payload.size()) /
                static_cast<double>(std::max<size_t>(plain_bytes, 1));
        }
    }

    void publishStats()
    {
        std::scoped_lock lock{this->stats_mutex};
        const double silent_s =
            static_cast<double>(steadyNs() - this->last_heard_ns) * 1e-9;

        LinkStatsMsg msg;
        msg.header.stamp = this->now();
        msg.is_connected = this->last_heard_ns > 0 && silent_s < 0.5;
        msg.round_trip_ms = static_cast<float>(this->round_trip_ms);
        const double num_sent = this->num_received + this->num_lost;
        msg.loss =
            static_cast<float>(num_sent > 0. ? this->num_lost / num_sent : 0.);
        msg.down_kbps =
            static_cast<float>(this->is_robot ? this->out_kbit : this->in_kbit);
        msg.up_kbps =
            static_cast<float>(this->is_robot ? this->in_kbit : this->out_kbit);

        for (auto& [id, kbit] : this->kbit_per_channel)
        {
            const link::Channel& channel = *link::findChannel(id);
            LinkChannelMsg stats;
            stats.name = channel.topic;
            stats.kbps = static_cast<float>(kbit);
            stats.budget_kbps = static_cast<float>(channel.budget_kbps);
            msg.channels.push_back(stats);
            kbit = 0.;
        }

        this->stats_pub->publish(msg);

        this->out_kbit = 0.;
        this->in_kbit = 0.;
        this->num_received = 0;
        this->num_lost = 0;
        this->setStatus(
            msg.is_connected ? Health::Ok : Health::Warning,
            msg.is_connected ? "" : "the other side is silent");
    }

protected:
    LinkParams params;
    bool is_robot{true};

    // --- Only touched by ROS callbacks ---
    std::map<uint8_t, Outgoing> outgoing;
    uint32_t next_sequence{0};
    int64_t last_sent_ns{0};

    std::map<uint8_t, rclcpp::GenericPublisher::SharedPtr> publishers;
    rclcpp::Publisher<LinkStatsMsg>::SharedPtr stats_pub;
    rclcpp::TimerBase::SharedPtr flush_timer;
    rclcpp::TimerBase::SharedPtr stats_timer;

    // --- Shared with zenoh's thread, under stats_mutex ---
    std::mutex stats_mutex;
    std::map<uint8_t, double> kbit_per_channel;
    double out_kbit{0.};
    double in_kbit{0.};
    double round_trip_ms{0.};
    uint32_t last_sequence{0};
    double num_received{0.};
    double num_lost{0.};
    int64_t last_heard_ns{0};
    std::atomic<int64_t> other_side_ns{0};

    // Last, so that zenoh's thread ends first
    std::unique_ptr<zenoh::Session> session;
    std::unique_ptr<zenoh::Publisher> frame_pub;
    std::unique_ptr<zenoh::Subscriber<void>> frame_sub;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::LinkNode>(argc, argv);
}
