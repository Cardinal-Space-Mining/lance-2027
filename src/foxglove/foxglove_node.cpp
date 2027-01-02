// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Draws what Foxglove can't (pictures.hpp), on /foxglove/... and /tf. Live, in the
// simulator and in replays alike, so no recording has to be converted. Each
// picture is only made while somebody looks at it. Nothing listens to this node,
// and nothing of it is recorded or goes over the radio.

#include <optional>

#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>

#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "foxglove/pictures.hpp"


namespace lance
{

using foxglove::AutonomyStateMsg;
using foxglove::ControlStateMsg;
using NumberMsg = std_msgs::msg::Float32;
using TextMsg = std_msgs::msg::String;


/* A topic that is only worth drawing for while somebody listens, and not more
 * often than it can be looked at. */
template<typename Message>
class Picture
{
public:
    Picture(rclcpp::Node& node, const std::string& topic, double max_hz) :
        publisher{node.create_publisher<Message>(topic, topics::newest())},
        pause_ns{static_cast<int64_t>(0.9e9 / max_hz)}
    {
    }

public:
    template<typename Make>
    void draw(int64_t now_ns, Make&& make)
    {
        const bool is_early =
            now_ns >= this->last_ns && now_ns - this->last_ns < this->pause_ns;
        if (is_early || this->publisher->get_subscription_count() == 0)
        {
            return;
        }

        this->last_ns = now_ns;
        this->publisher->publish(make());
    }

protected:
    const typename rclcpp::Publisher<Message>::SharedPtr publisher;
    const int64_t pause_ns;
    int64_t last_ns{0};
};


class FoxgloveNode : public NodeBase
{
public:
    FoxgloveNode() : NodeBase{"foxglove"}, map{this->robot, {}}
    {
        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            this->faults.emplace_back(
                *this,
                "/foxglove/faults/" + std::string{MOTOR_NAMES[i]},
                20.);
        }

        this->hear<LidarScanMsg>(
            topics::LIDAR_SCAN,
            [this](const LidarScanMsg& msg) { this->takeScan(fromMsg(msg)); });
        this->hear<PoseEstimateMsg>(
            topics::PERCEPTION_POSE,
            [this](const PoseEstimateMsg& msg)
            { this->takePose(fromMsg(msg)); });
        this->hear<TerrainGridMsg>(
            topics::PERCEPTION_TERRAIN,
            [this](const TerrainGridMsg& msg)
            {
                this->ground_picture.draw(
                    this->nowNs(),
                    [&msg]() { return foxglove::drawGround(fromMsg(msg)); });
            });
        this->hear<MotorStatesMsg>(
            topics::MOTOR_STATES,
            [this](const MotorStatesMsg& msg)
            { this->takeMotors(fromMsg(msg)); });
        this->hear<ControlStateMsg>(
            topics::CONTROL_STATE,
            [this](const ControlStateMsg& msg) { this->control = msg; });
        this->hear<AutonomyStateMsg>(
            topics::AUTONOMY_STATE,
            [this](const AutonomyStateMsg& msg) { this->takeAutonomy(msg); });
        this->hear<PoseEstimateMsg>(
            "/sim/truth/pose",
            [this](const PoseEstimateMsg& msg)
            { this->takeTruth(fromMsg(msg)); });
        this->timer = this->every(0.5, [this]() { this->drawWhatStays(); });
    }

protected:
    template<typename Message>
    void hear(const char* topic, std::function<void(const Message&)> take)
    {
        this->subscriptions.push_back(
            this->create_subscription<Message>(topic, topics::newest(), take));
    }

    int64_t nowNs() { return this->now().nanoseconds(); }

    void takeScan(const lidar::Scan& scan)
    {
        PROFILE_SCOPE("foxglove/scan");
        this->scan = scan;  // its pose comes a little later
        this->scan_picture.draw(
            this->nowNs(),
            [&scan]() { return foxglove::drawScan(scan); });
        this->range_picture.draw(
            this->nowNs(),
            [&scan]() { return foxglove::drawRangeImage(scan); });
    }

    void takePose(const perception::PoseEstimate& pose)
    {
        constexpr double STEP_M = 0.05;

        // A replay that starts over, too
        if (pose.num_resets != this->pose.num_resets ||
            pose.stamp_ns < this->pose.stamp_ns)
        {
            this->way.clear();
            this->map.clear();
        }

        this->pose = pose;
        this->sendFrames({
            foxglove::toFrame("map", "odom", pose.map_from_odom, pose.stamp_ns),
            foxglove::toFrame(
                "odom",
                "base_link",
                pose.odom_from_base,
                pose.stamp_ns),
            foxglove::toFrame(
                "base_link",
                "lidar_link",
                this->robot.lidar_mount(),
                pose.stamp_ns),
        });

        const Eigen::Vector3d place = pose.odom_from_base.translation();
        if (this->way.empty() || (place - this->way.back()).norm() > STEP_M)
        {
            this->way.push_back(place);
        }

        this->addToMap();
    }

    /* Perception keeps its map to itself: this is the same, made again from the
     * scans, where it says that the robot was. */
    void addToMap()
    {
        PROFILE_SCOPE("foxglove/map");

        if (!this->scan || this->scan->stamp_ns != this->pose.stamp_ns ||
            !this->pose.is_tracking)
        {
            return;
        }

        const Eigen::Isometry3f base_from_lidar =
            this->robot.lidar_mount().cast<float>();
        const Eigen::AlignedBox3f own_body =
            this->robot.own_body().cast<float>();
        perception::Points points;

        for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
        {
            const Eigen::Vector3f point =
                base_from_lidar * lidar::pointOf(*this->scan, beam);
            if (this->scan->isSolid(beam) && !own_body.contains(point))
            {
                points.push_back(point);
            }
        }

        this->map.addScan(this->pose.odom_from_base, points);
        this->map_picture.draw(
            this->nowNs(),
            [this]()
            { return foxglove::drawMap(this->map, this->pose.stamp_ns); });
    }

    void takeMotors(const MotorStates& states)
    {
        this->sendFrames({foxglove::hopperFrame(
            this->robot,
            hopperAngle(this->robot, states),
            states.stamp_ns)});

        double supply_a = 0.;

        for (size_t i = 0; i < NUM_MOTORS; i++)
        {
            const MotorState& motor = states.motors[i];
            supply_a += std::abs(motor.supply_current_a);
            this->faults[i].draw(
                this->nowNs(),
                [&motor]() { return toText(foxglove::describeFaults(motor)); });
        }

        this->supply_picture.draw(
            this->nowNs(),
            [supply_a]() { return toNumber(supply_a); });
        this->power_picture.draw(
            this->nowNs(),
            [supply_a, &states]()
            { return toNumber(supply_a * states.bus_voltage_v); });
    }

    void takeAutonomy(const AutonomyStateMsg& autonomy)
    {
        this->autonomy = autonomy;
        this->route_picture.draw(
            this->nowNs(),
            [&autonomy]() { return foxglove::drawRoute(autonomy); });

        const std::string text =
            foxglove::describeOperation(this->control, autonomy);
        this->operation_picture.draw(
            this->nowNs(),
            [&text]() { return toText(text); });
        this->thoughts_picture.draw(
            this->nowNs(),
            [&text, this]()
            { return foxglove::drawThoughts(text, this->nowNs()); });
    }

    void takeTruth(const perception::PoseEstimate& truth)
    {
        this->sendFrames({foxglove::toFrame(
            "map",
            "true_base_link",
            truth.odom_from_base,
            truth.stamp_ns)});
        this->truth_picture.draw(
            this->nowNs(),
            [this]()
            { return foxglove::drawTrueRobot(this->robot, this->nowNs()); });
    }

    /* Again and again, for whoever begins to look later. */
    void drawWhatStays()
    {
        const int64_t now_ns = this->nowNs();
        this->arena_picture.draw(
            now_ns,
            [this, now_ns]()
            { return foxglove::drawArena(this->arena, now_ns); });
        this->robot_picture.draw(
            now_ns,
            [this, now_ns]()
            { return foxglove::drawRobot(this->robot, now_ns); });
        this->way_picture.draw(
            now_ns,
            [this, now_ns]() { return foxglove::drawWay(this->way, now_ns); });
    }

    void sendFrames(std::vector<foxglove::TransformMsg> frames)
    {
        foxglove::FramesMsg msg;
        msg.transforms = std::move(frames);
        this->frames_pub->publish(msg);
    }

    static TextMsg toText(const std::string& text)
    {
        TextMsg msg;
        msg.data = text;
        return msg;
    }
    static NumberMsg toNumber(double number)
    {
        NumberMsg msg;
        msg.data = static_cast<float>(number);
        return msg;
    }

protected:
    perception::SparseMap map;
    std::optional<lidar::Scan> scan;
    perception::PoseEstimate pose;
    std::vector<Eigen::Vector3d> way;
    ControlStateMsg control;
    AutonomyStateMsg autonomy;

    Picture<foxglove::CloudMsg> scan_picture{*this, "/foxglove/scan", 10.};
    Picture<foxglove::ImageMsg> range_picture{*this, "/foxglove/range", 10.};
    Picture<foxglove::CloudMsg> map_picture{*this, "/foxglove/map", 1.};
    Picture<foxglove::CloudMsg> ground_picture{*this, "/foxglove/ground", 4.};
    Picture<foxglove::PathMsg> route_picture{*this, "/foxglove/route", 4.};
    Picture<foxglove::MarkersMsg> way_picture{*this, "/foxglove/way", 1.};
    Picture<foxglove::MarkersMsg> arena_picture{*this, "/foxglove/arena", 1.};
    Picture<foxglove::MarkersMsg> robot_picture{*this, "/foxglove/robot", 1.};
    Picture<foxglove::MarkersMsg> truth_picture{*this, "/foxglove/truth", 1.};
    Picture<foxglove::MarkersMsg> thoughts_picture{
        *this,
        "/foxglove/thoughts",
        4.};
    Picture<TextMsg> operation_picture{*this, "/foxglove/operation", 20.};
    Picture<NumberMsg> supply_picture{*this, "/foxglove/supply_a", 20.};
    Picture<NumberMsg> power_picture{*this, "/foxglove/power_w", 20.};
    std::vector<Picture<TextMsg>> faults;

    rclcpp::Publisher<foxglove::FramesMsg>::SharedPtr frames_pub{
        this->create_publisher<foxglove::FramesMsg>(
            "/tf",
            rclcpp::QoS{100}.reliable())};
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subscriptions;
    rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::FoxgloveNode>(argc, argv);
}
