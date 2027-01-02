// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Publishes /lidar/scan (20 Hz) and /lidar/imu (100 Hz).

#include <memory>
#include <optional>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "lidar/bench_scan.hpp"
#include "lidar/filters/dust.hpp"
#include "lidar/filters/ghost_filter.hpp"
#include "lidar/sick/driver.hpp"


namespace lance
{

struct LidarParams
{
    std::string source{"sensor"};
    std::string address{"10.11.11.3"};
    std::string ghost_weights;
    lidar::DustParams dust;

    void describe(ParamSet& set)
    {
        set.add(
            "source",
            this->source,
            "'sensor', 'sim' for the simulator's, or 'bench' for an invented flat "
            "arena");
        set.add("address", this->address, "The sensor's network address");
        set.add(
            "ghost_weights",
            this->ghost_weights,
            "File of the ghost filter. Empty: ghosts aren't marked");
        set.addGroup("dust", this->dust);
    }
};

class LidarNode : public NodeBase
{
public:
    LidarNode() : NodeBase{"lidar"}
    {
        ParamSet set;
        this->params.describe(set);
        this->loadParams(set);

        this->scan_pub = this->create_publisher<LidarScanMsg>(
            topics::LIDAR_SCAN,
            topics::newest());
        this->imu_pub =
            this->create_publisher<ImuMsg>(topics::LIDAR_IMU, topics::every());

        if (this->params.source == "bench")
        {
            this->motors_sub = this->create_subscription<MotorStatesMsg>(
                topics::MOTOR_STATES,
                topics::newest(),
                [this](const MotorStatesMsg& msg)
                { this->moveBench(fromMsg(msg)); });
            this->timer = this->every(
                lidar::TURN_TIME_S,
                [this]() { this->publishBench(); });
        }
        else if (this->params.source == "sim")
        {
            this->loadGhostFilter();
            this->sim_sub = this->create_subscription<LidarScanMsg>(
                topics::SIM_SCAN,
                topics::newest(),
                [this](const LidarScanMsg& msg)
                { this->publishScan(fromMsg(msg)); });
        }
        else
        {
            this->loadGhostFilter();
            this->driver = std::make_unique<lidar::sick::Driver>(
                this->params.address,
                [this](const lidar::Scan& scan) { this->publishScan(scan); },
                [this](const lidar::ImuSample& sample)
                { this->imu_pub->publish(toMsg(sample)); },
                lidar::sick::Driver::Ports{});
            this->timer = this->create_wall_timer(
                std::chrono::milliseconds{200},
                [this]() { this->watchSensor(); });
        }
    }

protected:
    void moveBench(const MotorStates& states)
    {
        const double per_turn_m = this->robot.tracks.metresPerMotorTurn();
        const double left_m =
            states.motors[TRACK_LEFT].velocity_rps * per_turn_m * 0.05;
        const double right_m =
            states.motors[TRACK_RIGHT].velocity_rps * per_turn_m * 0.05;
        this->bench_pose = compose(
            this->bench_pose,
            {(left_m + right_m) / 2.,
             0.,
             (right_m - left_m) / this->robot.track_separation_m});
    }

    void publishBench()
    {
        PROFILE_SCOPE("lidar/bench");
        const int64_t now_ns = this->now().nanoseconds();
        this->scan_pub->publish(toMsg(
            lidar::makeBenchScan(
                this->robot,
                this->arena,
                this->bench_pose,
                now_ns)));

        for (int i = 0; i < 5; i++)
        {
            // As the real one: how the sensor itself is turned
            const Eigen::Quaterniond turn{
                Eigen::AngleAxisd{
                                  this->bench_pose.heading_rad,
                                  Eigen::Vector3d::UnitZ()}
                *
                this->robot.lidar_mount().linear()
            };
            this->imu_pub->publish(toMsg(
                lidar::ImuSample{
                    .stamp_ns = now_ns + i * 10'000'000LL,
                    .acceleration_mps2 =
                        turn.inverse() * Eigen::Vector3d{0., 0., 9.81},
                    .orientation = turn
            }));
        }
    }

    /* The robot runs without it, only with a few false returns. */
    void loadGhostFilter()
    {
        if (this->params.ghost_weights.empty())
        {
            return;
        }

        try
        {
            this->ghost_filter.emplace(this->params.ghost_weights);
        }
        catch (const std::exception& error)
        {
            LOG_WARN(
                "lidar",
                "ghosts aren't marked: {}. `pixi run data get robot` fetches "
                "the weights",
                error.what());
        }
    }

    /* From the sensor it comes on the driver's thread. */
    void publishScan(lidar::Scan scan)
    {
        if (this->ghost_filter)
        {
            PROFILE_SCOPE("lidar/ghosts");
            this->ghost_filter->mark(scan);
        }

        lidar::markDust(scan, this->params.dust);
        this->scan_pub->publish(toMsg(scan));
    }

    void watchSensor()
    {
        using Phase = lidar::sick::Driver::Phase;
        const lidar::sick::Driver::State state = this->driver->state();
        this->setStatus(
            state.phase == Phase::Failed ? Health::Error
            : state.problem.empty()      ? Health::Ok
                                         : Health::Warning,
            state.problem);

        const auto& now = state.counts;
        const auto& before = this->reported_counts;
        if (now.lost_telegrams != before.lost_telegrams ||
            now.missed_turns != before.missed_turns)
        {
            LOG_WARN_EVERY(
                5.,
                "lidar",
                "since the start {} telegrams lost: {} of {} turns have gaps, "
                "{} are missing",
                now.lost_telegrams,
                now.incomplete_turns,
                now.turns,
                now.missed_turns);
            this->reported_counts = now;
        }
    }

protected:
    LidarParams params;
    Pose2 bench_pose{1.5, 2.5, 0.};
    rclcpp::Publisher<LidarScanMsg>::SharedPtr scan_pub;
    rclcpp::Publisher<ImuMsg>::SharedPtr imu_pub;
    rclcpp::Subscription<MotorStatesMsg>::SharedPtr motors_sub;
    rclcpp::Subscription<LidarScanMsg>::SharedPtr sim_sub;
    rclcpp::TimerBase::SharedPtr timer;

    std::optional<lidar::GhostFilter> ghost_filter;
    lidar::sick::TurnAssembler::Counts reported_counts;
    std::unique_ptr<lidar::sick::Driver> driver;  // last: it uses the others
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::LidarNode>(argc, argv);
}
