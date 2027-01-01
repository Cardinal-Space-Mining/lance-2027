// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Publishes /lidar/scan (20 Hz) and /lidar/imu (100 Hz).

#include <sensor_msgs/msg/imu.hpp>

#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "lidar/bench_scan.hpp"


namespace lance
{

using ImuMsg = sensor_msgs::msg::Imu;

struct LidarParams
{
    std::string source{"sensor"};
    std::string address{"10.11.11.3"};

    void describe(ParamSet& set)
    {
        set.add(
            "source",
            this->source,
            "'sensor', or 'bench' for an invented flat arena");
        set.add("address", this->address, "The sensor's network address");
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
        else
        {
            this->setStatus(
                Health::Error,
                "the SICK driver isn't ported yet (src/lidar/README.md)");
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
            ImuMsg imu;
            imu.header.stamp = toStamp(now_ns + i * 10'000'000LL);
            imu.header.frame_id = "lidar_link";
            // As the real one: how the sensor itself is turned
            const Eigen::Quaterniond turn{
                Eigen::AngleAxisd{
                                  this->bench_pose.heading_rad,
                                  Eigen::Vector3d::UnitZ()}
                *
                this->robot.lidar_mount().linear()
            };
            imu.orientation.w = turn.w();
            imu.orientation.x = turn.x();
            imu.orientation.y = turn.y();
            imu.orientation.z = turn.z();
            imu.linear_acceleration.z = 9.81;
            this->imu_pub->publish(imu);
        }
    }

protected:
    LidarParams params;
    Pose2 bench_pose{1.5, 2.5, 0.};
    rclcpp::Publisher<LidarScanMsg>::SharedPtr scan_pub;
    rclcpp::Publisher<ImuMsg>::SharedPtr imu_pub;
    rclcpp::Subscription<MotorStatesMsg>::SharedPtr motors_sub;
    rclcpp::TimerBase::SharedPtr timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::LidarNode>(argc, argv);
}
