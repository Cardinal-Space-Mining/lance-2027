// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Runs the pipeline on live data. On the robot it is what autonomy drives by.
// Mission control runs the same program on the scans that come over the radio,
// for the driver's view: launch renames its topics to /station/perception.

#include <sensor_msgs/msg/imu.hpp>

#include <lance_msgs/srv/reset.hpp>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "perception/pipeline.hpp"


namespace lance
{

using ImuMsg = sensor_msgs::msg::Imu;

class PerceptionNode : public NodeBase
{
    using Reset = lance_msgs::srv::Reset;

public:
    PerceptionNode() : NodeBase{"perception"}
    {
        ParamSet set;
        this->params.describe(set);
        this->loadParams(set);
        this->pipeline =
            std::make_unique<perception::Pipeline>(this->robot, this->params);

        this->pose_pub = this->create_publisher<PoseEstimateMsg>(
            topics::PERCEPTION_POSE,
            topics::newest());
        this->terrain_pub = this->create_publisher<TerrainGridMsg>(
            topics::PERCEPTION_TERRAIN,
            topics::newest());

        this->scan_sub = this->create_subscription<LidarScanMsg>(
            topics::LIDAR_SCAN,
            topics::newest(),
            [this](const LidarScanMsg& msg) { this->takeScan(fromMsg(msg)); });
        this->motors_sub = this->create_subscription<MotorStatesMsg>(
            topics::MOTOR_STATES,
            topics::newest(),
            [this](const MotorStatesMsg& msg)
            { this->pipeline->addMotors(fromMsg(msg)); });
        this->imu_sub = this->create_subscription<ImuMsg>(
            topics::LIDAR_IMU,
            topics::every(),
            [this](const ImuMsg& msg)
            { this->pipeline->addOrientation(fromMsg(msg.orientation)); });
        this->reset_srv = this->create_service<Reset>(
            topics::PERCEPTION_RESET,
            [this](
                const Reset::Request::SharedPtr request,
                Reset::Response::SharedPtr response)
            { this->reset(*request, *response); });
        this->watch_timer = this->every(0.5, [this]() { this->watch(); });
    }

protected:
    void takeScan(const lidar::Scan& scan)
    {
        this->pipeline->addScan(scan);
        this->last_scan_s = this->now().seconds();
        this->pose_pub->publish(toMsg(this->pipeline->pose()));

        if (++this->num_scans % SCANS_PER_GRID == 0)
        {
            TerrainGridMsg msg = toMsg(this->pipeline->terrain());
            msg.header.stamp = toStamp(scan.stamp_ns);
            this->terrain_pub->publish(msg);
        }
    }

    void reset(const Reset::Request& request, Reset::Response& response)
    {
        const bool is_all = request.part == Reset::Request::ALL;
        if (is_all || request.part == Reset::Request::MAP)
        {
            this->pipeline->resetMap();
        }
        if (is_all || request.part == Reset::Request::ODOMETRY)
        {
            this->pipeline->resetOdometry();
        }

        response.success = true;
        LOG_INFO("perception", "reset of part {}", request.part);
    }

    void watch()
    {
        const double age_s = this->now().seconds() - this->last_scan_s;
        if (age_s > 1.)
        {
            this->setStatus(Health::Error, "no LiDAR scans");
        }
        else
        {
            this->setStatus(
                Health::Warning,
                "placeholder odometry and map (src/perception/README.md)");
        }
    }

protected:
    static constexpr int SCANS_PER_GRID = 5;  // 4 Hz

    perception::PerceptionParams params;
    std::unique_ptr<perception::Pipeline> pipeline;
    double last_scan_s{0.};
    int num_scans{0};

    rclcpp::Publisher<PoseEstimateMsg>::SharedPtr pose_pub;
    rclcpp::Publisher<TerrainGridMsg>::SharedPtr terrain_pub;
    rclcpp::Subscription<LidarScanMsg>::SharedPtr scan_sub;
    rclcpp::Subscription<MotorStatesMsg>::SharedPtr motors_sub;
    rclcpp::Subscription<ImuMsg>::SharedPtr imu_sub;
    rclcpp::Service<Reset>::SharedPtr reset_srv;
    rclcpp::TimerBase::SharedPtr watch_timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::PerceptionNode>(argc, argv);
}
