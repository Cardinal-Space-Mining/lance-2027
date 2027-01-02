// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Runs the pipeline on live data. On the robot it is what autonomy drives by.
// Mission control runs the same program on the scans that come over the radio,
// for the driver's view: launch renames its topics to /station/perception.


#include <lance_msgs/srv/reset.hpp>

#include "common/log.hpp"
#include "common/profile.hpp"
#include "common/ros/convert.hpp"
#include "common/ros/node_base.hpp"
#include "perception/pipeline.hpp"


namespace lance
{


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
        this->imu_sub = this->create_subscription<ImuMsg>(
            topics::LIDAR_IMU,
            topics::every(),
            [this](const ImuMsg& msg)
            { this->pipeline->addImu(fromMsg(msg)); });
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

        if (this->pipeline->pose().is_tracking)
        {
            this->last_place_s = this->last_scan_s;
        }

        this->pose_pub->publish(toMsg(this->pipeline->pose()));

        if (this->pipeline->terrain().stamp_ns == scan.stamp_ns)
        {
            this->terrain_pub->publish(toMsg(this->pipeline->terrain()));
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
        if (is_all || request.part == Reset::Request::ALIGNMENT)
        {
            this->pipeline->resetAlignment();
        }

        response.success = true;
        LOG_INFO("perception", "reset of part {}", request.part);
    }

    void watch()
    {
        // A lost telegram leaves a scan now and then that can't be placed
        constexpr double PATIENCE_S = 0.5;

        const double now_s = this->now().seconds();
        const bool is_lost = now_s - this->last_place_s > PATIENCE_S;

        if (now_s - this->last_scan_s > 1.)
        {
            this->setStatus(Health::Error, "no LiDAR scans");
        }
        else if (is_lost && this->pipeline->isBlind())
        {
            this->setStatus(
                Health::Error,
                "the LiDAR is covered, or sees nothing but a wall");
        }
        else if (is_lost)
        {
            this->setStatus(Health::Error, "lost its place: no scan fits");
        }
        else
        {
            this->setStatus(Health::Ok);
        }
    }

protected:
    perception::PerceptionParams params;
    std::unique_ptr<perception::Pipeline> pipeline;
    double last_scan_s{0.};
    double last_place_s{0.};

    rclcpp::Publisher<PoseEstimateMsg>::SharedPtr pose_pub;
    rclcpp::Publisher<TerrainGridMsg>::SharedPtr terrain_pub;
    rclcpp::Subscription<LidarScanMsg>::SharedPtr scan_sub;
    rclcpp::Subscription<ImuMsg>::SharedPtr imu_sub;
    rclcpp::Service<Reset>::SharedPtr reset_srv;
    rclcpp::TimerBase::SharedPtr watch_timer;
};

}  // namespace lance

int main(int argc, char** argv)
{
    return lance::runNode<lance::PerceptionNode>(argc, argv);
}
