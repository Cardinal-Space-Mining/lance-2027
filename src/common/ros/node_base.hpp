// Cardinal Space Mining Club, LANCE 2027. MIT license.

// What every node has in common, so that none of them has to think of it:
// parameters, status, logging to the recording, profiling, debug topics.

#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <lance_msgs/msg/node_status.hpp>
#include <lance_msgs/msg/profile_report.hpp>

#include "common/params.hpp"
#include "common/ros/topics.hpp"
#include "robot/arena.hpp"
#include "robot/robot_model.hpp"


namespace lance
{

using NodeStatusMsg = lance_msgs::msg::NodeStatus;
using ProfileReportMsg = lance_msgs::msg::ProfileReport;

enum class Health : uint8_t
{
    Ok = 0,
    Warning = 1,
    Error = 2
};

class NodeBase : public rclcpp::Node
{
public:
    explicit NodeBase(const std::string& name);

protected:
    /* Gives a module's parameters the values from the launch. Throws, and so
     * ends the program, if one is outside its limits. */
    void loadParams(ParamSet& set);

    /* Say how the node is doing; repeat it as often as you like. */
    void setStatus(Health health, const std::string& reason = "");

    /* Runs on the robot's clock, or on recorded or simulated time. */
    rclcpp::TimerBase::SharedPtr every(
        double period_s,
        std::function<void()> callback);

    /* Publishes /debug/<node>/<name>, only if mode:=test and somebody
     * listens. Otherwise `make` isn't even called. Never sent by radio. */
    template<typename Message>
    void debug(const std::string& name, const std::function<Message()>& make)
    {
        if (!this->is_testing)
        {
            return;
        }

        std::shared_ptr<rclcpp::PublisherBase>& publisher =
            this->debug_publishers[name];
        if (!publisher)
        {
            publisher = this->create_publisher<Message>(
                std::string{"/debug/"} + this->get_name() + "/" + name,
                topics::newest());
        }
        if (publisher->get_subscription_count() > 0)
        {
            std::static_pointer_cast<rclcpp::Publisher<Message>>(publisher)
                ->publish(make());
        }
    }

protected:
    const RobotModel& robot;
    const Arena& arena;
    const bool is_testing;

private:
    void publishStatus();
    void publishProfile();
    void endWithLaunch();
    std::string declareText(const std::string& name, const std::string& value);

private:
    rclcpp::Publisher<NodeStatusMsg>::SharedPtr status_pub;
    rclcpp::Publisher<ProfileReportMsg>::SharedPtr profile_pub;
    rclcpp::TimerBase::SharedPtr status_timer;
    std::map<std::string, std::shared_ptr<rclcpp::PublisherBase>>
        debug_publishers;

    Health health{Health::Ok};
    std::string reason;
    double last_cpu_s{0.};
    const pid_t launch;  // 0: started by hand
};

/* The main() of every node. Anything thrown ends up in the log. */
template<typename NodeType>
int runNode(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int result = 0;

    try
    {
        rclcpp::spin(std::make_shared<NodeType>());
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(rclcpp::get_logger("main"), "%s", error.what());
        result = 1;
    }

    rclcpp::shutdown();
    return result;
}

}  // namespace lance
