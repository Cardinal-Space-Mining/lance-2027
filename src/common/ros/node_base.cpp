// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "common/ros/node_base.hpp"

#include <signal.h>
#include <sys/resource.h>

#include <cerrno>
#include <cstdlib>
#include <format>
#include <stdexcept>

#include "common/log.hpp"
#include "common/profile.hpp"


namespace lance
{

using NodeStatusMsg = lance_msgs::msg::NodeStatus;
using ProfileReportMsg = lance_msgs::msg::ProfileReport;
using ProfileStageMsg = lance_msgs::msg::ProfileStage;

namespace
{

constexpr double STATUS_PERIOD_S = 1.;

/* To the screen, and through /rosout into the recording. */
void logThroughRos(
    log::Level level,
    std::string_view module,
    std::string_view text)
{
    const rclcpp::Logger logger = rclcpp::get_logger(std::string{module});
    const std::string line{text};

    switch (level)
    {
        case log::Level::Debug:
            RCLCPP_DEBUG(logger, "%s", line.c_str());
            break;
        case log::Level::Info:
            RCLCPP_INFO(logger, "%s", line.c_str());
            break;
        case log::Level::Warn:
            RCLCPP_WARN(logger, "%s", line.c_str());
            break;
        case log::Level::Error:
            RCLCPP_ERROR(logger, "%s", line.c_str());
            break;
    }
}

double usedCpuS()
{
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
    return static_cast<double>(usage.ru_utime.tv_sec + usage.ru_stime.tv_sec) +
           static_cast<double>(
               usage.ru_utime.tv_usec + usage.ru_stime.tv_usec) *
               1e-6;
}

double mostMemoryMb()
{
    rusage usage{};
    getrusage(RUSAGE_SELF, &usage);
#ifdef __APPLE__
    return static_cast<double>(usage.ru_maxrss) / 1e6;  // bytes there
#else
    return static_cast<double>(usage.ru_maxrss) / 1e3;
#endif
}

/* Of launch/lance.launch.py, which says so in the environment. */
pid_t launchProcess()
{
    const char* const number = std::getenv("LANCE_LAUNCH");
    return number ? static_cast<pid_t>(std::atoi(number)) : 0;
}

}  // namespace


NodeBase::NodeBase(const std::string& name) :
    Node{name},
    robot{findRobot(this->declareText("robot", "lance2"))},
    arena{findArena(this->declareText("arena", "ksc"))},
    is_testing{this->declareText("mode", "test") == "test"},
    status_pub{this->create_publisher<NodeStatusMsg>(
        topics::NODE_STATUS,
        topics::every())},
    last_cpu_s{usedCpuS()},
    launch{launchProcess()}
{
    log::setSink(&logThroughRos);
    log::setLevels(this->declareText("log_levels", "info"));

    profile::is_enabled = this->is_testing;

    if (this->is_testing)
    {
        this->profile_pub = this->create_publisher<ProfileReportMsg>(
            topics::PROFILE,
            topics::every());
    }
    if (this->robot.is_draft)
    {
        LOG_WARN(name, "{} is a draft: not measured yet", this->robot.name);
    }

    this->status_timer = this->create_wall_timer(
        std::chrono::duration<double>{STATUS_PERIOD_S},
        [this]()
        {
            this->endWithLaunch();
            this->publishStatus();
            this->publishProfile();
        });
}

void NodeBase::loadParams(ParamSet& set)
{
    for (const Param& param : set.all())
    {
        rcl_interfaces::msg::ParameterDescriptor about;
        about.description = param.help;
        about.dynamic_typing = true;  // 1 is a fine value for a 1.0
        const rclcpp::ParameterValue value = this->declare_parameter(
            param.name,
            rclcpp::ParameterValue{},
            about);

        if (value.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET)
        {
            continue;  // the default in the code holds
        }

        const std::string problem =
            set.set(param.name, rclcpp::to_string(value));
        if (!problem.empty())
        {
            throw std::invalid_argument{problem};
        }

        LOG_INFO(this->get_name(), "{} = {}", param.name, param.toText());
    }
}

void NodeBase::setStatus(Health health, const std::string& reason)
{
    if (health == this->health && reason == this->reason)
    {
        return;
    }

    const bool is_new_state = health != this->health;
    this->health = health;
    this->reason = reason;

    if (is_new_state)
    {
        if (health == Health::Ok)
        {
            LOG_INFO(this->get_name(), "fine again");
        }
        else
        {
            LOG_WARN(this->get_name(), "{}", reason);
        }

        this->publishStatus();
    }
}

rclcpp::TimerBase::SharedPtr NodeBase::every(
    double period_s,
    std::function<void()> callback)
{
    return rclcpp::create_timer(
        this,
        this->get_clock(),
        rclcpp::Duration::from_seconds(period_s),
        std::move(callback));
}

void NodeBase::publishStatus()
{
    const double cpu_s = usedCpuS();
    NodeStatusMsg msg;
    msg.header.stamp = this->now();
    msg.node = this->get_name();
    msg.level = static_cast<uint8_t>(this->health);
    msg.reason = this->reason;
    msg.cpu_percent =
        static_cast<float>((cpu_s - this->last_cpu_s) / STATUS_PERIOD_S * 100.);
    msg.memory_mb = static_cast<float>(mostMemoryMb());
    this->last_cpu_s = cpu_s;
    this->status_pub->publish(msg);
}

/* A launch that is killed leaves its programs behind. They would go on driving
 * the robot, with nobody to stop them, beside those of the next launch. */
void NodeBase::endWithLaunch()
{
    if (this->launch != 0 && kill(this->launch, 0) != 0 && errno == ESRCH)
    {
        LOG_ERROR(this->get_name(), "the launch is gone, so this ends too");
        rclcpp::shutdown();
    }
}

void NodeBase::publishProfile()
{
    if (!this->profile_pub)
    {
        return;
    }

    ProfileReportMsg msg;
    msg.header.stamp = this->now();
    msg.node = this->get_name();

    for (const profile::StageSummary& summary : profile::takeSummary())
    {
        ProfileStageMsg stage;
        stage.name = summary.name;
        stage.calls = summary.num_calls;
        stage.median_ms = static_cast<float>(summary.median_ms);
        stage.slowest_ms = static_cast<float>(summary.slowest_ms);
        stage.share =
            static_cast<float>(summary.total_ms / 1000. / STATUS_PERIOD_S);
        msg.stages.push_back(stage);
    }

    this->profile_pub->publish(msg);
}

std::string NodeBase::declareText(
    const std::string& name,
    const std::string& value)
{
    return this->has_parameter(name)
               ? this->get_parameter(name).as_string()
               : this->declare_parameter<std::string>(name, value);
}

}  // namespace lance
