// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The one way to log, in every module, with or without ROS.
//
//   LOG_INFO("odometry", "tracking again after {:.1f} s", lost_s);
//   LOG_WARN_EVERY(5.0, "link", "no frame for {} ms", age_ms);
//
// The first argument is the module. How much each module says is set in
// config/modes.yaml, nowhere else. A line below its module's level costs one
// comparison: its text is never made.

#pragma once

#include <atomic>
#include <chrono>
#include <format>
#include <string>
#include <string_view>


namespace lance::log
{

enum class Level : int
{
    Debug = 0,
    Info = 1,
    Warn = 2,
    Error = 3
};

/* Where finished lines go. The default writes to stderr; nodes send them to
 * ROS as well, so that they are recorded (common/ros/node_base.cpp). */
using Sink = void (*)(Level, std::string_view module, std::string_view text);
void setSink(Sink sink);

/* "warn", or per module: "warn,odometry=debug,link=info". */
void setLevels(const std::string& levels);
bool isEnabled(Level level, std::string_view module);
void write(Level level, std::string_view module, std::string_view text);

/* Lets one caller through every `seconds`; used by the _EVERY macros. */
class Throttle
{
public:
    bool pass(double seconds);

protected:
    std::atomic<int64_t> next_ns{0};
};

}  // namespace lance::log


#define LANCE_LOG(level, module, ...)                                   \
    do                                                                  \
    {                                                                   \
        if (lance::log::isEnabled(level, module))                       \
        {                                                               \
            lance::log::write(level, module, std::format(__VA_ARGS__)); \
        }                                                               \
    } while (false)

#define LOG_DEBUG(module, ...)                               \
    LANCE_LOG(lance::log::Level::Debug, module, __VA_ARGS__)
#define LOG_INFO(module, ...)                               \
    LANCE_LOG(lance::log::Level::Info, module, __VA_ARGS__)
#define LOG_WARN(module, ...)                               \
    LANCE_LOG(lance::log::Level::Warn, module, __VA_ARGS__)
#define LOG_ERROR(module, ...)                               \
    LANCE_LOG(lance::log::Level::Error, module, __VA_ARGS__)

#define LOG_WARN_EVERY(seconds, module, ...)   \
    do                                         \
    {                                          \
        static lance::log::Throttle throttle_; \
        if (throttle_.pass(seconds))           \
        {                                      \
            LOG_WARN(module, __VA_ARGS__);     \
        }                                      \
    } while (false)
