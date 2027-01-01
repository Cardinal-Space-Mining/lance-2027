// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "common/log.hpp"

#include <cstdio>
#include <map>
#include <mutex>
#include <sstream>


namespace lance::log
{

namespace
{

constexpr const char* LEVEL_NAMES[] = {"debug", "info", "warn", "error"};

void writeToStderr(Level level, std::string_view module, std::string_view text)
{
    std::fprintf(
        stderr,
        "[%s] %.*s: %.*s\n",
        LEVEL_NAMES[static_cast<int>(level)],
        static_cast<int>(module.size()),
        module.data(),
        static_cast<int>(text.size()),
        text.data());
}

Level parseLevel(const std::string& name)
{
    for (int i = 0; i < 4; i++)
    {
        if (name == LEVEL_NAMES[i])
        {
            return static_cast<Level>(i);
        }
    }

    return Level::Info;
}

std::atomic<Sink> active_sink{&writeToStderr};
std::atomic<int> default_level{static_cast<int>(Level::Info)};

// Set once at start-up, read by every thread
std::mutex module_levels_mutex;
std::map<std::string, Level, std::less<>> module_levels;
std::atomic<bool> has_module_levels{false};

}  // namespace


void setSink(Sink sink) { active_sink = sink ? sink : &writeToStderr; }

void setLevels(const std::string& levels)
{
    std::scoped_lock lock{module_levels_mutex};
    module_levels.clear();

    std::istringstream stream{levels};
    std::string part;
    while (std::getline(stream, part, ','))
    {
        const size_t equals = part.find('=');
        if (equals == std::string::npos)
        {
            default_level = static_cast<int>(parseLevel(part));
        }
        else
        {
            module_levels[part.substr(0, equals)] =
                parseLevel(part.substr(equals + 1));
        }
    }

    has_module_levels = !module_levels.empty();
}

bool isEnabled(Level level, std::string_view module)
{
    if (has_module_levels)
    {
        std::scoped_lock lock{module_levels_mutex};
        const auto found = module_levels.find(module);
        if (found != module_levels.end())
        {
            return level >= found->second;
        }
    }

    return static_cast<int>(level) >= default_level;
}

void write(Level level, std::string_view module, std::string_view text)
{
    active_sink.load()(level, module, text);
}

bool Throttle::pass(double seconds)
{
    const int64_t now_ns =
        std::chrono::steady_clock::now().time_since_epoch().count();
    int64_t next = this->next_ns.load();
    return now_ns >= next && this->next_ns.compare_exchange_strong(
                                 next,
                                 now_ns + static_cast<int64_t>(seconds * 1e9));
}

}  // namespace lance::log
