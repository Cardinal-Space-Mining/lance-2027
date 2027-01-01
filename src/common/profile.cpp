// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "common/profile.hpp"

#include <algorithm>
#include <cstdio>
#include <functional>
#include <mutex>
#include <thread>


namespace lance::profile
{

std::atomic<bool> is_enabled{false};

namespace
{

struct StageData
{
    std::string name;
    std::vector<float> times_ms;
};

// Only touched while profiling is on, so a plain mutex will do
std::mutex mutex;
std::vector<StageData> stages;
std::FILE* trace_file{nullptr};
bool is_first_event{true};

size_t registerStage(const char* name)
{
    std::scoped_lock lock{mutex};
    stages.push_back({name, {}});
    return stages.size() - 1;
}

}  // namespace


Stage::Stage(const char* name) : index{registerStage(name)} {}

void Stage::add(
    std::chrono::steady_clock::time_point begin,
    std::chrono::steady_clock::time_point end)
{
    using Micros = std::chrono::duration<double, std::micro>;
    const double took_us = Micros(end - begin).count();

    std::scoped_lock lock{mutex};
    stages[this->index].times_ms.push_back(static_cast<float>(took_us / 1000.));

    if (trace_file)
    {
        std::fprintf(
            trace_file,
            "%s{\"name\":\"%s\",\"ph\":\"X\",\"ts\":%.1f,\"dur\":%.1f,"
            "\"pid\":1,\"tid\":%zu}",
            is_first_event ? "" : ",\n",
            stages[this->index].name.c_str(),
            Micros(begin.time_since_epoch()).count(),
            took_us,
            std::hash<std::thread::id>{}(std::this_thread::get_id()) % 10000);
        is_first_event = false;
    }
}

std::vector<StageSummary> takeSummary()
{
    std::vector<StageSummary> summaries;
    std::scoped_lock lock{mutex};

    for (StageData& stage : stages)
    {
        if (stage.times_ms.empty())
        {
            continue;
        }

        StageSummary summary;
        summary.name = stage.name;
        summary.num_calls = static_cast<uint32_t>(stage.times_ms.size());

        for (const float time_ms : stage.times_ms)
        {
            summary.total_ms += time_ms;
        }

        const auto middle = stage.times_ms.begin() + stage.times_ms.size() / 2;
        std::nth_element(stage.times_ms.begin(), middle, stage.times_ms.end());
        summary.median_ms = *middle;
        summary.slowest_ms =
            *std::max_element(stage.times_ms.begin(), stage.times_ms.end());
        stage.times_ms.clear();
        summaries.push_back(summary);
    }

    std::sort(
        summaries.begin(),
        summaries.end(),
        [](const StageSummary& a, const StageSummary& b)
        { return a.total_ms > b.total_ms; });
    return summaries;
}

void startTrace(const std::string& file)
{
    stopTrace();
    std::scoped_lock lock{mutex};
    trace_file = std::fopen(file.c_str(), "w");
    is_first_event = true;

    if (trace_file)
    {
        std::fputs("[\n", trace_file);
    }
}

void stopTrace()
{
    std::scoped_lock lock{mutex};

    if (trace_file)
    {
        std::fputs("\n]\n", trace_file);
        std::fclose(trace_file);
        trace_file = nullptr;
    }
}

}  // namespace lance::profile
