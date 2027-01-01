// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Named stop watches around the stages of a module:
//
//   void Mapping::insert(...)
//   {
//       PROFILE_SCOPE("mapping/insert");
//       ...
//
// Switched off (mode:=match) a scope costs one read of a flag. Switched on
// (mode:=test) every node publishes a ProfileReport once a second, and
// startTrace() writes each single call to a file for ui.perfetto.dev.

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>


namespace lance::profile
{

extern std::atomic<bool> is_enabled;

struct StageSummary
{
    std::string name;
    uint32_t num_calls{0};
    double median_ms{0.};
    double slowest_ms{0.};
    double total_ms{0.};
};

/* What happened since the last call, slowest stage first. */
std::vector<StageSummary> takeSummary();

void startTrace(const std::string& file);
void stopTrace();

/* One per PROFILE_SCOPE in the source, made the first time it runs. */
class Stage
{
public:
    explicit Stage(const char* name);
    void add(
        std::chrono::steady_clock::time_point begin,
        std::chrono::steady_clock::time_point end);

protected:
    const size_t index;
};

class Scope
{
public:
    explicit Scope(Stage& stage) :
        stage{is_enabled.load(std::memory_order_relaxed) ? &stage : nullptr}
    {
        if (this->stage)
        {
            this->begin = std::chrono::steady_clock::now();
        }
    }
    ~Scope()
    {
        if (this->stage)
        {
            this->stage->add(this->begin, std::chrono::steady_clock::now());
        }
    }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;

protected:
    Stage* stage;
    std::chrono::steady_clock::time_point begin;
};

}  // namespace lance::profile


#define LANCE_JOIN_(a, b) a##b
#define LANCE_JOIN(a, b)  LANCE_JOIN_(a, b)
#define PROFILE_SCOPE(name)                                          \
    static lance::profile::Stage LANCE_JOIN(stage_, __LINE__){name}; \
    const lance::profile::Scope LANCE_JOIN(scope_, __LINE__)         \
    {                                                                \
        LANCE_JOIN(stage_, __LINE__)                                 \
    }
