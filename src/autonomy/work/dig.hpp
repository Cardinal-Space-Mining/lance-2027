// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Digs along a strip from where the robot stands: scoops into the ground, creep
// ahead until the hopper is full or the strip ends, and out again. The recipe is
// Brandon's, of the hands-free program.

#pragma once

#include <string>

#include "autonomy/follower/stuck.hpp"
#include "autonomy/work/strips.hpp"


namespace lance::autonomy
{

struct DriveParams;

class Dig : public Task
{
public:
    Dig(double time_limit_s,
        const DigParams& params,
        const DriveParams& drive) :
        Task{TaskKind::Dig, time_limit_s},
        params{params},
        drive{drive}
    {
    }

public:
    /* Done with any load, also a small one: then it says why. */
    Step step(const Situation& now) override;

protected:
    enum class Stage : uint8_t
    {
        Begin,
        Lowering,
        Digging,
        Freeing,
        Raising
    };

    void begin(const Situation& now);
    void enter(Stage stage, const Situation& now);

    void lower(const Situation& now, Step& step);
    void creep(const Situation& now, Step& step);
    void freeChain(const Situation& now, Step& step);
    void raise(const Situation& now, Step& step);
    void endStrip(const Situation& now, const std::string& why);

    double depthOf(const Situation& now) const;

protected:
    const DigParams& params;
    const DriveParams& drive;

    Stage stage{Stage::Begin};
    double stage_began_s{0.};
    std::string why_over;

    Pose2 line;  // in odom, from where it began
    double length_m{0.};
    double deepest_m{0.};
    double deepest_s{0.};
    double angle_when_jammed_rad{0.};
    int num_jams{0};
    bool is_chain_off{false};
    StuckWatch stuck;
};

}  // namespace lance::autonomy
