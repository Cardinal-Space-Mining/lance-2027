// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The start of a match: turning until the reflective boards are in sight, then
// going to where perception can measure them. Done once it knows its place.
//
// Nothing else may tell it where it is, least of all the walls (guidebook 16.3.2).

#pragma once

#include "autonomy/task.hpp"
#include "common/params.hpp"


namespace lance::autonomy
{

struct LocalizeParams
{
    double look_rate_radps{0.6};
    double turn_rate_radps{0.3};
    double speed_mps{0.12};
    double distance_m{1.05};

    void describe(ParamSet& set);
};

class Localize : public Task
{
public:
    Localize(double time_limit_s, const LocalizeParams& params) :
        Task{TaskKind::Localize, time_limit_s},
        params{params}
    {
    }

public:
    Step step(const Situation& now) override;

protected:
    void lookAround(const Situation& now, Step& step);
    void goToBoards(const Situation& now, Step& step);
    void follow(const Situation& now);

protected:
    const LocalizeParams& params;

    bool has_begun{false};
    double heading_rad{0.};
    double turned_rad{0.};
    double turned_when_seen_rad{0.};  // or at the start

    Eigen::Vector2d boards{0., 0.};  // from the robot
    double boards_seen_s{-1.};
    double arrived_s{-1.};
};

}  // namespace lance::autonomy
