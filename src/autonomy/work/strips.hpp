// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Where to dig. A strip is a straight line that the robot drives with its scoops
// in the ground. What makes one good is Brandon's, of the hands-free program:
// room for the whole robot, soil that is still there, and a short way to it.

#pragma once

#include <optional>
#include <vector>

#include "autonomy/planner/ground.hpp"
#include "autonomy/planner/planner.hpp"
#include "autonomy/task.hpp"


namespace lance::autonomy
{

struct DigParams
{
    double depth_m{0.077};
    double speed_mps{0.05};
    double wanted_kg{45.};
    double kept_kg_per_l{0.6};
    double longest_m{3.};
    double s_per_missing_kg{5.};

    void describe(ParamSet& set);
};

struct Strip
{
    Pose2 start;  // of the robot, on the map
    double length_m{0.};
    double soil_kg{0.};  // what it should bring, up to what is wanted
};

/* The strips of one moment. */
class Strips
{
public:
    /* Needs a pose and a terrain grid. */
    Strips(
        const Situation& now,
        const DigParams& params,
        const Pace& pace,
        const PlannerParams& planner);

public:
    /* Nothing if the robot fits nowhere with a strip ahead. */
    std::optional<Strip> best(const std::vector<Pose2>& failed) const;
    /* As far as it goes straight on from a place. */
    Strip from(const Pose2& start) const;

protected:
    Pose2 inOdom(const Pose2& on_map) const;
    bool canStandAt(const Pose2& on_map) const;
    bool areScoopsInZone(const Pose2& on_map) const;
    bool isWholeInZone(const Pose2& on_map) const;

    /* None if one track would run in an old trench. */
    std::optional<double> soilKgPerM(const Pose2& on_map) const;
    /* Of the points beside each other that were seen. */
    std::optional<double> heightAt(
        const Pose2& in_odom,
        double ahead_m,
        double left_m) const;

    /* What a strip costs, with the way to it and from there to the berm. */
    double secondsFor(const Strip& strip) const;

protected:
    const Situation& now;
    const DigParams& params;
    const Pace& pace;
    const Pose2 odom_from_map;
    const Pose2 robot_at;  // on the map
    const Ground ground;
};

}  // namespace lance::autonomy
