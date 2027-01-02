// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/work/strips.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

static constexpr double STEP_M = 0.05;
static constexpr double LITRES_PER_M3 = 1000.;


void DigParams::describe(ParamSet& set)
{
    set.add("depth_m", this->depth_m, 0.01, 0.1, "How deep it digs");
    set.add(
        "speed_mps",
        this->speed_mps,
        0.01,
        0.2,
        "How fast it creeps along. The scoops don't bring up more if it is "
        "faster");
    set.add(
        "wanted_kg",
        this->wanted_kg,
        5.,
        60.,
        "The load with which it goes to the berm");
    set.add(
        "kept_kg_per_l",
        this->kept_kg_per_l,
        0.1,
        2.,
        "What a litre of ground in front of the scoops brings, to compare "
        "strips");
    set.add("longest_m", this->longest_m, 0.3, 6., "No strip is longer");
    set.add(
        "s_per_missing_kg",
        this->s_per_missing_kg,
        0.,
        30.,
        "So much further it goes for a strip that brings a kilogram more");
}

Strips::Strips(
    const Situation& now,
    const DigParams& params,
    const Pace& pace,
    const PlannerParams& planner) :
    now{now},
    params{params},
    pace{pace},
    odom_from_map{toPose2(now.pose.map_from_odom.inverse())},
    robot_at{toPose2(now.pose.map_from_odom * now.pose.odom_from_base)},
    ground{
        *now.terrain,
        now.robot,
        toPose2(now.pose.odom_from_base),
        planner.room_m,
        planner.clearance_m,
        false}
{
}

std::optional<Strip> Strips::best(const std::vector<Pose2>& failed) const
{
    constexpr double GRID_M = 0.1;
    constexpr double TOO_CLOSE_M = 0.25;
    constexpr int NUM_HEADINGS = 16;
    constexpr double WORTH_IT_KG = 5.;

    const Zone& zone = this->now.arena.excavation;
    std::optional<Strip> best;
    double best_s = 0.;

    const auto tryFrom = [&](const Pose2& start)
    {
        const bool has_failed = std::ranges::any_of(
            failed,
            [&start](const Pose2& other)
            {
                return std::hypot(
                           start.x_m - other.x_m,
                           start.y_m - other.y_m) < TOO_CLOSE_M;
            });
        if (has_failed || !this->isWholeInZone(start) ||
            !this->canStandAt(start))
        {
            return;
        }

        const Strip strip = this->from(start);
        const double strip_s = this->secondsFor(strip);
        if (strip.soil_kg > WORTH_IT_KG && (!best || strip_s < best_s))
        {
            best = strip;
            best_s = strip_s;
        }
    };

    for (double x_m = zone.min_x_m; x_m <= zone.max_x_m; x_m += GRID_M)
    {
        for (double y_m = zone.min_y_m; y_m <= zone.max_y_m; y_m += GRID_M)
        {
            for (int i = 0; i < NUM_HEADINGS; i++)
            {
                tryFrom({x_m, y_m, wrapAngle(i * TWO_PI / NUM_HEADINGS)});
            }
        }
    }

    return best;
}

Strip Strips::from(const Pose2& start) const
{
    Strip strip{.start = start};

    while (strip.length_m < this->params.longest_m &&
           strip.soil_kg < this->params.wanted_kg)
    {
        const Pose2 next = compose(start, {strip.length_m + STEP_M, 0., 0.});
        if (!this->areScoopsInZone(next) || !this->canStandAt(next))
        {
            break;
        }

        const std::optional<double> kg_per_m = this->soilKgPerM(next);
        if (!kg_per_m)
        {
            break;
        }

        strip.length_m += STEP_M;
        strip.soil_kg += *kg_per_m * STEP_M;
    }

    strip.soil_kg = std::min(strip.soil_kg, this->params.wanted_kg);
    return strip;
}


Pose2 Strips::inOdom(const Pose2& on_map) const
{
    return compose(this->odom_from_map, on_map);
}

bool Strips::canStandAt(const Pose2& on_map) const
{
    return this->ground.isFree(this->now.robot, this->inOdom(on_map));
}

bool Strips::areScoopsInZone(const Pose2& on_map) const
{
    const OutlineSection& digger = this->now.robot.outline.back();
    const auto isIn = [&](double left_m)
    {
        const Pose2 corner = compose(on_map, {digger.front_x_m, left_m, 0.});
        return this->now.arena.excavation.contains(corner.x_m, corner.y_m);
    };

    return isIn(digger.half_width_m) && isIn(-digger.half_width_m);
}

/* Guidebook 16.5.3 counts a cycle when the robot is back in the zone. Strictly
 * read that is all of it. */
bool Strips::isWholeInZone(const Pose2& on_map) const
{
    return std::ranges::all_of(
        this->now.robot.outline,
        [&](const OutlineSection& section)
        {
            const auto isIn = [&](double x_m, double y_m)
            {
                const Pose2 corner = compose(on_map, {x_m, y_m, 0.});
                return this->now.arena.excavation.contains(
                    corner.x_m,
                    corner.y_m);
            };

            return isIn(section.rear_x_m, section.half_width_m) &&
                   isIn(section.rear_x_m, -section.half_width_m) &&
                   isIn(section.front_x_m, section.half_width_m) &&
                   isIn(section.front_x_m, -section.half_width_m);
        });
}

/* The layer between the ground ahead and how deep the scoops reach below the
 * tracks. Where it dug before, less is left. */
std::optional<double> Strips::soilKgPerM(const Pose2& on_map) const
{
    constexpr double MAX_TILT_M = 0.06;  // one track in an old trench
    constexpr double MAX_LAYER_M = 0.12;

    const RobotModel& robot = this->now.robot;
    const Pose2 pose = this->inOdom(on_map);
    const double track_m = robot.track_separation_m / 2.;
    const double scoops_x_m =
        robot.hopper_lift.hinge.x_m + robot.hopper_lift.lower_wheel.x_m;

    const std::optional<double> left = this->heightAt(pose, 0., track_m);
    const std::optional<double> right = this->heightAt(pose, 0., -track_m);
    const std::optional<double> ahead = this->heightAt(pose, scoops_x_m, 0.);
    double layer_m = this->params.depth_m;

    if (left && right && std::abs(*left - *right) > MAX_TILT_M)
    {
        return {};
    }
    if (left && right && ahead)
    {
        layer_m = std::clamp(
            *ahead - (*left + *right) / 2. + this->params.depth_m,
            0.,
            MAX_LAYER_M);
    }

    return layer_m * robot.trencher_width_m * LITRES_PER_M3 *
           this->params.kept_kg_per_l;
}

std::optional<double>
    Strips::heightAt(const Pose2& in_odom, double ahead_m, double left_m) const
{
    constexpr double REACH_M = 0.1;

    const perception::TerrainGrid& grid = *this->now.terrain;
    double sum_mm = 0.;
    int num_known = 0;

    for (double x_m = -REACH_M; x_m <= REACH_M; x_m += STEP_M)
    {
        const Pose2 point = compose(in_odom, {ahead_m + x_m, left_m, 0.});
        const int64_t cell = grid.cellAt({point.x_m, point.y_m});

        if (cell >= 0 && grid.height_mm[static_cast<size_t>(cell)] !=
                             perception::HEIGHT_UNKNOWN)
        {
            sum_mm += grid.height_mm[static_cast<size_t>(cell)];
            num_known++;
        }
    }

    return num_known > 0 ? std::optional{sum_mm / num_known / 1000.}
                         : std::nullopt;
}

double Strips::secondsFor(const Strip& strip) const
{
    const Zone& berm = this->now.arena.berm;
    const Pose2 end = compose(strip.start, {strip.length_m, 0., 0.});
    const double way_m = std::hypot(
                             strip.start.x_m - this->robot_at.x_m,
                             strip.start.y_m - this->robot_at.y_m) +
                         std::hypot(
                             (berm.min_x_m + berm.max_x_m) / 2. - end.x_m,
                             (berm.min_y_m + berm.max_y_m) / 2. - end.y_m);
    const double turn_rad = std::abs(
        wrapAngle(strip.start.heading_rad - this->robot_at.heading_rad));

    return way_m / this->pace.speed_mps +
           turn_rad / this->pace.turn_rate_radps +
           strip.length_m / this->params.speed_mps +
           (this->params.wanted_kg - strip.soil_kg) *
               this->params.s_per_missing_kg;
}

}  // namespace lance::autonomy
