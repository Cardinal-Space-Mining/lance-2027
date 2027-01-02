// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/work/dump.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>

#include "autonomy/planner/ground.hpp"


namespace lance::autonomy
{

void DumpParams::describe(ParamSet& set)
{
    set.add(
        "lands_behind_m",
        this->lands_behind_m,
        0.3,
        1.5,
        "From the robot's middle back to where a load lands");
    set.add(
        "belt_m",
        this->belt_m,
        0.3,
        3.,
        "How far the belt runs to empty the hopper");
    set.add(
        "leave_m",
        this->leave_m,
        0.,
        1.,
        "How far it drives off the heap before it may turn");
    set.add("leave_speed_mps", this->leave_speed_mps, 0.02, 0.4, "How fast");
    set.add(
        "s_per_heap_m",
        this->s_per_heap_m,
        0.,
        2000.,
        "So much further it goes for a spot where the heap is a metre lower");
    set.add(
        "s_per_lost_load",
        this->s_per_lost_load,
        0.,
        1000.,
        "What a whole load beside the berm's box is worth");
}


// --- Where to ----------------------------------------------------------------

namespace
{

/* The highest within reach over what most of the construction zone is like. */
class Heaps
{
public:
    explicit Heaps(const Situation& now) :
        grid{*now.terrain},
        odom_from_map{toPose2(now.pose.map_from_odom.inverse())}
    {
        const Zone& zone = now.arena.construction;
        std::vector<int16_t> heights_mm;

        for (double x_m = zone.min_x_m; x_m < zone.max_x_m; x_m += STEP_M)
        {
            for (double y_m = zone.min_y_m; y_m < zone.max_y_m; y_m += STEP_M)
            {
                if (const auto height_mm = this->heightAt(x_m, y_m))
                {
                    heights_mm.push_back(*height_mm);
                }
            }
        }

        if (!heights_mm.empty())
        {
            const auto low = heights_mm.begin() +
                             static_cast<int64_t>(heights_mm.size() / 4);
            std::ranges::nth_element(heights_mm, low);
            this->ground_mm = *low;
        }
    }

    double heightOver(double x_m, double y_m) const
    {
        constexpr double REACH_M = 0.15;
        double highest_m = 0.;

        for (double dx_m = -REACH_M; dx_m <= REACH_M; dx_m += STEP_M)
        {
            for (double dy_m = -REACH_M; dy_m <= REACH_M; dy_m += STEP_M)
            {
                if (const auto height_mm =
                        this->heightAt(x_m + dx_m, y_m + dy_m))
                {
                    highest_m = std::max(
                        highest_m,
                        (*height_mm - this->ground_mm) / 1000.);
                }
            }
        }

        return highest_m;
    }

protected:
    static constexpr double STEP_M = 0.05;

    std::optional<int16_t> heightAt(double x_m, double y_m) const
    {
        const Pose2 place = compose(this->odom_from_map, {x_m, y_m, 0.});
        const int64_t cell = this->grid.cellAt({place.x_m, place.y_m});
        if (cell < 0)
        {
            return {};
        }

        const int16_t height_mm =
            this->grid.height_mm[static_cast<size_t>(cell)];
        return height_mm == perception::HEIGHT_UNKNOWN
                   ? std::nullopt
                   : std::optional{height_mm};
    }

protected:
    const perception::TerrainGrid& grid;
    const Pose2 odom_from_map;
    double ground_mm{0.};
};

}  // namespace


/* How much of a load that lands there ends up in the box, from 0 to 1. It spreads
 * like two bell curves: 15 cm along the robot and 21 across (LunaSIM, by Brandon). */
static double shareInside(const Zone& box, const Pose2& landing)
{
    constexpr double ALONG_M = 0.146;
    constexpr double ACROSS_M = 0.207;

    const double c = std::cos(landing.heading_rad);
    const double s = std::sin(landing.heading_rad);
    const auto between = [](double from_m, double to_m, double spread_m)
    {
        const double scale = spread_m * std::numbers::sqrt2;
        return (std::erf(to_m / scale) - std::erf(from_m / scale)) / 2.;
    };

    return between(
               box.min_x_m - landing.x_m,
               box.max_x_m - landing.x_m,
               std::hypot(c * ALONG_M, s * ACROSS_M)) *
           between(
               box.min_y_m - landing.y_m,
               box.max_y_m - landing.y_m,
               std::hypot(s * ALONG_M, c * ACROSS_M));
}

std::optional<Pose2> chooseSpot(
    const Situation& now,
    const DumpParams& params,
    const Pace& pace,
    const PlannerParams& planner,
    const std::vector<Pose2>& failed)
{
    constexpr double GRID_M = 0.1;
    constexpr double TOO_CLOSE_M = 0.15;
    constexpr double WORTH_IT = 0.4;  // of the load
    constexpr int NUM_HEADINGS = 16;

    const Ground roomy{
        *now.terrain,
        now.robot,
        toPose2(now.pose.odom_from_base),
        planner.room_m,
        planner.clearance_m,
        false};
    const Heaps heaps{now};
    const Pose2 odom_from_map = toPose2(now.pose.map_from_odom.inverse());
    const Pose2 robot_at =
        toPose2(now.pose.map_from_odom * now.pose.odom_from_base);
    const Zone& box = now.arena.berm;
    std::optional<Pose2> best;
    double best_s = 0.;

    const auto trySpot = [&](const Pose2& landing)
    {
        const double share = shareInside(box, landing);
        const Pose2 stand = compose(landing, {params.lands_behind_m, 0., 0.});
        const Pose2 off_heap = compose(stand, {params.leave_m, 0., 0.});
        const bool has_failed = std::ranges::any_of(
            failed,
            [&stand](const Pose2& other)
            {
                return std::hypot(
                           stand.x_m - other.x_m,
                           stand.y_m - other.y_m) < TOO_CLOSE_M;
            });

        if (share < WORTH_IT || has_failed ||
            !roomy.isFree(now.robot, compose(odom_from_map, stand)) ||
            !roomy.isFree(now.robot, compose(odom_from_map, off_heap)))
        {
            return;
        }

        const double spot_s =
            std::hypot(stand.x_m - robot_at.x_m, stand.y_m - robot_at.y_m) /
                pace.speed_mps +
            params.s_per_heap_m * heaps.heightOver(landing.x_m, landing.y_m) +
            params.s_per_lost_load * (1. - share);

        if (!best || spot_s < best_s)
        {
            best = stand;
            best_s = spot_s;
        }
    };

    for (double x_m = box.min_x_m; x_m <= box.max_x_m; x_m += GRID_M)
    {
        for (double y_m = box.min_y_m; y_m <= box.max_y_m; y_m += GRID_M)
        {
            for (int i = 0; i < NUM_HEADINGS; i++)
            {
                trySpot({x_m, y_m, wrapAngle(i * TWO_PI / NUM_HEADINGS)});
            }
        }
    }

    return best;
}


// --- Unloading ---------------------------------------------------------------

Step Dump::step(const Situation& now)
{
    Step step;
    step.command.hopper_mode = HopperMode::Angle;
    step.command.hopper_value = now.robot.hopper_lift.highestRad();

    switch (this->stage)
    {
        case Stage::Begin:
        case Stage::Raising:
            this->raise(now, step);
            break;
        case Stage::Emptying:
            this->empty(now, step);
            break;
        case Stage::Leaving:
            this->leave(now, step);
            break;
    }

    return step;
}

void Dump::raise(const Situation& now, Step& step)
{
    constexpr double CLOSE_RAD = 0.02;

    const double angle_rad = hopperAngle(now.robot, now.motors);
    step.stage = "raising the hopper";
    step.reason = std::format("{:.0f} kg, by the count", now.hopper_load_kg);

    if (angle_rad > step.command.hopper_value - CLOSE_RAD)
    {
        this->stage = Stage::Emptying;
        this->belt_began_m = this->beltAtM(now);
        this->belt_moved_m = this->belt_began_m;
        this->belt_moved_s = now.time_s;
    }
}

/* A belt that is told to turn and doesn't has its end buried in the heap. Driving
 * off with the belt on frees it (Brandon). */
void Dump::empty(const Situation& now, Step& step)
{
    constexpr double PROGRESS_M = 0.01;
    constexpr double PATIENCE_S = 0.8;

    const double belt_m = this->beltAtM(now);
    step.stage = "emptying the hopper";
    step.reason = std::format(
        "belt at {:.1f} of {:.1f} m",
        belt_m - this->belt_began_m,
        this->params.belt_m);
    step.command.hopper_belt_speed_mps = now.robot.maxHopperBeltSpeedMps();

    if (belt_m > this->belt_moved_m + PROGRESS_M)
    {
        this->belt_moved_m = belt_m;
        this->belt_moved_s = now.time_s;
    }
    else if (now.time_s - this->belt_moved_s > PATIENCE_S)
    {
        step.reason = "the belt is stuck in the heap";
        step.command.drive_speed_mps = this->params.leave_speed_mps;
    }

    if (belt_m - this->belt_began_m >= this->params.belt_m)
    {
        this->stage = Stage::Leaving;
    }
}

void Dump::leave(const Situation& now, Step& step)
{
    const Pose2 robot_at = toPose2(now.pose.odom_from_base);
    this->left_from = this->left_from.value_or(robot_at);

    step.stage = "driving off the heap";
    step.command.hopper_value = 0.;
    step.command.drive_speed_mps = this->params.leave_speed_mps;

    if (std::hypot(
            robot_at.x_m - this->left_from->x_m,
            robot_at.y_m - this->left_from->y_m) >= this->params.leave_m)
    {
        step.progress = Progress::Done;
        step.reason = "unloaded";
    }
}

double Dump::beltAtM(const Situation& now) const
{
    return now.motors.motors[HOPPER_BELT].position_turns *
           now.robot.hopper_belt.metresPerMotorTurn();
}

}  // namespace lance::autonomy
