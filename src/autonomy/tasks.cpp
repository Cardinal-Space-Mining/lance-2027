// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/tasks.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "autonomy/planner/ground.hpp"


namespace lance::autonomy
{

namespace
{

/* PLACEHOLDER: stands still, then fails. */
class MissingTask : public Task
{
public:
    using Task::Task;

    Step step(const Situation& now) override
    {
        if (this->began_s < 0.)
        {
            this->began_s = now.time_s;
        }

        Step step;
        step.stage = "placeholder";
        step.reason = "this task isn't ported yet";

        if (now.time_s - this->began_s > 2.)
        {
            step.progress = this->kind == TaskKind::Recover ? Progress::Done
                                                            : Progress::Failed;
        }

        return step;
    }

protected:
    double began_s{-1.};
};

/* Where to dig: as close to the middle of the zone as the robot fits, and best
 * looking away from the rest of the arena. PLACEHOLDER for choosing a strip, which
 * comes with digging (#20). */
class PlaceToDig
{
public:
    PlaceToDig(const RobotModel& robot, const PlannerParams& params) :
        robot{robot},
        params{params}
    {
    }

public:
    /* In the map's frame. Nothing if it fits nowhere. */
    std::optional<Pose2> choose(const Situation& now) const
    {
        constexpr double STEP_M = 0.1;
        constexpr int NUM_HEADINGS = 8;

        const Ground ground{
            *now.terrain,
            this->robot,
            toPose2(now.pose.odom_from_base),
            this->params.room_m,
            this->params.clearance_m,
            false};
        const Eigen::Isometry3d odom_from_map =
            now.pose.map_from_odom.inverse();
        const Zone& zone = now.arena.excavation;
        const Pose2 best = middleOf(now.arena);
        std::optional<Pose2> chosen;

        for (double x_m = zone.min_x_m; x_m <= zone.max_x_m; x_m += STEP_M)
        {
            for (double y_m = zone.min_y_m; y_m <= zone.max_y_m; y_m += STEP_M)
            {
                for (int i = 0; i < NUM_HEADINGS; i++)
                {
                    const double heading_rad =
                        best.heading_rad + i * TWO_PI / NUM_HEADINGS;
                    const Pose2 place{x_m, y_m, wrapAngle(heading_rad)};
                    const bool is_better =
                        !chosen ||
                        badness(place, best) < badness(*chosen, best);

                    if (is_better && !this->hasFailed(place) &&
                        ground.isFree(
                            this->robot,
                            toPose2(odom_from_map * toIsometry(place))))
                    {
                        chosen = place;
                    }
                }
            }
        }

        return chosen;
    }

    /* There is no way to it. */
    void avoid(const Pose2& place) { this->failed.push_back(place); }

protected:
    static Pose2 middleOf(const Arena& arena)
    {
        const auto middle = [](const Zone& zone)
        {
            return Eigen::Vector2d{
                (zone.min_x_m + zone.max_x_m) / 2.,
                (zone.min_y_m + zone.max_y_m) / 2.};
        };
        const Eigen::Vector2d place = middle(arena.excavation);
        const Eigen::Vector2d away = place - middle(arena.whole);
        return {place.x(), place.y(), std::atan2(away.y(), away.x())};
    }

    /* In metres from the best place. Turned round counts like one. */
    static double badness(const Pose2& place, const Pose2& best)
    {
        const double turned_rad =
            std::abs(wrapAngle(place.heading_rad - best.heading_rad));
        return std::hypot(place.x_m - best.x_m, place.y_m - best.y_m) +
               turned_rad / PI;
    }

    static Eigen::Isometry3d toIsometry(const Pose2& place)
    {
        Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
        pose.translate(Eigen::Vector3d{place.x_m, place.y_m, 0.});
        pose.rotate(
            Eigen::AngleAxisd{place.heading_rad, Eigen::Vector3d::UnitZ()});
        return pose;
    }

    bool hasFailed(const Pose2& place) const
    {
        constexpr double TOO_CLOSE_M = 0.25;

        return std::ranges::any_of(
            this->failed,
            [&place](const Pose2& other)
            {
                return std::hypot(
                           place.x_m - other.x_m,
                           place.y_m - other.y_m) < TOO_CLOSE_M;
            });
    }

protected:
    const RobotModel& robot;
    const PlannerParams& params;
    std::vector<Pose2> failed;
};

class DriveToDig : public Task
{
public:
    DriveToDig(
        double time_limit_s,
        const RobotModel& robot,
        const DriveParams& params) :
        Task{TaskKind::DriveToDig, time_limit_s},
        place_to_dig{robot, params.planner},
        navigator{robot, params}
    {
    }

    Step step(const Situation& now) override
    {
        if (!this->goal && !now.terrain)
        {
            return {.stage = "waiting", .reason = "no terrain yet"};
        }
        if (!this->goal)
        {
            this->goal = this->place_to_dig.choose(now);

            if (!this->goal)
            {
                return {
                    .progress = Progress::Failed,
                    .stage = "choosing a place",
                    .reason = "the robot fits nowhere in the digging zone"};
            }

            this->navigator.goTo(*this->goal);
        }

        // What the ground is like shows on the way
        Step step = this->navigator.step(now);
        if (step.progress == Progress::Failed)
        {
            this->place_to_dig.avoid(*this->goal);
            this->goal.reset();
            step.progress = Progress::Running;
            step.command = {};
            step.reason += ", so another place";
        }

        return step;
    }

protected:
    PlaceToDig place_to_dig;
    Navigator navigator;
    std::optional<Pose2> goal;
};

}  // namespace


void TaskParams::describe(ParamSet& set)
{
    set.addGroup("localize", this->localize);
    set.addGroup("drive", this->drive);
}

std::unique_ptr<Task> makeTask(
    TaskKind kind,
    double time_limit_s,
    const RobotModel& robot,
    const TaskParams& params)
{
    switch (kind)
    {
        case TaskKind::Localize:
            return std::make_unique<Localize>(time_limit_s, params.localize);
        case TaskKind::DriveToDig:
            return std::make_unique<DriveToDig>(
                time_limit_s,
                robot,
                params.drive);
        default:
            return std::make_unique<MissingTask>(kind, time_limit_s);
    }
}

}  // namespace lance::autonomy
