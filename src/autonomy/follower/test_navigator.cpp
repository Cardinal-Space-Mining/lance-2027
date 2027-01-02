// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "autonomy/follower/navigator.hpp"


namespace lance::autonomy
{

namespace
{

using perception::TerrainGrid;

bool isStanding(const Step& step)
{
    return step.command.drive_speed_mps == 0. &&
           step.command.turn_rate_radps == 0.;
}

/* A flat field, and a robot that turns and drives less than it is told to. */
struct NavigatorTest : public testing::Test
{
    NavigatorTest()
    {
        this->now.pose.is_tracking = true;
        this->now.pose.is_aligned = true;
        this->now.motors.motors[HOPPER_ACTUATOR].position_turns =
            LANCE2.hopper_lift.positionAt(0.);
        this->layTerrain();
    }

    TerrainGrid& layTerrain()
    {
        auto grid = std::make_shared<TerrainGrid>();
        grid->origin_m = {-3., -3.};
        grid->resize({120, 120});
        grid->cost.assign(grid->cost.size(), perception::COST_FREE);
        this->now.terrain = grid;
        return *grid;
    }

    Step step()
    {
        constexpr double STEP_S = 0.05;

        this->now.time_s += STEP_S;
        this->now.pose.stamp_ns = static_cast<int64_t>(this->now.time_s * 1e9);
        this->now.pose.odom_from_base =
            Eigen::Translation3d{this->at.x_m, this->at.y_m, 0.} *
            Eigen::AngleAxisd{this->at.heading_rad, Eigen::Vector3d::UnitZ()};

        const Step step = this->navigator.step(this->now);
        this->at = compose(
            this->at,
            {0.9 * step.command.drive_speed_mps * STEP_S,
             0.,
             0.6 * step.command.turn_rate_radps * STEP_S});
        return step;
    }

    void stepUntilDriving()
    {
        while (isStanding(this->step()))
        {
            ASSERT_LT(this->now.time_s, 1.);
        }
    }

    DriveParams params;
    Navigator navigator{LANCE2, params};
    Situation now{.robot = LANCE2, .arena = ALL_ARENAS[0]};
    Pose2 at{-1.5, -1., 0.};
    Pose2 goal{1.5, 1., PI};
};

}  // namespace


TEST_F(NavigatorTest, ArrivesAlthoughTheTracksSlip)
{
    this->navigator.goTo(this->goal);
    Step step;

    while (step.progress == Progress::Running && this->now.time_s < 60.)
    {
        this->layTerrain();
        step = this->step();
    }

    EXPECT_EQ(step.progress, Progress::Done) << step.reason;
    EXPECT_NEAR(this->at.x_m, this->goal.x_m, 0.08);
    EXPECT_NEAR(this->at.y_m, this->goal.y_m, 0.08);
    EXPECT_NEAR(
        wrapAngle(this->at.heading_rad - this->goal.heading_rad),
        0.,
        0.05);
}

// The other way round there may be a wall, which the planner went around.
TEST(Follower, TurnsThePlannedWayRound)
{
    const Pace pace;
    const FollowerParams params;
    Follower follower{LANCE2, pace, params};
    Path path;

    for (double heading_rad = 0.; heading_rad < 1.5 * PI; heading_rad += 0.02)
    {
        path.points.push_back({
            .pose{0., 0., wrapAngle(heading_rad)}
        });
    }

    follower.follow(path);
    RobotCommand command;
    EXPECT_EQ(follower.step({}, 0., command), Following::OnTheWay);
    EXPECT_GT(command.turn_rate_radps, 0.);
}

// In the simulator the last 6 degrees never came: asked to turn slowly, the tracks
// slipped and the robot stood.
TEST(Follower, TurnsHarderWhereASlowTurnDoesNothing)
{
    constexpr double STEP_S = 0.05;
    constexpr double SLIPS_BELOW_RADPS = 0.3;

    const Pace pace;
    const FollowerParams params;
    Follower follower{LANCE2, pace, params};
    Path path;
    path.points.resize(2);
    path.points.back().pose.heading_rad = 0.1;
    follower.follow(path);

    Pose2 robot_at;
    Following state = Following::OnTheWay;

    for (double time_s = 0.; time_s < 10. && state != Following::Arrived;
         time_s += STEP_S)
    {
        RobotCommand command;
        state = follower.step(robot_at, time_s, command);

        if (command.turn_rate_radps > SLIPS_BELOW_RADPS)
        {
            robot_at.heading_rad += 0.6 * command.turn_rate_radps * STEP_S;
        }
    }

    EXPECT_EQ(state, Following::Arrived);
    EXPECT_NEAR(robot_at.heading_rad, 0.1, 0.05);
}

// lance-2026 #88: it drove on with an old pose.
TEST_F(NavigatorTest, StandsWhenItCannotKnow)
{
    this->navigator.goTo(this->goal);
    this->stepUntilDriving();

    this->now.pose.is_tracking = false;
    EXPECT_TRUE(isStanding(this->step()));
    this->now.pose.is_tracking = true;
    EXPECT_FALSE(isStanding(this->step()));

    this->now.time_s += this->params.max_pose_age_s + 0.1;
    EXPECT_TRUE(isStanding(this->navigator.step(this->now)));
    EXPECT_FALSE(isStanding(this->step()));

    this->now.time_s += this->params.max_terrain_age_s + 0.1;
    EXPECT_TRUE(isStanding(this->step()));
}

// Cardinal-Perception #89 and #90: a new rock beside an old path went unnoticed,
// and the goal stayed behind when the map was moved.
TEST_F(NavigatorTest, PlansAnewWhenSomethingChanged)
{
    this->navigator.goTo(this->goal);
    this->stepUntilDriving();

    TerrainGrid& grid = this->layTerrain();

    for (const double y_m : {-0.3, 0., 0.3})
    {
        grid.cost[static_cast<size_t>(grid.cellAt({y_m, y_m}))] =
            perception::COST_BLOCKED;
    }

    EXPECT_EQ(this->step().reason, "something is in the way");
    this->stepUntilDriving();

    this->now.pose.map_from_odom.translation().x() += 0.2;
    EXPECT_TRUE(isStanding(this->step()));
    EXPECT_NEAR(this->step().path.back().x_m, this->goal.x_m - 0.2, 0.06);
}

}  // namespace lance::autonomy
