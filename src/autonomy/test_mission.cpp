// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "autonomy/mission.hpp"
#include "autonomy/tasks.hpp"


namespace lance::autonomy
{

namespace
{

/* Does what the test says. */
class ScriptedTask : public Task
{
public:
    ScriptedTask(TaskKind kind, double limit_s, const Progress& result) :
        Task{kind, limit_s},
        result{result}
    {
    }
    Step step(const Situation&) override { return {.progress = this->result}; }

protected:
    const Progress& result;
};

struct MissionTest : public testing::Test
{
    MissionParams params;
    Progress result{Progress::Running};
    Mission mission{
        params,
        [this](TaskKind kind, double limit_s)
        {
            return std::make_unique<ScriptedTask>(kind, limit_s, this->result);
        }};
    Situation now{.robot = LANCE2, .arena = ALL_ARENAS[0]};
};

}  // namespace


TEST_F(MissionTest, GoesRoundInTheRightOrder)
{
    this->result = Progress::Done;
    this->mission.start(this->now);
    const TaskKind expected[] = {
        TaskKind::Localize,
        TaskKind::DriveToDig,
        TaskKind::Dig,
        TaskKind::DriveToDump,
        TaskKind::Dump,
        TaskKind::DriveToDig};
    for (const TaskKind kind : expected)
    {
        EXPECT_EQ(this->mission.currentTask(), kind);
        this->mission.step(this->now);
    }

    EXPECT_EQ(this->mission.numCycles(), 1);
}

// lance-2026 #106: a stage waited forever for a message that never came.
TEST_F(MissionTest, NoTaskLastsForever)
{
    this->mission.start(this->now);
    this->now.time_s = this->params.localize_limit_s + 1.;
    this->mission.step(this->now);
    EXPECT_EQ(this->mission.currentTask(), TaskKind::Recover);
    EXPECT_EQ(this->mission.numRecoveries(), 1);
}

TEST_F(MissionTest, TakesOverFromADriverWhoIsLoaded)
{
    this->now.pose.is_aligned = true;
    this->now.hopper_load_kg = 40.;
    this->mission.start(this->now);
    EXPECT_EQ(this->mission.currentTask(), TaskKind::DriveToDump);
}

TEST_F(MissionTest, AnAssistEndsAfterItsTask)
{
    this->mission.startOnly(TaskKind::Dig, this->now);
    this->result = Progress::Done;
    this->mission.step(this->now);
    EXPECT_EQ(this->mission.currentTask(), TaskKind::Idle);
}

// lance-2026 #106: without a reflector in sight it turned for the whole match.
TEST(Localize, LooksAroundOnceAndThenSaysSo)
{
    const LocalizeParams params;
    Localize task{60., params};
    Situation now{.robot = LANCE2, .arena = ALL_ARENAS[0]};
    now.pose.is_tracking = true;
    Step step = task.step(now);

    double turned_rad = 0.;
    while (step.progress == Progress::Running && turned_rad < 3. * TWO_PI)
    {
        ASSERT_GT(step.command.turn_rate_radps, 0.);
        ASSERT_EQ(step.command.drive_speed_mps, 0.);
        turned_rad += 0.05;
        now.pose.odom_from_base.linear() =
            Eigen::AngleAxisd{turned_rad, Eigen::Vector3d::UnitZ()}
                .toRotationMatrix();
        step = task.step(now);
    }

    EXPECT_EQ(step.progress, Progress::Failed);
    EXPECT_GT(turned_rad, TWO_PI);
    EXPECT_LT(turned_rad, 1.3 * TWO_PI);
}

TEST(Localize, GoesToTheBoardsAndIsDoneOnceItKnowsItsPlace)
{
    const LocalizeParams params;
    Localize task{60., params};
    Situation now{.robot = LANCE2, .arena = ALL_ARENAS[0]};
    now.pose.is_tracking = true;

    now.pose.reflectors = {0., 2.};  // to its left
    EXPECT_GT(task.step(now).command.turn_rate_radps, 0.);
    EXPECT_EQ(task.step(now).command.drive_speed_mps, 0.);
    now.pose.reflectors = {2., 0.};  // too far ahead
    EXPECT_GT(task.step(now).command.drive_speed_mps, 0.);
    now.pose.reflectors = {0.7, 0.};  // too close
    EXPECT_LT(task.step(now).command.drive_speed_mps, 0.);

    now.pose.is_aligned = true;
    const Step step = task.step(now);
    EXPECT_EQ(step.progress, Progress::Done);
    EXPECT_EQ(step.command.drive_speed_mps, 0.);
}

// In the simulator it dug itself in by turning, and went on turning.
TEST(Recover, BacksOutAndGoesAheadIfItCannot)
{
    const RecoverParams params;
    Recover task{30., LANCE2, params};
    auto terrain = std::make_shared<perception::TerrainGrid>();
    terrain->origin_m = {-4., -4.};
    terrain->resize({160, 160});
    terrain->cost.assign(terrain->numCells(), perception::COST_FREE);

    Situation now{.robot = LANCE2, .arena = ALL_ARENAS[0]};
    now.pose.is_tracking = true;
    now.terrain = terrain;
    Step step = task.step(now);
    EXPECT_LT(step.command.drive_speed_mps, 0.);
    EXPECT_EQ(step.command.turn_rate_radps, 0.);

    for (; now.time_s < 4.5; now.time_s += 0.05)
    {
        step = task.step(now);  // and it doesn't move
    }

    EXPECT_GT(step.command.drive_speed_mps, 0.);

    now.pose.odom_from_base.translation().x() = params.distance_m + 0.01;
    EXPECT_EQ(task.step(now).progress, Progress::Done);
}

}  // namespace lance::autonomy
