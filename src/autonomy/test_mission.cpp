// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include <gtest/gtest.h>

#include "autonomy/mission.hpp"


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

}  // namespace lance::autonomy
