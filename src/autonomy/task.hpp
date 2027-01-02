// Cardinal Space Mining Club, LANCE 2027. MIT license.

// A task is one thing the robot does by itself: drive somewhere, dig, dump.
// Full autonomy is a sequence of them. An assist in teleop is one of them,
// started by the driver: there is no second version of digging.

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "common/geometry.hpp"
#include "perception/pipeline.hpp"
#include "robot/arena.hpp"
#include "robot/robot_state.hpp"


namespace lance::autonomy
{

enum class TaskKind : uint8_t
{
    Idle = 0,
    Localize = 1,
    DriveToDig = 2,
    Dig = 3,
    DriveToDump = 4,
    Dump = 5,
    Recover = 6
};
const char* toText(TaskKind kind);

/* All that a task may look at. */
struct Situation
{
    double time_s{0.};
    const RobotModel& robot;
    const Arena& arena;
    perception::PoseEstimate pose;
    std::shared_ptr<const perception::TerrainGrid> terrain;
    MotorStates motors;
    double hopper_load_kg{0.};
    bool is_trencher_stalled{false};
};

enum class Progress : uint8_t
{
    Running,
    Done,
    Failed
};

struct Step
{
    Progress progress{Progress::Running};
    RobotCommand command;
    std::string stage;   // for people: "lowering"
    std::string reason;  // why, in words, whenever a decision was made
    std::vector<Pose2> path;
};

/* A task can't be made without a time limit: lance-2026's stages had none, and
 * one lost message could end a run (#106). */
class Task
{
public:
    Task(TaskKind kind, double time_limit_s) :
        kind{kind},
        time_limit_s{time_limit_s}
    {
    }
    virtual ~Task() = default;

public:
    virtual Step step(const Situation& now) = 0;

public:
    const TaskKind kind;
    const double time_limit_s;
};

}  // namespace lance::autonomy
