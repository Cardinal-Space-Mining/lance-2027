// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Notices that the robot is told to move and doesn't. Turning on the spot in loose
// soil, it digs itself in within seconds, and every second makes it worse.

#pragma once

#include "common/geometry.hpp"
#include "robot/robot_state.hpp"


namespace lance::autonomy
{

class StuckWatch
{
public:
    /* Once in every step: where the robot is, and what it is told now. */
    void update(const Pose2& robot_at, double time_s, const RobotCommand& told);

    bool isStuck() const { return this->is_stuck; }
    void forget() { *this = {}; }

protected:
    bool has_begun{false};
    bool is_stuck{false};
    Pose2 was_at;  // when it last moved a little
    double moved_s{0.};
};

}  // namespace lance::autonomy
