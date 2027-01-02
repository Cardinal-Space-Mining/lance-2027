// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The planner's search: A* over cells and headings, one move at a time. Used
// once and thrown away.

#pragma once

#include <limits>
#include <memory>
#include <optional>
#include <queue>

#include "autonomy/planner/ground.hpp"
#include "autonomy/planner/planner.hpp"


namespace lance::autonomy
{

class Search
{
public:
    Search(
        const RobotModel& robot,
        const Pace& pace,
        const PlannerParams& params,
        const Ground& ground,
        const MoveTable& moves,
        const Pose2& robot_at,
        const Pose2& goal);

public:
    Path run();

protected:
    /* A cell and a heading, as one number. */
    using State = int32_t;
    static constexpr State NONE = -1;

    struct Visit
    {
        float time_s{std::numeric_limits<float>::infinity()};
        State from{NONE};
        uint8_t move{0};
        Gear gear{Gear::Turn};
        bool is_done{false};
    };

    /* On the spot, or straight. */
    struct Leg
    {
        Gear gear;
        Pose2 from;
        Pose2 to;
    };

    /* With what is left at least, in the order of which the search goes on. */
    struct Candidate
    {
        float total_s;
        State state;

        bool operator>(const Candidate& other) const
        {
            return this->total_s > other.total_s;
        }
    };

    template<typename T>
    using SmallestFirst =
        std::priority_queue<T, std::vector<T>, std::greater<T>>;

protected:
    State stateOf(const Cell& cell, int heading) const;
    Cell cellOf(State state) const;
    int headingOf(State state) const;
    Visit& visitOf(State state);
    const Visit& visitOf(State state) const;
    Pose2 poseOf(State state) const;

    double timeFor(
        Gear gear,
        double length_m,
        double turn_rad,
        const Under& under) const;
    std::optional<double> timeOf(const Leg& leg) const;
    Under lookAlong(const std::vector<Pose2>& poses) const;

    void fillWayLeft();
    void fillTurnLeft();
    std::vector<Cell> cellsAtGoal() const;
    bool canStandAtGoal() const;
    std::vector<State> lastStates() const;
    bool isNearGoal(const Cell& cell) const;

    void beginOnTheSpot();
    void beginAlongHeading();
    void beginAt(const Cell& cell, double heading_rad);
    std::vector<Leg> firstLegs(State state) const;
    Leg lastLeg(State state) const;

    void explore();
    bool isGoalShutIn() const;
    bool wasAt(State state) const;
    void goOnFrom(State state);
    void reach(State state, const Visit& visit);
    void finishFrom(State state);

    Path trace() const;
    void append(Path& path, const Leg& leg) const;
    void append(Path& path, Gear gear, const std::vector<Pose2>& poses) const;

protected:
    const RobotModel& robot;
    const Pace& pace;
    const PlannerParams& params;
    const Ground& ground;
    const MoveTable& moves;
    const Pose2 start;
    const Pose2 goal;
    const Pose2 within_cell;
    const std::array<int, 2> last_headings;

    // What is left at least: for the way from each cell, and for turning from
    // each heading
    std::vector<float> way_left_s;
    std::array<float, MoveTable::NUM_HEADINGS> turn_left_s;

    // At each heading, and only for the cells that the search comes to: that is
    // one of several hundred
    using CellVisits = std::array<Visit, MoveTable::NUM_HEADINGS>;
    std::vector<std::unique_ptr<CellVisits>> visits;
    SmallestFirst<Candidate> open;

    // A search that has found nothing after so many states looks from the other
    // side, and again after four times as many. Most ways take fewer
    size_t num_done{0};
    size_t next_check{20000};

    State last{NONE};
    double best_s{std::numeric_limits<double>::infinity()};
};

}  // namespace lance::autonomy
