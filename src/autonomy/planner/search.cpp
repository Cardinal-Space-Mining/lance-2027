// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "autonomy/planner/search.hpp"

#include <algorithm>
#include <cmath>


namespace lance::autonomy
{

namespace
{

/* Cells that the robot covers at any heading and anywhere in its cell. */
Footprint coreOf(const RobotModel& robot, double resolution_m)
{
    double radius_m = 0.;

    for (const OutlineSection& section : robot.outline)
    {
        radius_m = std::max(
            radius_m,
            std::min(
                {section.half_width_m, section.front_x_m, -section.rear_x_m}));
    }

    const double radius = radius_m / resolution_m;
    Footprint core;

    for (int row = 0; row + 1 < radius; row++)
    {
        const int reach = static_cast<int>(
            std::sqrt(radius * radius - (row + 1) * (row + 1)));
        if (reach < 1)
        {
            continue;
        }

        core.push_back({row, 1 - reach, reach});
        if (row > 0)
        {
            core.push_back({-row, 1 - reach, reach});
        }
    }

    return core;
}

}  // namespace


Search::Search(
    const RobotModel& robot,
    const Pace& pace,
    const PlannerParams& params,
    const Ground& ground,
    const MoveTable& moves,
    const Pose2& robot_at,
    const Pose2& goal) :
    robot{robot},
    pace{pace},
    params{params},
    ground{ground},
    moves{moves},
    start{robot_at},
    goal{goal},
    within_cell{ground.withinCell(robot_at)},
    last_headings{MoveTable::headingsBeside(goal.heading_rad)}
{
}

Path Search::run()
{
    if (!this->ground.contains(this->ground.cellAt(this->start)) ||
        !this->ground.contains(this->ground.cellAt(this->goal)))
    {
        return {.problem = "the goal or the robot is off the map"};
    }
    if (!this->canStandAtGoal())
    {
        return {.problem = "the robot doesn't fit where it should go"};
    }

    this->fillWayLeft();
    this->fillTurnLeft();
    this->beginOnTheSpot();
    this->explore();

    if (this->last == NONE)
    {
        this->beginAlongHeading();
        this->explore();
    }

    return this->last == NONE ? Path{.problem = "there is no way to go there"}
                              : this->trace();
}

void Search::explore()
{
    while (!this->open.empty() && this->open.top().total_s < this->best_s)
    {
        const State state = this->open.top().state;
        this->open.pop();

        if (this->visitOf(state).is_done)
        {
            continue;
        }

        this->goOnFrom(state);
        this->num_done++;

        if (this->num_done == this->next_check && this->last == NONE)
        {
            this->next_check *= 4;

            if (this->isGoalShutIn())
            {
                this->open = {};
            }
        }
    }
}

/* Whether there is no way out from the goal to where the search has been, and so
 * none in either: every move can be driven in reverse. From the robot's side it
 * takes all of the map to find that out. */
bool Search::isGoalShutIn() const
{
    std::vector<State> next = this->lastStates();
    std::vector<bool> is_known(
        this->way_left_s.size() * MoveTable::NUM_HEADINGS);
    size_t num_known = next.size();

    for (const State state : next)
    {
        is_known[static_cast<size_t>(state)] = true;
    }

    while (!next.empty())
    {
        const State state = next.back();
        next.pop_back();

        if (num_known > this->num_done || this->wasAt(state))
        {
            return false;
        }

        const Cell cell = this->cellOf(state);

        for (const Move& move : this->moves.from(this->headingOf(state)))
        {
            const Cell to{cell.column + move.columns, cell.row + move.rows};
            if (!this->ground.contains(to))
            {
                continue;
            }

            const State to_state = this->stateOf(to, move.to_heading);
            if (!is_known[static_cast<size_t>(to_state)] &&
                this->ground.look(cell, move.footprint).isFree())
            {
                is_known[static_cast<size_t>(to_state)] = true;
                num_known++;
                next.push_back(to_state);
            }
        }
    }

    return true;
}

bool Search::wasAt(State state) const
{
    const auto num_cells = static_cast<State>(this->visits.size());
    const auto& at_cell = this->visits[static_cast<size_t>(state % num_cells)];
    return at_cell &&
           (*at_cell)[static_cast<size_t>(state / num_cells)].is_done;
}

// --- Cells and headings as one number ---

Search::State Search::stateOf(const Cell& cell, int heading) const
{
    return (heading * this->ground.height + cell.row) * this->ground.width +
           cell.column;
}

Cell Search::cellOf(State state) const
{
    return {
        state % this->ground.width,
        state / this->ground.width % this->ground.height};
}

int Search::headingOf(State state) const
{
    return state / this->ground.width / this->ground.height;
}

Search::Visit& Search::visitOf(State state)
{
    const auto num_cells = static_cast<State>(this->visits.size());
    auto& at_cell = this->visits[static_cast<size_t>(state % num_cells)];
    if (!at_cell)
    {
        at_cell = std::make_unique<CellVisits>();
    }

    return (*at_cell)[static_cast<size_t>(state / num_cells)];
}

/* Of a state that was visited. */
const Search::Visit& Search::visitOf(State state) const
{
    const auto num_cells = static_cast<State>(this->visits.size());
    return (*this->visits[static_cast<size_t>(
        state % num_cells)])[static_cast<size_t>(state / num_cells)];
}

Pose2 Search::poseOf(State state) const
{
    const Cell cell = this->cellOf(state);
    return {
        this->ground.origin_x_m + cell.column * this->ground.resolution_m +
            this->within_cell.x_m,
        this->ground.origin_y_m + cell.row * this->ground.resolution_m +
            this->within_cell.y_m,
        MoveTable::headingRad(this->headingOf(state))};
}

// --- What a move costs ---

double Search::timeFor(
    Gear gear,
    double length_m,
    double turn_rad,
    const Under& under) const
{
    const PlannerParams& p = this->params;
    const bool is_back = (gear == Gear::Back);

    const double tracks_m =
        length_m + turn_rad * this->robot.track_separation_m / 2.;
    const double ground_s_per_m =
        p.near_cost_s_per_m * under.shareOf(under.num_near) +
        p.rough_cost_s_per_m * under.shareOf(under.cost) /
            perception::COST_BLOCKED +
        (is_back ? p.unknown_behind_cost_s_per_m : p.unknown_cost_s_per_m) *
            under.shareOf(under.num_unknown);

    return length_m / this->pace.speed_mps * (is_back ? p.back_factor : 1.) +
           turn_rad / this->pace.turn_rate_radps + tracks_m * ground_s_per_m;
}

/* None if it can't be driven. */
std::optional<double> Search::timeOf(const Leg& leg) const
{
    const Under under =
        this->lookAlong(posesBetween(this->robot, leg.from, leg.to));
    if (!under.isFree())
    {
        return {};
    }

    return this->timeFor(
        leg.gear,
        std::hypot(leg.to.x_m - leg.from.x_m, leg.to.y_m - leg.from.y_m),
        std::abs(wrapAngle(leg.to.heading_rad - leg.from.heading_rad)),
        under);
}

Under Search::lookAlong(const std::vector<Pose2>& poses) const
{
    const Cell cell = this->ground.cellAt(poses.front());
    std::vector<Pose2> within_cell = poses;

    for (Pose2& pose : within_cell)
    {
        pose.x_m -=
            this->ground.origin_x_m + cell.column * this->ground.resolution_m;
        pose.y_m -=
            this->ground.origin_y_m + cell.row * this->ground.resolution_m;
    }

    return this->ground.look(
        cell,
        footprintOf(this->robot, within_cell, this->ground.resolution_m));
}

/* From every cell to the goal, if the robot were only as large as its core and
 * the ground were good. */
void Search::fillWayLeft()
{
    // Going from cell to cell in eight directions is up to 8.2% longer than
    // straight
    constexpr double DETOUR = 1.0824;

    const Footprint core = coreOf(this->robot, this->ground.resolution_m);
    const double cell_s =
        this->ground.resolution_m / this->pace.speed_mps / DETOUR;

    this->way_left_s.assign(
        static_cast<size_t>(this->ground.width * this->ground.height),
        std::numeric_limits<float>::infinity());

    SmallestFirst<Candidate> nearest;
    const State goal_cell = this->stateOf(this->ground.cellAt(this->goal), 0);
    this->way_left_s[static_cast<size_t>(goal_cell)] = 0.f;
    nearest.push({0.f, goal_cell});

    while (!nearest.empty())
    {
        const auto [time_s, state] = nearest.top();
        nearest.pop();

        if (time_s > this->way_left_s[static_cast<size_t>(state)])
        {
            continue;
        }

        const Cell cell = this->cellOf(state);

        for (const auto& [column, row] : std::initializer_list<Cell>{
                 { 1,  0},
                 {-1,  0},
                 { 0,  1},
                 { 0, -1},
                 { 1,  1},
                 {-1,  1},
                 { 1, -1},
                 {-1, -1}
        })
        {
            const Cell next{cell.column + column, cell.row + row};
            if (!this->ground.contains(next))
            {
                continue;
            }

            const State next_state = this->stateOf(next, 0);
            float& next_s = this->way_left_s[static_cast<size_t>(next_state)];
            const auto through_here_s =
                static_cast<float>(time_s + cell_s * std::hypot(column, row));
            if (through_here_s < next_s &&
                this->ground.look(next, core).isFree())
            {
                next_s = through_here_s;
                nearest.push({through_here_s, next_state});
            }
        }
    }
}

void Search::fillTurnLeft()
{
    for (int heading = 0; heading < MoveTable::NUM_HEADINGS; heading++)
    {
        const double turn_rad =
            wrapAngle(this->goal.heading_rad - MoveTable::headingRad(heading));
        this->turn_left_s[static_cast<size_t>(heading)] =
            static_cast<float>(std::abs(turn_rad) / this->pace.turn_rate_radps);
    }
}

// --- The search ---

bool Search::isNearGoal(const Cell& cell) const
{
    const Pose2 place = this->poseOf(this->stateOf(cell, 0));
    return std::hypot(place.x_m - this->goal.x_m, place.y_m - this->goal.y_m) <=
           Planner::GOAL_TOLERANCE_M;
}

/* Cells that are close enough to the goal, on the map. */
std::vector<Cell> Search::cellsAtGoal() const
{
    std::vector<Cell> cells;
    const int reach = static_cast<int>(
        Planner::GOAL_TOLERANCE_M / this->ground.resolution_m + 1.);
    const Cell middle = this->ground.cellAt(this->goal);

    for (int row = middle.row - reach; row <= middle.row + reach; row++)
    {
        for (int column = middle.column - reach;
             column <= middle.column + reach;
             column++)
        {
            const Cell cell{column, row};
            if (this->ground.contains(cell) && this->isNearGoal(cell))
            {
                cells.push_back(cell);
            }
        }
    }

    return cells;
}

bool Search::canStandAtGoal() const
{
    return std::ranges::any_of(
        this->cellsAtGoal(),
        [this](const Cell& cell)
        {
            Pose2 pose = this->poseOf(this->stateOf(cell, 0));
            pose.heading_rad = this->goal.heading_rad;
            return this->ground.isFree(this->robot, pose);
        });
}

/* From which only the turn to the goal's heading is left. */
std::vector<Search::State> Search::lastStates() const
{
    std::vector<State> states;

    for (const Cell& cell : this->cellsAtGoal())
    {
        for (const int heading : this->last_headings)
        {
            const State state = this->stateOf(cell, heading);
            if (this->timeOf(this->lastLeg(state)))
            {
                states.push_back(state);
            }
        }
    }

    return states;
}

void Search::beginOnTheSpot()
{
    this->visits.resize(this->way_left_s.size());
    this->beginAt(this->ground.cellAt(this->start), this->start.heading_rad);
}

/* Parallel to a wall, the robot's tail can't swing out as far as the next of the
 * 32 headings. It can at a slant that is small enough, and turn further on. */
void Search::beginAlongHeading()
{
    constexpr double MAX_WAY_M = 1.5;
    constexpr double MAX_SLANT_RAD = 0.15;

    const Cell middle = this->ground.cellAt(this->start);
    const int reach = static_cast<int>(MAX_WAY_M / this->ground.resolution_m);

    for (int row = -reach; row <= reach; row++)
    {
        for (int column = -reach; column <= reach; column++)
        {
            const double slant_rad = std::remainder(
                std::atan2(row, column) - this->start.heading_rad,
                PI);
            const double way_m =
                std::hypot(row, column) * this->ground.resolution_m;
            if (way_m > 0. && way_m < MAX_WAY_M &&
                std::abs(slant_rad) < MAX_SLANT_RAD)
            {
                this->beginAt(
                    {middle.column + column, middle.row + row},
                    this->start.heading_rad + slant_rad);
            }
        }
    }
}

/* Straight to a cell, and on with one of the headings beside. */
void Search::beginAt(const Cell& cell, double heading_rad)
{
    if (!this->ground.contains(cell))
    {
        return;
    }

    for (const int heading : MoveTable::headingsBeside(heading_rad))
    {
        const State state = this->stateOf(cell, heading);
        double time_s = 0.;
        bool is_free = true;

        for (const Leg& leg : this->firstLegs(state))
        {
            const std::optional<double> leg_s = this->timeOf(leg);
            is_free = is_free && leg_s.has_value();
            time_s += leg_s.value_or(0.);
        }

        if (is_free)
        {
            this->reach(state, {.time_s = static_cast<float>(time_s)});
        }
    }
}

std::vector<Search::Leg> Search::firstLegs(State state) const
{
    const Pose2 to = this->poseOf(state);
    const double x_m = to.x_m - this->start.x_m;
    const double y_m = to.y_m - this->start.y_m;
    if (std::hypot(x_m, y_m) < 1e-6)
    {
        return {
            {Gear::Turn, this->start, to}
        };
    }

    const double slant_rad =
        std::remainder(std::atan2(y_m, x_m) - this->start.heading_rad, PI);
    const double heading_rad = this->start.heading_rad + slant_rad;
    const bool is_ahead =
        x_m * std::cos(heading_rad) + y_m * std::sin(heading_rad) > 0.;
    const Pose2 from{this->start.x_m, this->start.y_m, heading_rad};
    const Pose2 there{to.x_m, to.y_m, heading_rad};

    return {
        {                         Gear::Turn, this->start,  from},
        {is_ahead ? Gear::Ahead : Gear::Back,        from, there},
        {                         Gear::Turn,       there,    to}
    };
}

void Search::goOnFrom(State state)
{
    Visit& here = this->visitOf(state);
    here.is_done = true;
    this->finishFrom(state);

    const Cell cell = this->cellOf(state);
    const MoveTable::Moves& moves = this->moves.from(this->headingOf(state));

    for (size_t i = 0; i < moves.size(); i++)
    {
        const Move& move = moves[i];
        const Cell next{cell.column + move.columns, cell.row + move.rows};
        if (!this->ground.contains(next))
        {
            continue;
        }

        const State next_state = this->stateOf(next, move.to_heading);
        if (this->visitOf(next_state).is_done)
        {
            continue;
        }

        const double began_s =
            here.time_s + (move.gear == here.gear ? 0. : this->params.stop_s);
        const double least_s =
            began_s +
            this->timeFor(move.gear, move.length_m, move.turn_rad, {});

        if (least_s >= this->visitOf(next_state).time_s)
        {
            continue;
        }

        const Under under = this->ground.look(cell, move.footprint);
        if (!under.isFree())
        {
            continue;
        }

        const double time_s =
            began_s +
            this->timeFor(move.gear, move.length_m, move.turn_rad, under);

        this->reach(
            next_state,
            {.time_s = static_cast<float>(time_s),
             .from = state,
             .move = static_cast<uint8_t>(i),
             .gear = move.gear});
    }
}

void Search::reach(State state, const Visit& visit)
{
    Visit& known = this->visitOf(state);
    const size_t cell =
        static_cast<size_t>(state % (this->ground.width * this->ground.height));
    const auto heading = static_cast<size_t>(this->headingOf(state));
    const float total_s =
        visit.time_s + this->way_left_s[cell] + this->turn_left_s[heading];
    if (visit.time_s >= known.time_s || !std::isfinite(total_s))
    {
        return;
    }

    known = visit;
    this->open.push({total_s, state});
}

/* By turning to the goal's own heading from one beside it. */
void Search::finishFrom(State state)
{
    const int heading = this->headingOf(state);
    if (std::ranges::find(this->last_headings, heading) ==
            this->last_headings.end() ||
        !this->isNearGoal(this->cellOf(state)))
    {
        return;
    }

    const Leg turn = this->lastLeg(state);
    const std::optional<double> turn_s = this->timeOf(turn);
    if (!turn_s)
    {
        return;
    }

    const double away_m =
        std::hypot(turn.to.x_m - this->goal.x_m, turn.to.y_m - this->goal.y_m);
    const double total_s =
        this->visitOf(state).time_s + *turn_s + away_m / this->pace.speed_mps;
    if (total_s < this->best_s)
    {
        this->best_s = total_s;
        this->last = state;
    }
}

Search::Leg Search::lastLeg(State state) const
{
    const Pose2 from = this->poseOf(state);
    return {
        Gear::Turn,
        from,
        {from.x_m, from.y_m, this->goal.heading_rad}
    };
}

// --- The way back ---

Path Search::trace() const
{
    std::vector<State> states;

    for (State state = this->last; state != NONE;
         state = this->visitOf(state).from)
    {
        states.push_back(state);
    }

    std::ranges::reverse(states);

    Path path{.time_s = this->best_s};
    this->append(path, Gear::Turn, {this->start});

    for (const Leg& leg : this->firstLegs(states.front()))
    {
        this->append(path, leg);
    }

    for (size_t i = 1; i < states.size(); i++)
    {
        const Visit& visit = this->visitOf(states[i]);
        const Move& move =
            this->moves.from(this->headingOf(visit.from))[visit.move];
        const Pose2 from = this->poseOf(visit.from);

        std::vector<Pose2> poses = move.poses;
        for (Pose2& pose : poses)
        {
            pose.x_m += from.x_m;
            pose.y_m += from.y_m;
        }

        this->append(path, move.gear, poses);
    }

    this->append(path, this->lastLeg(this->last));
    return path;
}

void Search::append(Path& path, const Leg& leg) const
{
    this->append(path, leg.gear, posesBetween(this->robot, leg.from, leg.to));
}

void Search::append(Path& path, Gear gear, const std::vector<Pose2>& poses)
    const
{
    for (const Pose2& pose : poses)
    {
        path.points.push_back(
            {.pose = pose,
             .gear = gear,
             .is_near = this->lookAlong({pose}).num_near > 0});
    }
}

}  // namespace lance::autonomy
