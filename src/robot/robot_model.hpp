// Cardinal Space Mining Club, LANCE 2027. MIT license.

// The robots, as facts: what doesn't change while the program runs.
//
// This is the only place where a dimension, a gear ratio or a motor limit is
// written down. The dashboard, LunaSIM's check and the docs get them from here
// (`describe robots`). Derived numbers are functions below, never constants.
// Tunable numbers are in config/tuning/.
//
// Frames: base_link is on the ground under the middle of the tracks, x ahead,
// y left, z up.

#pragma once

#include <array>
#include <cstddef>
#include <string_view>

#include "common/geometry.hpp"
#include "robot/hopper_lift.hpp"


namespace lance
{

enum Motor : size_t
{
    TRACK_LEFT = 0,
    TRACK_RIGHT,
    TRENCHER,
    HOPPER_BELT,
    HOPPER_ACTUATOR,
    NUM_MOTORS
};

inline constexpr std::array<std::string_view, NUM_MOTORS> MOTOR_NAMES{
    "track_left",
    "track_right",
    "trencher",
    "hopper_belt",
    "hopper_actuator"};

enum class Controller
{
    TalonFx,  // built into a Kraken
    TalonFxs  // in a box of its own, here with a brushed motor
};

/* What all motors of a kind have in common. */
struct MotorType
{
    Controller controller{Controller::TalonFx};
    double max_v{0.};
    /* Of a potentiometer at the upper end of an actuator's way, which then counts
     * as one turn. 0: there is none, and the controller counts turns. */
    double max_sensor_v{0.};
};

/* How a controller keeps its motor's speed. Each motor has its own: even the two
 * tracks can need different ones, by what they move. */
struct SpeedControl
{
    double p_v_per_rps{0.};
    double i_v_per_turn{0.};
    double d_v_per_rpss{0.};
    double feedforward_v_per_rps{0.};
    double deadband_share{0.};  // of full output: less than this is off
};

struct MotorSetup
{
    MotorType type;
    int can_id{0};
    bool is_inverted{false};
    double stator_limit_a{0.};
    double max_rps{0.};
    SpeedControl speed;
};

/* A chain or belt that a sprocket drives. One turn moves it by
 * teeth x pitch, whatever sticks out of it. Measuring from the axle to the
 * grousers gave 24% too much on LANCE-2 (lance-2026 #108). */
struct Drive
{
    double gearing{1.};  // motor turns per sprocket turn
    int num_teeth{0};
    double pitch_m{0.};

    constexpr double metresPerMotorTurn() const
    {
        return this->num_teeth * this->pitch_m / this->gearing;
    }
};

/* A stretch of the robot's outline, as seen from above. */
struct OutlineSection
{
    double rear_x_m;
    double front_x_m;
    double half_width_m;
};

struct RobotModel
{
    std::string_view name;
    bool is_draft{false};  // values from unfinished CAD: every node warns

    double empty_mass_kg{0.};
    std::array<OutlineSection, 3> outline{};  // rear, body, trencher

    // --- Driving ---
    Drive tracks;
    double track_separation_m{0.};  // between the middles of the tracks

    // --- Digging ---
    Drive trencher;
    double trencher_width_m{0.};
    int num_scoops{0};
    double scoop_load_l{0.};  // what one brings up, a third of what fits in it
    double scoop_chain_length_m{0.};

    // --- Hopper ---
    HopperLift hopper_lift;  // also how deep it digs
    Drive hopper_belt;
    double hopper_capacity_l{0.};
    double hopper_length_m{0.};  // from where the scoops drop it to the edge

    // --- LiDAR on the chassis ---
    Eigen::Isometry3d (*lidar_mount)(){nullptr};
    /* Whatever it sees in here is the robot itself. */
    Eigen::AlignedBox3d (*own_body)(){nullptr};

    std::array<MotorSetup, NUM_MOTORS> motors{};

public:
    // --- Derived ---
    constexpr double maxTrackSpeedMps() const
    {
        return this->motors[TRACK_LEFT].max_rps *
               this->tracks.metresPerMotorTurn();
    }
    constexpr double maxTurnRateRadps() const
    {
        return 2. * this->maxTrackSpeedMps() / this->track_separation_m;
    }
    constexpr double maxTrencherSpeedMps() const
    {
        return this->motors[TRENCHER].max_rps *
               this->trencher.metresPerMotorTurn();
    }
    constexpr double maxHopperBeltSpeedMps() const
    {
        return this->motors[HOPPER_BELT].max_rps *
               this->hopper_belt.metresPerMotorTurn();
    }
};

/* Left and right track speeds for a motion of the robot, and back. */
struct TrackSpeeds
{
    double left_mps{0.};
    double right_mps{0.};
};
TrackSpeeds toTrackSpeeds(
    const RobotModel& robot,
    double drive_speed_mps,
    double turn_rate_radps);

extern const RobotModel LANCE2;
extern const RobotModel LANCE3;
extern const std::array<const RobotModel*, 2> ALL_ROBOTS;

/* Throws if there is no such robot: nothing should run on a guess. */
const RobotModel& findRobot(std::string_view name);

}  // namespace lance
