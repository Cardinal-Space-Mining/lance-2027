// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "robot/robot_model.hpp"

#include <format>
#include <stdexcept>


namespace lance
{

namespace
{

/* The sensor hangs upside down and looks ahead and down. */
Eigen::Isometry3d hangingLidar(double x_m, double z_m, double tilt_rad)
{
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    mount.translate(Eigen::Vector3d{x_m, 0., z_m});
    mount.rotate(Eigen::AngleAxisd{tilt_rad, Eigen::Vector3d::UnitY()});
    mount.rotate(Eigen::AngleAxisd{PI, Eigen::Vector3d::UnitX()});
    return mount;
}

Eigen::AlignedBox3d box(
    const Eigen::Vector3d& lowest,
    const Eigen::Vector3d& highest)
{
    return {lowest, highest};
}

// Without a limit Phoenix stops at 16 V, and a track at 80:1 needs 18.4
constexpr MotorType KRAKEN{.controller = Controller::TalonFx, .max_v = 25.};

// Overdriven on purpose, but never by more than this
constexpr MotorType LIFT_ACTUATOR_12V{
    .controller = Controller::TalonFxs,
    .max_v = 16.,
    .max_sensor_v = 3.};

constexpr MotorType LIFT_ACTUATOR_24V{
    .controller = Controller::TalonFxs,
    .max_v = 25.,
    .max_sensor_v = 3.};

}  // namespace


// --- LANCE-2 -----------------------------------------------------------------
// Values from lance-2026's dynamics.hpp, geometry.hpp, tf.json and
// phoenix_driver.json, compared with what LunaSIM and csm-dev's notebooks
// measured since. docs/robots.md says how sure they are.

const RobotModel LANCE2{
    .name = "lance2",
    .empty_mass_kg = 61.,
    .outline{
             {{-0.65, -0.50, 0.310}, {-0.50, 0.47, 0.365}, {0.47, 0.60, 0.235}}},

    .tracks{.gearing = 64., .num_teeth = 18, .pitch_m = 0.0127},
    .track_separation_m = 0.632,

    // A belt on a cage of 1.9 inch radius. 48 places for scoops, 4 left empty to
    // fit the size box. 106 mL fit in one
    .trencher{.gearing = 64., .num_teeth = 1, .pitch_m = 0.04826 * TWO_PI},
    .trencher_width_m = 0.260,
    .num_scoops = 44,
    .scoop_load_l = 0.031,
    .scoop_chain_length_m = 1.5748,

    // Pins and ladder from the CAD. The robot has other actuators than the CAD,
    // so their lengths come from our tape at six heights: they meet it to 3.6 mm,
    // and the stroke comes out as 6 inches by itself
    .hopper_lift{
             .hinge{-0.4572, 0.3488},
             .frame_pin{0.4622, -0.0768},
             .hopper_pin{0.367, 0.229},
             .lower_wheel{0.975, -0.074},
             .scoop_reach_m = 0.0953,
             .shortest_m = 0.1944,
             .stroke_m = 0.1513},
    .hopper_belt{.gearing = 64., .num_teeth = 1, .pitch_m = 0.028 * TWO_PI},
    .hopper_capacity_l = 45., // 70 to the brim
    .hopper_length_m = 0.8,

    .lidar_mount = [] { return hangingLidar(0.5156, 0.5691, 0.349066); },
    // perception.json's exclusion zone
    .own_body = [] { return box({-0.7, -0.575, 0.}, {0.79, 0.575, 0.925}); },

    .motors{{
        // X44
        {.type = KRAKEN,
         .can_id = 1,
         .stator_limit_a = 120.,
         .max_rps = 125.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.10,
             .deadband_share = 0.05}},
        // X44
        {.type = KRAKEN,
         .can_id = 0,
         .is_inverted = true,
         .stator_limit_a = 120.,
         .max_rps = 125.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.10,
             .deadband_share = 0.05}},
        // X60
        {.type = KRAKEN,
         .can_id = 2,
         .stator_limit_a = 120.,
         .max_rps = 175.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.12,
             .deadband_share = 0.05}},
        // X44
        {.type = KRAKEN,
         .can_id = 3,
         .is_inverted = true,
         .stator_limit_a = 120.,
         .max_rps = 135.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.10,
             .deadband_share = 0.05}},
        // At KSC 15.6 V moved it by 0.125 of its way a second down, and by 0.106
        // up with soil in the hopper
        {.type = LIFT_ACTUATOR_12V,
         .can_id = 4,
         .stator_limit_a = 20.,
         .max_rps = 0.125,
         .speed{.feedforward_v_per_rps = 125., .deadband_share = 0.05}},
    }}
};


// --- LANCE-3 -----------------------------------------------------------------
// A DRAFT. Dimensions from the unfinished CAD (Lance3V5CDR), the tracks' gearing
// from csm-dev's 2026-12-lance3-track-gearing. Whatever isn't marked CAD or
// decided is LANCE-2's value, to be replaced when the robot is measured:
// docs/robots.md has the list.

const RobotModel LANCE3{
    .name = "lance3",
    .is_draft = true,
    .empty_mass_kg = 61.,
    .outline{
             {{-0.65, -0.50, 0.310}, {-0.50, 0.47, 0.365}, {0.47, 0.60, 0.235}}},

    // Decided: Kraken X60 at 80:1, 18 teeth, 0.45 m/s, 80 A
    .tracks{.gearing = 80., .num_teeth = 18, .pitch_m = 0.0127},
    .track_separation_m = 0.5939, // CAD

    .trencher{.gearing = 64., .num_teeth = 1, .pitch_m = 0.04826 * TWO_PI},
    .trencher_width_m = 0.260,
    .num_scoops = 48, // CAD
    .scoop_load_l = 0.031,
    .scoop_chain_length_m = 1.5748,

    // LANCE-2's lift on its own hinge, with a reach that digs as deep: the CAD has
    // the pins, but not which actuator goes between them
    .hopper_lift{
             .hinge{-0.4137, 0.3839},
             .frame_pin{0.4622, -0.0768},
             .hopper_pin{0.367, 0.229},
             .lower_wheel{0.975, -0.074},
             .scoop_reach_m = 0.1304,
             .shortest_m = 0.1944,
             .stroke_m = 0.1513},
    .hopper_belt{.gearing = 64., .num_teeth = 1, .pitch_m = 0.028 * TWO_PI},
    .hopper_capacity_l = 45.,
    .hopper_length_m = 0.8,

    .lidar_mount = []
    { return hangingLidar(0.6211, 0.5486, 0.349066); }, // CAD
    .own_body = [] { return box({-0.7, -0.575, 0.}, {0.79, 0.575, 0.925}); },

    .motors{{
        // X60
        {.type = KRAKEN,
         .can_id = 1,
         .stator_limit_a = 80.,
         .max_rps = 157.5,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.12,
             .deadband_share = 0.05}},
        // X60
        {.type = KRAKEN,
         .can_id = 0,
         .is_inverted = true,
         .stator_limit_a = 80.,
         .max_rps = 157.5,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.12,
             .deadband_share = 0.05}},
        // X60
        {.type = KRAKEN,
         .can_id = 2,
         .stator_limit_a = 120.,
         .max_rps = 175.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.12,
             .deadband_share = 0.05}},
        // X44
        {.type = KRAKEN,
         .can_id = 3,
         .is_inverted = true,
         .stator_limit_a = 120.,
         .max_rps = 135.,
         .speed{
             .p_v_per_rps = 0.4,
             .i_v_per_turn = 0.05,
             .d_v_per_rpss = 0.0001,
             .feedforward_v_per_rps = 0.10,
             .deadband_share = 0.05}},
        // Two, rated for 24 V and not chosen yet. Taken to be as fast at 24 V as
        // LANCE-2's at 12
        {.type = LIFT_ACTUATOR_24V,
         .can_id = 4,
         .stator_limit_a = 20.,
         .max_rps = 0.1,
         .speed{.feedforward_v_per_rps = 250., .deadband_share = 0.05}},
    }}
};


const std::array<const RobotModel*, 2> ALL_ROBOTS{&LANCE2, &LANCE3};

const RobotModel& findRobot(std::string_view name)
{
    for (const RobotModel* robot : ALL_ROBOTS)
    {
        if (robot->name == name)
        {
            return *robot;
        }
    }

    throw std::invalid_argument{std::format("there is no robot '{}'", name)};
}

TrackSpeeds toTrackSpeeds(
    const RobotModel& robot,
    double drive_speed_mps,
    double turn_rate_radps)
{
    const double difference = turn_rate_radps * robot.track_separation_m / 2.;
    return {drive_speed_mps - difference, drive_speed_mps + difference};
}

}  // namespace lance
