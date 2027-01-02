// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Prints what the code knows, so that nothing has to be written down twice:
//
//   describe robots     JSON, for the dashboard, LunaSIM's check and the docs
//   describe arenas     JSON
//   describe params     a table of every tunable value
//   describe controls   a table of the controller
//   describe link       a table of the radio channels

#include <cmath>
#include <cstdio>
#include <format>
#include <functional>
#include <iostream>
#include <map>

#include "autonomy/follower/navigator.hpp"
#include "autonomy/mission.hpp"
#include "control/modes.hpp"
#include "control/motor_mapping.hpp"
#include "control/stall.hpp"
#include "link/channels.hpp"
#include "perception/pipeline.hpp"
#include "robot/arena.hpp"
#include "robot/robot_model.hpp"
#include "station/controls.hpp"


using namespace lance;

namespace
{

/* Roll, pitch and yaw as in a URDF. */
Eigen::Vector3d rollPitchYaw(const Eigen::Matrix3d& turn)
{
    return {
        std::atan2(turn(2, 1), turn(2, 2)),
        std::asin(-turn(2, 0)),
        std::atan2(turn(1, 0), turn(0, 0))};
}

void describeMotors(const RobotModel& robot)
{
    std::cout << "    \"motors\": {\n";

    for (size_t i = 0; i < NUM_MOTORS; i++)
    {
        const MotorSetup& motor = robot.motors[i];
        std::cout << std::format(
            "      \"{}\": {{\"max_rps\": {}, \"max_v\": {}, "
            "\"stator_limit_a\": {},\n"
            "        \"p_v_per_rps\": {}, \"i_v_per_turn\": {}, "
            "\"feedforward_v_per_rps\": {}, \"deadband_share\": {}}}{}\n",
            MOTOR_NAMES[i],
            motor.max_rps,
            motor.type.max_v,
            motor.stator_limit_a,
            motor.speed.p_v_per_rps,
            motor.speed.i_v_per_turn,
            motor.speed.feedforward_v_per_rps,
            motor.speed.deadband_share,
            i + 1 < NUM_MOTORS ? "," : "");
    }

    std::cout << "    }";
}

void describeRobots()
{
    std::cout << "{\n";

    for (const RobotModel* robot : ALL_ROBOTS)
    {
        const Eigen::Isometry3d lidar = robot->lidar_mount();
        const Eigen::Vector3d lidar_rpy = rollPitchYaw(lidar.linear());
        const HopperLift& lift = robot->hopper_lift;
        std::cout << std::format(
            "  \"{}\": {{\"is_draft\": {}, \"empty_mass_kg\": {},\n"
            "    \"track_separation_m\": {}, \"track_m_per_motor_turn\": "
            "{:.8g},\n"
            "    \"max_track_speed_mps\": {:.4g}, \"max_turn_rate_radps\": "
            "{:.4g},\n"
            "    \"tracks_gearing\": {}, \"trencher_gearing\": {}, "
            "\"hopper_belt_gearing\": {},\n"
            "    \"hopper_hinge_m\": [{}, 0, {}], \"hopper_range_rad\": "
            "[{:.4g}, {:.4g}],\n"
            "    \"lidar_position_m\": [{}, {}, {}], \"lidar_rpy_rad\": "
            "[{:.6f}, {:.6f}, {:.6f}],\n    \"outline_m\": [",
            robot->name,
            robot->is_draft,
            robot->empty_mass_kg,
            robot->track_separation_m,
            robot->tracks.metresPerMotorTurn(),
            robot->maxTrackSpeedMps(),
            robot->maxTurnRateRadps(),
            robot->tracks.gearing,
            robot->trencher.gearing,
            robot->hopper_belt.gearing,
            lift.hinge.x_m,
            lift.hinge.z_m,
            lift.lowestRad(),
            lift.highestRad(),
            lidar.translation().x(),
            lidar.translation().y(),
            lidar.translation().z(),
            lidar_rpy.x(),
            lidar_rpy.y(),
            lidar_rpy.z());

        for (size_t i = 0; i < robot->outline.size(); i++)
        {
            const OutlineSection& part = robot->outline[i];
            std::cout << std::format(
                "{}[{}, {}, {}]",
                i ? ", " : "",
                part.rear_x_m,
                part.front_x_m,
                part.half_width_m);
        }

        std::cout << "],\n";
        describeMotors(*robot);
        std::cout << (robot == ALL_ROBOTS.back() ? "}\n" : "},\n");
    }

    std::cout << "}\n";
}

void describeArenas()
{
    const auto zone = [](const Zone& z)
    {
        return std::format(
            "[{}, {}, {}, {}]",
            z.min_x_m,
            z.min_y_m,
            z.max_x_m,
            z.max_y_m);
    };
    std::cout << "{\n";

    for (size_t i = 0; i < ALL_ARENAS.size(); i++)
    {
        const Arena& arena = ALL_ARENAS[i];
        std::cout << std::format(
            "  \"{}\": {{\"whole\": {}, \"excavation\": {}, \"construction\": "
            "{}, \"berm\": {}}}{}\n",
            arena.name,
            zone(arena.whole),
            zone(arena.excavation),
            zone(arena.construction),
            zone(arena.berm),
            i + 1 < ALL_ARENAS.size() ? "," : "");
    }

    std::cout << "}\n";
}

void describeParams()
{
    perception::PerceptionParams perception_params;
    autonomy::MissionParams mission_params;
    autonomy::DriveParams drive_params;
    control::ModeParams mode_params;
    control::MappingParams mapping_params;
    control::StallParams stall_params;

    std::map<std::string, ParamSet> nodes;
    perception_params.describe(nodes["perception"]);
    mission_params.describe(nodes["autonomy"]);
    nodes["autonomy"].addGroup("drive", drive_params);
    nodes["control"].addGroup("modes", mode_params);
    nodes["control"].addGroup("mapping", mapping_params);
    nodes["control"].addGroup("stall", stall_params);

    std::cout << "| Node | Parameter | Default | Limits | |\n"
                 "| --- | --- | ---: | --- | --- |\n";

    for (const auto& [node, set] : nodes)
    {
        for (const Param& param : set.all())
        {
            const bool has_limits = param.highest > param.lowest;

            std::cout << std::format(
                "| {} | `{}` | {} | {} | {} |\n",
                node,
                param.name,
                param.toText(),
                has_limits
                    ? std::format("{:g} to {:g}", param.lowest, param.highest)
                    : "",
                param.help);
        }
    }
}

void describeControls()
{
    std::cout << "| | Alone | With Guide held |\n| --- | --- | --- |\n";

    for (const station::Binding& binding : station::BINDINGS)
    {
        std::cout << std::format(
            "| {} | {} | {} |\n",
            binding.input,
            binding.alone,
            binding.with_guide);
    }
}

void describeLink()
{
    std::cout << "| | Topic | At most | Budget (kbps) |\n"
                 "| --- | --- | --- | ---: |\n";

    for (const link::Channel& channel : link::CHANNELS)
    {
        std::cout << std::format(
            "| {} | `{}` | {} | {:g} |\n",
            channel.direction == link::Direction::Down ? "down" : "up",
            channel.topic,
            channel.max_hz > 0. ? std::format("{:g} Hz", channel.max_hz)
                                : "every message",
            channel.budget_kbps);
    }

    std::cout << std::format(
        "| | **Together** | | **{:g}**, worth {:.1f} points |\n",
        link::totalBudgetKbps(),
        link::totalBudgetKbps() * 0.03);
}

}  // namespace


int main(int argc, char** argv)
{
    const std::map<std::string, std::function<void()>> subjects{
        {  "robots",   describeRobots},
        {  "arenas",   describeArenas},
        {  "params",   describeParams},
        {"controls", describeControls},
        {    "link",     describeLink}
    };
    const auto subject = subjects.find(argc == 2 ? argv[1] : "");
    if (subject == subjects.end())
    {
        std::fputs("describe robots|arenas|params|controls|link\n", stderr);
        return 2;
    }

    subject->second();
    return 0;
}
