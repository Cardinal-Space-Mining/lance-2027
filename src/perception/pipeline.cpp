// Cardinal Space Mining Club, LANCE 2027. MIT license.

// PLACEHOLDER ALGORITHMS. They make the whole program run, on a bench and on
// recordings, so that every interface around them can be tried. They aren't
// good enough to drive by: the pose is the tracks' way along the IMU's heading,
// without a look at the scan, and the map is a running mean per cell. What replaces them, and from where:
// README.md in this folder.

#include "perception/pipeline.hpp"

#include <algorithm>
#include <cmath>

#include "common/profile.hpp"


namespace lance::perception
{

void PerceptionParams::describe(ParamSet& set)
{
    set.add(
        "map_range_m",
        this->map_range_m,
        1.,
        15.,
        "Returns further away than this aren't mapped");
    set.add(
        "grid_resolution_m",
        this->grid_resolution_m,
        0.02,
        0.2,
        "Side of a cell of the terrain grid");
    set.add(
        "grid_size_m",
        this->grid_size_m,
        5.,
        40.,
        "Side of the terrain grid, with the start in its middle");
    set.add(
        "rock_step_m",
        this->rock_step_m,
        0.02,
        0.2,
        "Higher than its surroundings by this much is a rock");
    set.add(
        "use_rock_layer",
        this->use_rock_layer,
        "Let the trained layer add rocks that the rules miss");
}

Pipeline::Pipeline(const RobotModel& robot, const PerceptionParams& params) :
    robot{robot},
    params{params},
    base_from_lidar{robot.lidar_mount()}
{
    this->resetMap();
}

void Pipeline::addMotors(const MotorStates& states)
{
    if (this->last_motor_stamp_ns > 0)
    {
        const double step_s =
            static_cast<double>(states.stamp_ns - this->last_motor_stamp_ns) *
            1e-9;
        const double metres_per_turn = this->robot.tracks.metresPerMotorTurn();
        const double left_mps =
            states.motors[TRACK_LEFT].velocity_rps * metres_per_turn;
        const double right_mps =
            states.motors[TRACK_RIGHT].velocity_rps * metres_per_turn;

        if (step_s > 0. && step_s < 1.)
        {
            this->dead_reckoning = compose(
                this->dead_reckoning,
                {(left_mps + right_mps) / 2. * step_s,
                 0.,
                 (right_mps - left_mps) / this->robot.track_separation_m *
                     step_s});

            if (this->has_imu)
            {
                this->dead_reckoning.heading_rad = this->imuHeading();
            }
        }
    }

    this->last_motor_stamp_ns = states.stamp_ns;
}

void Pipeline::addOrientation(const Eigen::Quaterniond& world_from_lidar)
{
    this->turned = world_from_lidar.toRotationMatrix() *
                   this->base_from_lidar.linear().transpose();

    if (!this->has_imu)
    {
        this->has_imu = true;
        this->first_heading_rad =
            this->imuHeading() - this->dead_reckoning.heading_rad;
    }
}

double Pipeline::imuHeading() const
{
    return wrapAngle(
        std::atan2(this->turned(1, 0), this->turned(0, 0)) -
        this->first_heading_rad);
}

void Pipeline::addScan(const lidar::Scan& scan)
{
    PROFILE_SCOPE("perception/scan");

    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.translate(
        Eigen::Vector3d{
            this->dead_reckoning.x_m,
            this->dead_reckoning.y_m,
            0.});

    if (this->has_imu)
    {
        pose.rotate(
            Eigen::AngleAxisd{
                -this->first_heading_rad,
                Eigen::Vector3d::UnitZ()});
        pose.rotate(this->turned);
    }
    else
    {
        pose.rotate(
            Eigen::AngleAxisd{
                this->dead_reckoning.heading_rad,
                Eigen::Vector3d::UnitZ()});
    }

    this->estimate.stamp_ns = scan.stamp_ns;
    this->estimate.odom_from_base = pose;
    this->estimate.is_tracking = true;

    this->insertIntoMap(scan);
    this->updateCosts();
}

void Pipeline::insertIntoMap(const lidar::Scan& scan)
{
    PROFILE_SCOPE("perception/map");

    const Eigen::Isometry3f odom_from_lidar =
        (this->estimate.odom_from_base * this->base_from_lidar).cast<float>();
    const Eigen::Isometry3f base_from_lidar =
        this->base_from_lidar.cast<float>();
    const auto range_limit_mm =
        static_cast<uint16_t>(this->params.map_range_m * 1000.);

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        if (!scan.isSolid(beam) || scan.range_mm[beam] > range_limit_mm)
        {
            continue;
        }

        const Eigen::Vector3f at_sensor = lidar::pointOf(scan, beam);
        const Eigen::Vector3f at_base = base_from_lidar * at_sensor;
        const bool is_own_body = std::abs(at_base.y()) < 0.42f &&
                                 at_base.x() > -0.75f && at_base.x() < 0.72f;
        const Eigen::Vector3f point = odom_from_lidar * at_sensor;
        const int64_t cell = this->grid.cellAt(point.x(), point.y());
        if (is_own_body || cell < 0 || std::abs(point.z()) > 1.f)
        {
            continue;
        }

        // New returns count a little at a time, so single bad ones fade
        int16_t& height_mm = this->grid.height_mm[cell];
        const float seen_mm = point.z() * 1000.f;

        height_mm = static_cast<int16_t>(
            height_mm == HEIGHT_UNKNOWN
                ? seen_mm
                : static_cast<float>(height_mm) * 0.9f + seen_mm * 0.1f);
    }
}

void Pipeline::updateCosts()
{
    PROFILE_SCOPE("perception/terrain");

    const auto step_mm = static_cast<int>(this->params.rock_step_m * 1000.);
    const size_t width = this->grid.width;

    for (size_t row = 1; row + 1 < this->grid.height; row++)
    {
        for (size_t column = 1; column + 1 < width; column++)
        {
            const size_t cell = row * width + column;
            const int middle = this->grid.height_mm[cell];
            if (middle == HEIGHT_UNKNOWN)
            {
                continue;
            }

            int lowest = middle;

            for (const size_t beside :
                 {cell - 1, cell + 1, cell - width, cell + width})
            {
                const int height_mm = this->grid.height_mm[beside];
                if (height_mm != HEIGHT_UNKNOWN)
                {
                    lowest = std::min(lowest, height_mm);
                }
            }

            const int step = middle - lowest;
            this->grid.kind[cell] = step > step_mm ? KIND_ROCK : 0;
            this->grid.cost[cell] = static_cast<uint8_t>(
                std::min<int>(COST_BLOCKED, step * COST_BLOCKED / step_mm));
        }
    }
}

void Pipeline::resetMap()
{
    const auto side = static_cast<size_t>(
        this->params.grid_size_m / this->params.grid_resolution_m);
    this->grid.resolution_m = this->params.grid_resolution_m;
    this->grid.origin_x_m = -this->params.grid_size_m / 2.;
    this->grid.origin_y_m = -this->params.grid_size_m / 2.;
    this->grid.resize(side, side);
}

void Pipeline::resetOdometry()
{
    this->dead_reckoning = {};
    this->estimate.num_resets++;
}

}  // namespace lance::perception
