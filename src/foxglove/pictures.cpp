// Cardinal Space Mining Club, LANCE 2027. MIT license.

#include "foxglove/pictures.hpp"

#include <algorithm>
#include <bit>
#include <cstring>

#include "common/ros/convert.hpp"


namespace lance::foxglove
{

using sensor_msgs::msg::PointField;
using visualization_msgs::msg::Marker;

namespace
{

constexpr uint32_t COLOUR_REFLECTOR = 0x00e5ff;
constexpr uint32_t COLOUR_GHOST = 0xff2bd6;
constexpr uint32_t COLOUR_DUST = 0xffb020;

constexpr uint32_t COLOUR_ROCK = 0xff6b3d;
constexpr uint32_t COLOUR_CRATER = 0x9b5cff;
constexpr uint32_t COLOUR_STEEP = 0xffd23f;
constexpr uint32_t COLOUR_UNSURE = 0x5b6470;

constexpr uint32_t COLOUR_ROBOT = 0x3cc8b4;
constexpr uint32_t COLOUR_TRUTH = 0xff4d4d;
constexpr uint32_t COLOUR_ARENA = 0xe8e8e8;
constexpr uint32_t COLOUR_DIG = 0xffcf4d;
constexpr uint32_t COLOUR_BUILD = 0x7ac1ff;
constexpr uint32_t COLOUR_BERM = 0xff6756;


uint32_t mix(uint32_t from, uint32_t to, double share)
{
    uint32_t mixed = 0;

    for (const int shift : {0, 8, 16})
    {
        const double a = (from >> shift) & 0xff;
        const double b = (to >> shift) & 0xff;
        mixed |= static_cast<uint32_t>(a + (b - a) * share) << shift;
    }

    return mixed;
}

/* A cloud whose points are structs of 4-byte floats, named in order. "rgb" is a
 * colour's bits in the place of a number, as ROS has it. */
template<typename Point>
CloudMsg toCloud(
    const std::vector<Point>& points,
    const std::vector<const char*>& names,
    const char* frame,
    int64_t stamp_ns)
{
    CloudMsg cloud;
    cloud.header.stamp = toStamp(stamp_ns);
    cloud.header.frame_id = frame;
    cloud.height = 1;
    cloud.width = static_cast<uint32_t>(points.size());
    cloud.point_step = sizeof(Point);
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.is_dense = true;

    for (const char* name : names)
    {
        PointField field;
        field.name = name;
        field.offset = static_cast<uint32_t>(cloud.fields.size() * 4);
        field.datatype = PointField::FLOAT32;
        field.count = 1;
        cloud.fields.push_back(field);
    }

    cloud.data.resize(cloud.row_step);
    std::memcpy(cloud.data.data(), points.data(), cloud.data.size());
    return cloud;
}

uint32_t colourOfReturn(uint8_t flags, double intensity)
{
    return flags & lidar::FLAG_GHOST       ? COLOUR_GHOST
           : flags & lidar::FLAG_DUST      ? COLOUR_DUST
           : flags & lidar::FLAG_REFLECTOR ? COLOUR_REFLECTOR
                                           : mix(0x303030, 0xffffff, intensity);
}

uint32_t colourOfCell(uint8_t cost, uint8_t kind)
{
    return kind & perception::KIND_ROCK     ? COLOUR_ROCK
           : kind & perception::KIND_CRATER ? COLOUR_CRATER
           : kind & perception::KIND_STEEP  ? COLOUR_STEEP
           : cost == perception::COST_UNKNOWN
               ? COLOUR_UNSURE
               : mix(0x3d9a50, COLOUR_STEEP, cost / 254.);
}


std_msgs::msg::ColorRGBA toColour(uint32_t rgb, double opacity)
{
    std_msgs::msg::ColorRGBA colour;
    colour.r = static_cast<float>((rgb >> 16) & 0xff) / 255.f;
    colour.g = static_cast<float>((rgb >> 8) & 0xff) / 255.f;
    colour.b = static_cast<float>(rgb & 0xff) / 255.f;
    colour.a = static_cast<float>(opacity);
    return colour;
}

geometry_msgs::msg::Point toPoint(double x_m, double y_m, double z_m)
{
    geometry_msgs::msg::Point point;
    point.x = x_m;
    point.y = y_m;
    point.z = z_m;
    return point;
}

/* Collects the markers of one picture, which share a frame. */
class Sketch
{
public:
    Sketch(const char* frame, int64_t stamp_ns) :
        frame{frame},
        stamp_ns{stamp_ns}
    {
    }

public:
    Marker& add(int32_t type, uint32_t rgb, double opacity = 1.)
    {
        Marker& marker = this->markers.markers.emplace_back();
        marker.header.stamp = toStamp(this->stamp_ns);
        marker.header.frame_id = this->frame;
        marker.ns = this->frame;
        marker.id = static_cast<int32_t>(this->markers.markers.size());
        marker.type = type;
        marker.frame_locked = true;
        marker.pose.orientation.w = 1.;
        marker.color = toColour(rgb, opacity);
        return marker;
    }

    void addBox(
        const Eigen::AlignedBox3d& box,
        uint32_t rgb,
        double opacity = 1.)
    {
        Marker& marker = this->add(Marker::CUBE, rgb, opacity);
        const Eigen::Vector3d middle = box.center();
        const Eigen::Vector3d size = box.sizes();
        marker.pose.position = toPoint(middle.x(), middle.y(), middle.z());
        marker.scale.x = size.x();
        marker.scale.y = size.y();
        marker.scale.z = size.z();
    }

    Marker& addLine(uint32_t rgb, double width_m)
    {
        Marker& marker = this->add(Marker::LINE_STRIP, rgb);
        marker.scale.x = width_m;
        return marker;
    }

    void addZone(const Zone& zone, uint32_t rgb, double height_m)
    {
        this->addLine(rgb, 0.02).points = {
            toPoint(zone.min_x_m, zone.min_y_m, height_m),
            toPoint(zone.max_x_m, zone.min_y_m, height_m),
            toPoint(zone.max_x_m, zone.max_y_m, height_m),
            toPoint(zone.min_x_m, zone.max_y_m, height_m),
            toPoint(zone.min_x_m, zone.min_y_m, height_m)};
    }

    void addText(
        const std::string& text,
        const Eigen::Vector3d& at,
        double height_m,
        uint32_t rgb)
    {
        Marker& marker = this->add(Marker::TEXT_VIEW_FACING, rgb);
        marker.text = text;
        marker.scale.z = height_m;
        marker.pose.position = toPoint(at.x(), at.y(), at.z());
    }

    MarkersMsg take() { return std::move(this->markers); }

protected:
    const char* const frame;
    const int64_t stamp_ns;
    MarkersMsg markers;
};

void addOutline(Sketch& sketch, const RobotModel& robot, uint32_t rgb)
{
    constexpr double LOW_M = 0.04;

    Marker& line = sketch.addLine(rgb, 0.02);

    for (const OutlineSection& part : robot.outline)
    {
        line.points.push_back(toPoint(part.rear_x_m, part.half_width_m, LOW_M));
        line.points.push_back(
            toPoint(part.front_x_m, part.half_width_m, LOW_M));
    }

    // Back along the other side
    for (size_t i = line.points.size(); i-- > 0;)
    {
        const auto& point = line.points[i];
        line.points.push_back(toPoint(point.x, -point.y, LOW_M));
    }

    line.points.push_back(line.points.front());
}

}  // namespace


// --- Clouds ------------------------------------------------------------------

CloudMsg drawScan(const lidar::Scan& scan)
{
    struct Point
    {
        Eigen::Vector3f place;
        float rgb, intensity, range_m, layer;
    };
    std::vector<Point> points;
    points.reserve(lidar::NUM_BEAMS);

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        if (scan.range_mm[beam] == 0)
        {
            continue;
        }

        const float intensity =
            static_cast<float>(scan.intensity[beam]) / 65535.f;
        points.push_back(
            {lidar::pointOf(scan, beam),
             std::bit_cast<float>(colourOfReturn(scan.flags[beam], intensity)),
             intensity,
             static_cast<float>(scan.range_mm[beam]) * 1e-3f,
             static_cast<float>(beam / lidar::NUM_COLUMNS)});
    }

    return toCloud(
        points,
        {"x", "y", "z", "rgb", "intensity", "range_m", "layer"},
        "lidar_link",
        scan.stamp_ns);
}

ImageMsg drawRangeImage(const lidar::Scan& scan)
{
    // 14 rows would be a thin line on the screen
    constexpr size_t ROWS_PER_LAYER = 6;

    ImageMsg image;
    image.header.stamp = toStamp(scan.stamp_ns);
    image.header.frame_id = "lidar_link";
    image.width = lidar::NUM_COLUMNS;
    image.height = lidar::NUM_LAYERS * ROWS_PER_LAYER;
    image.encoding = "rgb8";
    image.step = image.width * 3;
    image.data.resize(image.step * image.height);

    for (size_t beam = 0; beam < lidar::NUM_BEAMS; beam++)
    {
        const double range_m = scan.range_mm[beam] * 1e-3;
        const double light =
            range_m > 0. ? 0.07 + 0.93 * std::exp(-range_m / 3.2) : 0.;
        const uint32_t rgb = scan.flags[beam]
                                 ? colourOfReturn(scan.flags[beam], 1.)
                                 : mix(0, 0xffffff, light);

        // It hangs upside down: layer 0 looks up, and angles go to the right
        const size_t layer = beam / lidar::NUM_COLUMNS;
        const double azimuth_rad =
            lidar::layerDirection(layer).first_azimuth_rad +
            static_cast<double>(beam % lidar::NUM_COLUMNS) * TWO_PI /
                lidar::NUM_COLUMNS;
        const auto column =
            static_cast<size_t>(
                std::lround((azimuth_rad + PI) / TWO_PI * lidar::NUM_COLUMNS)) %
            lidar::NUM_COLUMNS;

        for (size_t row = 0; row < ROWS_PER_LAYER; row++)
        {
            uint8_t* const pixel =
                &image.data
                     [(layer * ROWS_PER_LAYER + row) * image.step + column * 3];
            pixel[0] = static_cast<uint8_t>(rgb >> 16);
            pixel[1] = static_cast<uint8_t>(rgb >> 8);
            pixel[2] = static_cast<uint8_t>(rgb);
        }
    }

    return image;
}

CloudMsg drawMap(const perception::SparseMap& map, int64_t stamp_ns)
{
    struct Point
    {
        Eigen::Vector3f place;
        float num_hits;
    };
    std::vector<Point> points;
    points.reserve(map.numPoints());

    map.forEach(
        [&points](const perception::Voxel& voxel)
        {
            points.push_back({voxel.point, static_cast<float>(voxel.num_hits)});
        });

    return toCloud(points, {"x", "y", "z", "num_hits"}, "odom", stamp_ns);
}

CloudMsg drawGround(const perception::TerrainGrid& grid)
{
    struct Point
    {
        Eigen::Vector3f place;
        float rgb, cost, kind, num_hits;
    };
    std::vector<Point> points;

    for (size_t cell = 0; cell < grid.numCells(); cell++)
    {
        if (grid.height_mm[cell] == perception::HEIGHT_UNKNOWN)
        {
            continue;
        }

        const Eigen::Vector2f middle = grid.middleOf(cell).cast<float>();
        points.push_back({
            {middle.x(),
             middle.y(),
             static_cast<float>(grid.height_mm[cell]) * 1e-3f},
            std::bit_cast<float>(
                colourOfCell(grid.cost[cell], grid.kind[cell])),
            static_cast<float>(grid.cost[cell]),
            static_cast<float>(grid.kind[cell]),
            static_cast<float>(grid.num_hits[cell])
        });
    }

    return toCloud(
        points,
        {"x", "y", "z", "rgb", "cost", "kind", "num_hits"},
        "odom",
        grid.stamp_ns);
}


// --- Lines and boxes ---------------------------------------------------------

MarkersMsg drawArena(const Arena& arena, int64_t stamp_ns)
{
    static constexpr double LABEL_M = 0.15;

    Sketch sketch{"map", stamp_ns};
    sketch.addZone(arena.whole, COLOUR_ARENA, 0.);

    const auto addNamed =
        [&sketch](const Zone& zone, const char* name, uint32_t rgb)
    {
        sketch.addZone(zone, rgb, 0.02);
        sketch.addText(
            name,
            {(zone.min_x_m + zone.max_x_m) / 2., zone.min_y_m, LABEL_M},
            LABEL_M,
            rgb);
    };
    addNamed(arena.excavation, "excavation", COLOUR_DIG);
    addNamed(arena.construction, "construction", COLOUR_BUILD);
    addNamed(arena.berm, "berm", COLOUR_BERM);

    return sketch.take();
}

MarkersMsg drawRobot(const RobotModel& robot, int64_t stamp_ns)
{
    constexpr double OPACITY = 0.55;
    // From the CAD, in the hopper's frame. Only for the picture
    const Eigen::AlignedBox3d hopper{
        Eigen::Vector3d{  0., -0.22,  0.},
        Eigen::Vector3d{0.72,  0.22, 0.3}
    };
    constexpr double LADDER_TOP_X_M = 0.586;
    constexpr double LADDER_TOP_Z_M = 0.424;

    Sketch body{"base_link", stamp_ns};
    addOutline(body, robot, COLOUR_ROBOT);

    for (const OutlineSection& part : robot.outline)
    {
        body.addBox(
            {
                Eigen::Vector3d{ part.rear_x_m, -part.half_width_m, 0.05},
                Eigen::Vector3d{part.front_x_m,  part.half_width_m, 0.25}
        },
            COLOUR_ROBOT,
            OPACITY);
    }

    Sketch lift{"hopper", stamp_ns};
    lift.addBox(hopper, COLOUR_DIG, OPACITY);

    const SidePoint& wheel = robot.hopper_lift.lower_wheel;
    Marker& ladder = lift.addLine(COLOUR_DIG, robot.trencher_width_m / 2.);
    ladder.points = {
        toPoint(LADDER_TOP_X_M, 0., LADDER_TOP_Z_M),
        toPoint(wheel.x_m, 0., wheel.z_m)};

    Marker& scoops = lift.add(Marker::CYLINDER, COLOUR_DIG, OPACITY);
    scoops.pose.position = toPoint(wheel.x_m, 0., wheel.z_m);
    scoops.pose.orientation.x = scoops.pose.orientation.w = std::sqrt(0.5);
    scoops.scale.x = scoops.scale.y = 2. * robot.hopper_lift.scoop_reach_m;
    scoops.scale.z = robot.trencher_width_m;

    Sketch sensor{"lidar_link", stamp_ns};
    sensor.addBox(
        {Eigen::Vector3d::Constant(-0.05), Eigen::Vector3d::Constant(0.05)},
        COLOUR_REFLECTOR);

    MarkersMsg all = body.take();

    for (Sketch* part : {&lift, &sensor})
    {
        const MarkersMsg more = part->take();
        all.markers.insert(
            all.markers.end(),
            more.markers.begin(),
            more.markers.end());
    }

    return all;
}

MarkersMsg drawTrueRobot(const RobotModel& robot, int64_t stamp_ns)
{
    Sketch sketch{"true_base_link", stamp_ns};
    addOutline(sketch, robot, COLOUR_TRUTH);
    return sketch.take();
}

MarkersMsg drawThoughts(const std::string& text, int64_t stamp_ns)
{
    Sketch sketch{"base_link", stamp_ns};
    sketch.addText(text, {0., 0., 0.9}, 0.1, 0xffffff);
    return sketch.take();
}

PathMsg drawRoute(const AutonomyStateMsg& autonomy)
{
    PathMsg path;
    path.header.stamp = autonomy.header.stamp;
    path.header.frame_id = "odom";

    for (const PlanarPoseMsg& place : autonomy.path)
    {
        geometry_msgs::msg::PoseStamped& pose = path.poses.emplace_back();
        pose.header = path.header;
        pose.pose.position = toPoint(place.x_m, place.y_m, 0.05);
        pose.pose.orientation.z = std::sin(place.heading_rad / 2.);
        pose.pose.orientation.w = std::cos(place.heading_rad / 2.);
    }

    return path;
}

MarkersMsg drawWay(const std::vector<Eigen::Vector3d>& places, int64_t stamp_ns)
{
    Sketch sketch{"odom", stamp_ns};
    Marker& line = sketch.addLine(COLOUR_ROBOT, 0.015);

    for (const Eigen::Vector3d& place : places)
    {
        line.points.push_back(toPoint(place.x(), place.y(), place.z() + 0.02));
    }

    return sketch.take();
}


// --- Frames ------------------------------------------------------------------

TransformMsg toFrame(
    const char* parent,
    const char* child,
    const Eigen::Isometry3d& place,
    int64_t stamp_ns)
{
    const Eigen::Quaterniond turn{place.linear()};

    TransformMsg frame;
    frame.header.stamp = toStamp(stamp_ns);
    frame.header.frame_id = parent;
    frame.child_frame_id = child;
    frame.transform.translation.x = place.translation().x();
    frame.transform.translation.y = place.translation().y();
    frame.transform.translation.z = place.translation().z();
    frame.transform.rotation.w = turn.w();
    frame.transform.rotation.x = turn.x();
    frame.transform.rotation.y = turn.y();
    frame.transform.rotation.z = turn.z();
    return frame;
}

TransformMsg
    hopperFrame(const RobotModel& robot, double angle_rad, int64_t stamp_ns)
{
    const SidePoint& hinge = robot.hopper_lift.hinge;
    Eigen::Isometry3d place = Eigen::Isometry3d::Identity();
    place.translate(Eigen::Vector3d{hinge.x_m, 0., hinge.z_m});
    place.rotate(Eigen::AngleAxisd{-angle_rad, Eigen::Vector3d::UnitY()});
    return toFrame("base_link", "hopper", place, stamp_ns);
}



// --- Words -------------------------------------------------------------------

std::string describeOperation(
    const ControlStateMsg& control,
    const AutonomyStateMsg& autonomy)
{
    constexpr const char* MODES[] = {
        "disabled",
        "teleop",
        "autonomy",
        "stopped"};
    constexpr const char* TASKS[] = {
        "",
        "localize",
        "drive to dig",
        "dig",
        "drive to dump",
        "dump",
        "recover"};

    std::string text = MODES[std::min<size_t>(control.mode, 3)];

    if (!control.reason.empty())
    {
        text += ": " + control.reason;
    }
    if (autonomy.task != AutonomyStateMsg::TASK_IDLE)
    {
        text += std::string{", "} + TASKS[std::min<size_t>(autonomy.task, 6)];

        for (const std::string& part : {autonomy.stage, autonomy.reason})
        {
            text += part.empty() ? "" : ": " + part;
        }
    }

    return text;
}

std::string describeFaults(const MotorState& motor)
{
    constexpr std::pair<MotorFault, const char*> NAMES[] = {
        {    FAULT_HARDWARE,     "hardware"},
        {     FAULT_TOO_HOT,      "too hot"},
        {FAULT_UNDERVOLTAGE, "undervoltage"},
        {FAULT_STATOR_LIMIT, "stator limit"},
        {FAULT_SUPPLY_LIMIT, "supply limit"},
        {    FAULT_REBOOTED,     "rebooted"}
    };

    if (!motor.is_connected)
    {
        return "not connected";
    }

    std::string text;

    for (const auto& [bit, name] : NAMES)
    {
        if (motor.faults & bit)
        {
            text += (text.empty() ? "" : ", ") + std::string{name};
        }
    }

    return text.empty() ? "fine" : text;
}

}  // namespace lance::foxglove
