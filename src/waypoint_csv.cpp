#include "waypoint_csv.h"

#include <array>
#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace openmind::locomotion
{
namespace
{
std::vector<std::string> split(const std::string& line)
{
    std::vector<std::string> fields;
    std::stringstream stream(line);
    std::string field;
    while (std::getline(stream, field, ','))
        fields.push_back(field);
    if (!line.empty() && line.back() == ',')
        fields.emplace_back();
    return fields;
}

double number(const std::string& field, size_t line, const char* name)
{
    try
    {
        size_t used = 0;
        const double value = std::stod(field, &used);
        if (used != field.size() || !std::isfinite(value))
            throw std::invalid_argument("invalid");
        return value;
    }
    catch (...)
    {
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    }
}

int positiveInteger(const std::string& field, size_t line, const char* name)
{
    const double value = number(field, line, name);
    if (std::floor(value) != value || value < 1 || value > 1000000)
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    return static_cast<int>(value);
}

uint16_t level(const std::string& field, size_t line, const char* name)
{
    if (field.size() != 2 || field[0] != 'L' || field[1] < '1' || field[1] > '5')
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    return static_cast<uint16_t>(field[1] - '0');
}

void stripCr(std::string& line)
{
    if (!line.empty() && line.back() == '\r')
        line.pop_back();
}

} // namespace

std::vector<WaypointGroup> LoadWaypointGroups(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("cannot open CSV: " + path);
    std::string line;
    if (!std::getline(file, line))
        throw std::runtime_error("CSV is empty");
    stripCr(line);

    constexpr const char* prefix =
        "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,";
    constexpr const char* suffix = "vel_ratio,acc_ratio,blend_ratio,vel,acc,blend";
    const bool has_elapsed = line == std::string(prefix) + "elapsed_ms," + suffix;
    if (!has_elapsed && line != std::string(prefix) + suffix)
        throw std::runtime_error("unexpected CSV header");

    std::vector<WaypointGroup> groups;
    int expected_total = 0;
    for (size_t line_no = 2; std::getline(file, line); ++line_no)
    {
        stripCr(line);
        if (line.empty())
            continue;
        const auto fields = split(line);
        if (fields.size() != (has_elapsed ? 22u : 21u))
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": wrong field count");
        const int index = positiveInteger(fields[0], line_no, "execution_index");
        const int total = positiveInteger(fields[1], line_no, "execution_total");
        const int type = positiveInteger(fields[2], line_no, "type");
        if (index > total || (type != 1 && type != 2))
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": invalid waypoint metadata");

        // A new group must start at 1; every following row must keep the same total.
        if (index == 1)
        {
            if (!groups.empty() && static_cast<int>(groups.back().size()) != expected_total)
                throw std::runtime_error("CSV line " + std::to_string(line_no) + ": incomplete group");
            groups.emplace_back();
            expected_total = total;
        }
        else if (groups.empty() || total != expected_total || index != static_cast<int>(groups.back().size()) + 1)
        {
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": inconsistent group");
        }

        std::array<double, 6> pose{};
        for (size_t i = 0; i < 6; ++i)
            pose[i] = number(fields[3 + i], line_no, "pose");
        std::vector<double> joints;
        for (size_t i = 0; i < 6; ++i)
        {
            if (type == 2)
                joints.push_back(number(fields[9 + i], line_no, "joint"));
            else if (!fields[9 + i].empty())
                throw std::runtime_error("CSV line " + std::to_string(line_no) + ": unexpected joints");
        }
        const size_t ratio = has_elapsed ? 16 : 15;
        const auto vel_level = level(fields[ratio], line_no, "vel_ratio");
        const auto acc_level = level(fields[ratio + 1], line_no, "acc_ratio");
        const auto blend_level = level(fields[ratio + 2], line_no, "blend_ratio");
        LocWaypoint waypoint;
        waypoint.space = type == 2 ? LocMotionSpace::JOINT : LocMotionSpace::CARTESIAN;
        if (type == 2)
            waypoint.target = std::move(joints);
        else
            waypoint.target = LocPose{pose};
        waypoint.vel_level = vel_level;
        waypoint.acc_level = acc_level;
        waypoint.blend_level = blend_level;
        waypoint.vel = number(fields[ratio + 3], line_no, "vel");
        waypoint.acc = number(fields[ratio + 4], line_no, "acc");
        waypoint.blend = number(fields[ratio + 5], line_no, "blend");
        if (waypoint.vel <= 0 || waypoint.acc <= 0 || waypoint.blend < 0)
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": invalid motion parameters");
        waypoint.has_motion_params = true;
        groups.back().push_back(std::move(waypoint));
    }
    if (groups.empty())
        throw std::runtime_error("CSV has no waypoints");
    if (static_cast<int>(groups.back().size()) != expected_total)
        throw std::runtime_error("CSV ends with an incomplete group");
    return groups;
}

} // namespace openmind::locomotion
