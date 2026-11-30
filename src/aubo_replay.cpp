#include "aubo_plugin.h"
#include "log.h"

#include <array>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
volatile std::sig_atomic_t g_sigint = 0;

void onSigint(int)
{
    g_sigint = 1;
}

void checkInterrupted()
{
    if (g_sigint)
        throw std::runtime_error("interrupted by SIGINT");
}

struct Waypoint
{
    int index;
    int total;
    int type;
    std::array<double, 6> pose;
    std::array<double, 6> joints;
    uint16_t vel_level;
    uint16_t acc_level;
    uint16_t blend_level;
    double vel;
    double acc;
    double blend;
};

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
        double value = std::stod(field, &used);
        if (used != field.size() || !std::isfinite(value))
            throw std::invalid_argument("invalid");
        return value;
    }
    catch (...)
    {
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    }
}

long long integer(const std::string& field, size_t line, const char* name)
{
    double value = number(field, line, name);
    if (std::floor(value) != value || value < 0 || value > 1e12)
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    return static_cast<long long>(value);
}

uint16_t level(const std::string& field, size_t line, const char* name)
{
    if (field.size() != 2 || field[0] != 'L' || field[1] < '1' || field[1] > '5')
        throw std::runtime_error("CSV line " + std::to_string(line) + ": invalid " + name);
    return static_cast<uint16_t>(field[1] - '0');
}

std::vector<Waypoint> load(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("cannot open CSV: " + path);
    std::string line;
    // Field logs may use Windows CRLF line endings.
    auto strip_cr = [](std::string& value) {
        if (!value.empty() && value.back() == '\r')
            value.pop_back();
    };
    if (!std::getline(file, line))
        throw std::runtime_error("CSV is empty");
    strip_cr(line);
    const std::string header_prefix =
        "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,";
    const std::string header_suffix = "vel_ratio,acc_ratio,blend_ratio,vel,acc,blend";
    const bool legacy_elapsed_column = line == header_prefix + "elapsed_ms," + header_suffix;
    if (!legacy_elapsed_column && line != header_prefix + header_suffix)
        throw std::runtime_error("unexpected CSV header");
    std::vector<Waypoint> result;
    for (size_t line_no = 2; std::getline(file, line); ++line_no)
    {
        strip_cr(line);
        if (line.empty())
            continue;
        auto fields = split(line);
        if (fields.size() != (legacy_elapsed_column ? 22u : 21u))
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": wrong field count");
        Waypoint point{};
        point.index = static_cast<int>(integer(fields[0], line_no, "execution_index"));
        point.total = static_cast<int>(integer(fields[1], line_no, "execution_total"));
        point.type = static_cast<int>(integer(fields[2], line_no, "type"));
        if (point.index < 1 || point.total < point.index || (point.type != 1 && point.type != 2))
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": invalid waypoint metadata");
        for (size_t i = 0; i < 6; ++i)
            point.pose[i] = number(fields[3 + i], line_no, "pose");
        for (size_t i = 0; i < 6; ++i)
        {
            if (point.type == 2)
                point.joints[i] = number(fields[9 + i], line_no, "joint");
            else if (!fields[9 + i].empty())
                throw std::runtime_error("CSV line " + std::to_string(line_no) + ": unexpected joints");
        }
        const size_t ratio_index = legacy_elapsed_column ? 16 : 15;
        point.vel_level = level(fields[ratio_index], line_no, "vel_ratio");
        point.acc_level = level(fields[ratio_index + 1], line_no, "acc_ratio");
        point.blend_level = level(fields[ratio_index + 2], line_no, "blend_ratio");
        point.vel = number(fields[ratio_index + 3], line_no, "vel");
        point.acc = number(fields[ratio_index + 4], line_no, "acc");
        point.blend = number(fields[ratio_index + 5], line_no, "blend");
        if (point.vel <= 0 || point.acc <= 0 || point.blend < 0)
            throw std::runtime_error("CSV line " + std::to_string(line_no) + ": invalid motion parameters");
        if (result.empty())
        {
            if (point.index != 1)
                throw std::runtime_error("CSV must start with execution_index=1");
        }
        else
        {
            const auto& previous = result.back();
            if (previous.index == previous.total)
            {
                if (point.index != 1)
                    throw std::runtime_error("CSV line " + std::to_string(line_no) + ": new group must start at 1");
            }
            else if (point.index != previous.index + 1 || point.total != previous.total)
                throw std::runtime_error("CSV line " + std::to_string(line_no) + ": incomplete or inconsistent group");
        }
        result.push_back(point);
    }
    if (result.empty())
        throw std::runtime_error("CSV has no waypoints");
    if (result.back().index != result.back().total)
        throw std::runtime_error("CSV ends with an incomplete group");
    return result;
}

double loadSpeedFraction(const std::string& path)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("cannot open speed configuration: " + path);
    std::string line;
    bool found = false;
    double value = 0.0;
    for (size_t line_no = 1; std::getline(file, line); ++line_no)
    {
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos || line[first] == '#')
            continue;
        const auto equal = line.find('=', first);
        if (equal == std::string::npos)
            throw std::runtime_error("invalid speed configuration line " + std::to_string(line_no));
        auto key = line.substr(first, equal - first);
        key.erase(key.find_last_not_of(" \t") + 1);
        if (key != "speed_fraction" || found)
            throw std::runtime_error("unexpected or duplicate speed configuration key");
        auto text = line.substr(equal + 1);
        const auto begin = text.find_first_not_of(" \t");
        if (begin == std::string::npos)
            throw std::runtime_error("empty speed fraction");
        text = text.substr(begin);
        text.erase(text.find_last_not_of(" \t\r") + 1);
        value = number(text, line_no, "speed_fraction");
        found = true;
    }
    if (!found)
        throw std::runtime_error("speed_fraction missing from " + path);
    return value;
}

} // namespace

int main(int argc, char** argv)
{
    std::signal(SIGINT, onSigint);
    if (log_init() != 0)
    {
        std::cerr << "aubo_replay: cannot initialize file logging\n";
        return 1;
    }
    struct LogScope
    {
        ~LogScope()
        {
            log_deinit();
        }
    } log_scope;
    std::string csv = "config/waypoints.csv";
    std::string speed_config = "config/speed_fraction.conf";
    bool speed_config_explicit = false;
    bool speed_override = false;
    double speed_fraction = 0.2;
    std::string ip = "192.168.192.10";
    std::string user = "aubo";
    std::string password = "123456";
    double acc = 0.2, vel = 0.2;
    double blend_radius = 0.01;
    size_t loop_count = 1;
    auto mode = openmind::locomotion::AuboPluginConfig::TrajectoryMode::Blend;
    try
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string arg = argv[i];
            const auto equals = arg.find('=');
            const std::string option = arg.substr(0, equals);
            const auto value = [&]() -> std::string {
                if (equals != std::string::npos)
                {
                    if (equals + 1 == arg.size())
                        throw std::runtime_error("missing value for " + option);
                    return arg.substr(equals + 1);
                }
                if (i + 1 >= argc)
                    throw std::runtime_error("missing value for " + option);
                return argv[++i];
            };
            if (option == "--help" && equals == std::string::npos)
            {
                std::cout << "Usage: aubo_replay [--csv PATH] [--mode blend|sequential] "
                             "[--ip ADDRESS --user NAME --password PASSWORD] "
                             "[--speed-config PATH --speed-fraction 0..1] "
                             "[--acc VALUE --vel VALUE --blend-radius VALUE] [--loop COUNT]\n";
                return 0;
            }
            if (option == "--csv")
                csv = value();
            else if (option == "--speed-config")
            {
                speed_config = value();
                speed_config_explicit = true;
            }
            else if (option == "--speed-fraction")
            {
                speed_fraction = number(value(), 0, "speed_fraction");
                speed_override = true;
            }
            else if (option == "--ip")
                ip = value();
            else if (option == "--user")
                user = value();
            else if (option == "--password")
                password = value();
            else if (option == "--mode")
            {
                const std::string selected = value();
                if (selected == "blend")
                    mode = openmind::locomotion::AuboPluginConfig::TrajectoryMode::Blend;
                else if (selected == "sequential")
                    mode = openmind::locomotion::AuboPluginConfig::TrajectoryMode::Sequential;
                else
                    throw std::runtime_error("--mode must be blend or sequential");
            }
            else if (option == "--acc")
                acc = number(value(), 0, "acc");
            else if (option == "--vel")
                vel = number(value(), 0, "vel");
            else if (option == "--blend-radius")
                blend_radius = number(value(), 0, "blend-radius");
            else if (option == "--loop")
            {
                const std::string count_text = value();
                if (count_text.empty() || count_text.find_first_not_of("0123456789") != std::string::npos)
                    throw std::runtime_error("--loop must be an integer from 1 to 1000000");
                const auto count = std::stoull(count_text);
                if (count < 1 || count > 1000000)
                    throw std::runtime_error("--loop must be an integer from 1 to 1000000");
                loop_count = static_cast<size_t>(count);
            }
            else
                throw std::runtime_error("unknown or incomplete option: " + arg);
        }
        if (acc <= 0 || vel <= 0)
            throw std::runtime_error("acc and vel must be positive");
        if (!speed_override)
        {
            if (!speed_config_explicit && !std::ifstream(speed_config))
            {
                const std::string executable = argv[0];
                const auto slash = executable.find_last_of('/');
                if (slash != std::string::npos)
                    speed_config = executable.substr(0, slash) + "/../config/speed_fraction.conf";
            }
            speed_fraction = loadSpeedFraction(speed_config);
        }
        if (speed_fraction < 0.0 || speed_fraction > 1.0)
            throw std::runtime_error("speed fraction must be between 0 and 1");
        auto points = load(csv);
        LOG_INFO("Loaded %zu waypoints from %s", points.size(), csv.c_str());
        std::cout << "Loaded " << points.size() << " waypoints from " << csv << "\n";
        openmind::locomotion::AuboPluginConfig config;
        config.robot_ip = ip;
        config.user_name = user;
        config.password = password;
        config.mode = mode;
        config.default_acc = acc;
        config.default_vel = vel;
        config.blend_radius = blend_radius;
        config.stop_requested = &g_sigint;
        openmind::locomotion::AuboPlugin plugin(config);
        double actual_fraction = 0.0;
        auto speed_result = plugin.SetSpeedFraction(speed_fraction, actual_fraction);
        if (!speed_result.IsSuccess())
            throw std::runtime_error(speed_result.message);
        checkInterrupted();
        std::cout << "Speed fraction confirmed: " << actual_fraction << "\n";
        LOG_INFO("Speed fraction confirmed: requested=%g actual=%g", speed_fraction, actual_fraction);
        LOG_INFO("Executing on robot %s, mode=%s, acc=%g, vel=%g, blend_radius=%g",
                 ip.c_str(),
                 mode == openmind::locomotion::AuboPluginConfig::TrajectoryMode::Blend ? "blend" : "sequential",
                 acc,
                 vel,
                 blend_radius);
        std::cout << "Executing on robot " << ip << "\n";
        for (size_t loop = 1; loop <= loop_count; ++loop)
        {
            checkInterrupted();
            std::cout << "Loop " << loop << "/" << loop_count << " started\n";
            LOG_INFO("Loop %zu/%zu started", loop, loop_count);
            size_t group_number = 0;
            for (size_t begin = 0; begin < points.size();)
            {
                checkInterrupted();
                const size_t end = begin + static_cast<size_t>(points[begin].total);
                if (end > points.size())
                    throw std::runtime_error("incomplete waypoint group");
                if (mode == openmind::locomotion::AuboPluginConfig::TrajectoryMode::Blend && end - begin >= 10)
                    throw std::runtime_error("blend group exceeds Aubo limit of 9 points");
                std::vector<openmind::locomotion::LocWaypoint> group;
                group.reserve(end - begin);
                for (size_t i = begin; i < end; ++i)
                {
                    const auto& point = points[i];
                    openmind::locomotion::LocWaypoint waypoint;
                    if (point.type == 2)
                        waypoint =
                            openmind::locomotion::LocWaypoint::MakeJoint({point.joints.begin(), point.joints.end()},
                                                                         point.vel_level,
                                                                         point.acc_level,
                                                                         point.blend_level);
                    else
                        waypoint = openmind::locomotion::LocWaypoint::MakeCartesian(
                            {point.pose}, point.vel_level, point.acc_level, point.blend_level);
                    waypoint.vel = point.vel;
                    waypoint.acc = point.acc;
                    waypoint.blend = point.blend;
                    waypoint.has_motion_params = true;
                    group.push_back(std::move(waypoint));
                    LOG_INFO("Waypoint %d/%d type=%d vel=L%u(%g) acc=L%u(%g) blend=L%u(%g)",
                             point.index,
                             point.total,
                             point.type,
                             point.vel_level,
                             point.vel,
                             point.acc_level,
                             point.acc,
                             point.blend_level,
                             point.blend);
                }
                ++group_number;
                LOG_INFO("Group %zu: %zu waypoints", group_number, group.size());
                std::cout << "Group " << group_number << " (" << group.size() << " points)\n";
                auto result = plugin.MoveX(group);
                if (!result.IsSuccess())
                    throw std::runtime_error("loop " + std::to_string(loop) + ", group " + std::to_string(group_number)
                                             + ": " + result.message);
                checkInterrupted();
                LOG_INFO("Group %zu completed", group_number);
                begin = end;
            }
            checkInterrupted();
            std::cout << "Loop " << loop << "/" << loop_count << " completed\n";
            LOG_INFO("Loop %zu/%zu completed", loop, loop_count);
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("Replay failed: %s", error.what());
        std::cerr << "aubo_replay: " << error.what() << "\n";
        return g_sigint && std::string(error.what()).find("StopMotion failed") == std::string::npos ? 130 : 1;
    }
}
