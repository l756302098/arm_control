#include "replay_config.h"

#include <cmath>
#include <array>
#include <sstream>
#include <unordered_map>
#include <fstream>
#include <stdexcept>

namespace openmind::locomotion
{
namespace
{
double parseNumber(const std::string& text, const std::string& name)
{
    try
    {
        size_t used = 0;
        const double value = std::stod(text, &used);
        if (used != text.size() || !std::isfinite(value))
            throw std::invalid_argument("invalid");
        return value;
    }
    catch (...)
    {
        throw std::runtime_error("invalid " + name + ": " + text);
    }
}

std::string trim(std::string value)
{
    const auto first = value.find_first_not_of(" \t\r");
    if (first == std::string::npos)
        return {};
    const auto last = value.find_last_not_of(" \t\r");
    return value.substr(first, last - first + 1);
}

double loadMotionConfig(const std::string& path, AuboPluginConfig& config)
{
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("cannot open motion configuration: " + path);
    const std::unordered_map<std::string, std::array<double, 5>*> lists = {
        {"line_vel_list", &config.line_vel_list},
        {"line_acc_list", &config.line_acc_list},
        {"line_blend_radius_list", &config.line_blend_radius_list},
        {"line_duration_list", &config.line_duration_list},
        {"joint_vel_list", &config.joint_vel_list},
        {"joint_acc_list", &config.joint_acc_list},
        {"joint_blend_radius_list", &config.joint_blend_radius_list},
        {"joint_duration_list", &config.joint_duration_list},
    };
    std::unordered_map<std::string, bool> seen;
    bool speed_seen = false;
    double speed_fraction = 0.0;
    std::string line;
    for (size_t line_no = 1; std::getline(file, line); ++line_no)
    {
        line = trim(line.substr(0, line.find('#')));
        if (line.empty())
            continue;
        const auto equal = line.find('=');
        if (equal == std::string::npos)
            throw std::runtime_error("invalid motion configuration line " + std::to_string(line_no));
        const auto key = trim(line.substr(0, equal));
        if (key == "speed_fraction")
        {
            if (speed_seen)
                throw std::runtime_error("duplicate speed_fraction in " + path);
            speed_fraction = parseNumber(trim(line.substr(equal + 1)), key);
            if (speed_fraction < 0 || speed_fraction > 1)
                throw std::runtime_error("speed fraction must be between 0 and 1");
            speed_seen = true;
            continue;
        }
        const auto found = lists.find(key);
        if (found == lists.end() || seen[key])
            throw std::runtime_error("unexpected or duplicate motion configuration key: " + key);
        seen[key] = true;
        std::istringstream values(line.substr(equal + 1));
        std::string value;
        for (size_t index = 0; index < 5; ++index)
        {
            if (!std::getline(values, value, ','))
                throw std::runtime_error("motion configuration requires five values: " + key);
            value = trim(value);
            const double number = parseNumber(value, key);
            if (number < 0 || ((key.find("vel_list") != std::string::npos || key.find("acc_list") != std::string::npos) && number == 0))
                throw std::runtime_error("invalid motion configuration value: " + key);
            (*found->second)[index] = number;
        }
        if (std::getline(values, value, ','))
            throw std::runtime_error("motion configuration has too many values: " + key);
    }
    if (seen.size() != lists.size())
        throw std::runtime_error("motion configuration missing level list in " + path);
    if (!speed_seen)
        throw std::runtime_error("speed_fraction missing from " + path);
    return speed_fraction;
}

} // namespace

std::string ReplayUsage()
{
    return "Usage: aubo_replay [--csv PATH] [--mode blend|sequential] "
           "[--ip ADDRESS --user NAME --password PASSWORD] "
           "[--motion-config PATH --speed-fraction 0..1] "
           "[--acc VALUE --vel VALUE --blend-radius VALUE] [--loop COUNT]";
}

ReplayOptions ParseReplayOptions(int argc, char** argv)
{
    ReplayOptions options;
    bool speed_override = false;
    bool motion_config_explicit = false;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const auto equals = arg.find('=');
        const std::string name = arg.substr(0, equals);
        const auto value = [&]() -> std::string {
            if (equals != std::string::npos)
            {
                if (equals + 1 == arg.size())
                    throw std::runtime_error("missing value for " + name);
                return arg.substr(equals + 1);
            }
            if (i + 1 >= argc)
                throw std::runtime_error("missing value for " + name);
            return argv[++i];
        };
        if (name == "--help" && equals == std::string::npos)
        {
            options.show_help = true;
            return options;
        }
        if (name == "--csv")
            options.csv_path = value();
        else if (name == "--motion-config")
        {
            options.motion_config_path = value();
            motion_config_explicit = true;
        }
        else if (name == "--speed-fraction")
        {
            options.speed_fraction = parseNumber(value(), name);
            speed_override = true;
        }
        else if (name == "--ip")
            options.robot.robot_ip = value();
        else if (name == "--user")
            options.robot.user_name = value();
        else if (name == "--password")
            options.robot.password = value();
        else if (name == "--mode")
        {
            const auto mode = value();
            if (mode == "blend")
                options.robot.mode = AuboPluginConfig::TrajectoryMode::Blend;
            else if (mode == "sequential")
                options.robot.mode = AuboPluginConfig::TrajectoryMode::Sequential;
            else
                throw std::runtime_error("--mode must be blend or sequential");
        }
        else if (name == "--acc")
            options.robot.default_acc = parseNumber(value(), name);
        else if (name == "--vel")
            options.robot.default_vel = parseNumber(value(), name);
        else if (name == "--blend-radius")
            options.robot.blend_radius = parseNumber(value(), name);
        else if (name == "--loop")
        {
            const auto count = value();
            if (count.empty() || count.find_first_not_of("0123456789") != std::string::npos)
                throw std::runtime_error("--loop must be an integer from 1 to 1000000");
            try
            {
                const auto parsed = std::stoull(count);
                if (parsed < 1 || parsed > 1000000)
                    throw std::out_of_range("loop");
                options.loop_count = static_cast<size_t>(parsed);
            }
            catch (...)
            {
                throw std::runtime_error("--loop must be an integer from 1 to 1000000");
            }
        }
        else
            throw std::runtime_error("unknown or incomplete option: " + arg);
    }
    if (!motion_config_explicit && !std::ifstream(options.motion_config_path))
    {
        const std::string executable = argv[0];
        const auto slash = executable.find_last_of('/');
        if (slash != std::string::npos)
            options.motion_config_path = executable.substr(0, slash) + "/../config/motion.conf";
    }
    const double configured_speed = loadMotionConfig(options.motion_config_path, options.robot);
    if (!speed_override)
        options.speed_fraction = configured_speed;
    if (options.speed_fraction < 0 || options.speed_fraction > 1)
        throw std::runtime_error("speed fraction must be between 0 and 1");
    if (options.robot.default_acc <= 0 || options.robot.default_vel <= 0 || options.robot.blend_radius < 0)
        throw std::runtime_error("acc and vel must be positive; blend radius must be nonnegative");
    return options;
}

} // namespace openmind::locomotion
