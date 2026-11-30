#include "replay_config.h"

#include <cmath>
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
        auto number = line.substr(equal + 1);
        const auto start = number.find_first_not_of(" \t");
        if (start == std::string::npos)
            throw std::runtime_error("empty speed fraction");
        number = number.substr(start);
        number.erase(number.find_last_not_of(" \t\r") + 1);
        value = parseNumber(number, "speed_fraction");
        found = true;
    }
    if (!found)
        throw std::runtime_error("speed_fraction missing from " + path);
    return value;
}

} // namespace

std::string ReplayUsage()
{
    return "Usage: aubo_replay [--csv PATH] [--mode blend|sequential] "
           "[--ip ADDRESS --user NAME --password PASSWORD] "
           "[--speed-config PATH --speed-fraction 0..1] "
           "[--acc VALUE --vel VALUE --blend-radius VALUE] [--loop COUNT]";
}

ReplayOptions ParseReplayOptions(int argc, char** argv)
{
    ReplayOptions options;
    bool speed_override = false;
    bool speed_config_explicit = false;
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
        else if (name == "--speed-config")
        {
            options.speed_config_path = value();
            speed_config_explicit = true;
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
    if (!speed_override)
    {
        if (!speed_config_explicit && !std::ifstream(options.speed_config_path))
        {
            const std::string executable = argv[0];
            const auto slash = executable.find_last_of('/');
            if (slash != std::string::npos)
                options.speed_config_path = executable.substr(0, slash) + "/../config/speed_fraction.conf";
        }
        options.speed_fraction = loadSpeedFraction(options.speed_config_path);
    }
    if (options.speed_fraction < 0 || options.speed_fraction > 1)
        throw std::runtime_error("speed fraction must be between 0 and 1");
    if (options.robot.default_acc <= 0 || options.robot.default_vel <= 0 || options.robot.blend_radius < 0)
        throw std::runtime_error("acc and vel must be positive; blend radius must be nonnegative");
    return options;
}

} // namespace openmind::locomotion
