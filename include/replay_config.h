#pragma once

#include "aubo_plugin.h"

#include <cstddef>
#include <string>

namespace openmind::locomotion
{
struct ReplayOptions
{
    std::string csv_path = "config/waypoints-is25.csv";
    std::string speed_config_path = "config/speed_fraction.conf";
    double speed_fraction = 0.2;
    size_t loop_count = 1;
    bool show_help = false;
    AuboPluginConfig robot;
};

// Accepts both --name value and --name=value. Reads the speed config unless overridden.
ReplayOptions ParseReplayOptions(int argc, char** argv);
std::string ReplayUsage();

} // namespace openmind::locomotion
