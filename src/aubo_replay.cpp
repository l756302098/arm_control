#include "aubo_plugin.h"
#include "log.h"
#include "replay_config.h"
#include "waypoint_csv.h"

#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>

namespace
{
volatile std::sig_atomic_t stop_requested = 0;

// A signal handler only sets a flag; SDK calls run in the normal motion thread.
void onSigint(int)
{
    stop_requested = 1;
}

void checkInterrupted()
{
    if (stop_requested)
        throw std::runtime_error("interrupted by SIGINT");
}

struct LogScope
{
    ~LogScope()
    {
        log_deinit();
    }
};

void logGroup(const openmind::locomotion::WaypointGroup& group, size_t group_number)
{
    LOG_INFO("Group %zu: %zu waypoints", group_number, group.size());
    for (size_t i = 0; i < group.size(); ++i)
    {
        const auto& point = group[i];
        LOG_INFO("Waypoint %zu/%zu type=%s vel=L%u(%g) acc=L%u(%g) blend=L%u(%g)",
                 i + 1,
                 group.size(),
                 point.space == openmind::locomotion::LocMotionSpace::JOINT ? "joint" : "line",
                 point.vel_level,
                 point.vel,
                 point.acc_level,
                 point.acc,
                 point.blend_level,
                 point.blend);
    }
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
    LogScope log_scope;
    try
    {
        const auto options = openmind::locomotion::ParseReplayOptions(argc, argv);
        if (options.show_help)
        {
            std::cout << openmind::locomotion::ReplayUsage() << '\n';
            return 0;
        }

        // Validate the complete trajectory before powering on or moving the robot.
        const auto groups = openmind::locomotion::LoadWaypointGroups(options.csv_path);
        if (options.robot.mode == openmind::locomotion::AuboPluginConfig::TrajectoryMode::Blend)
        {
            for (const auto& group : groups)
                if (group.size() > 9)
                    throw std::runtime_error("blend group exceeds Aubo limit of 9 points");
        }
        LOG_INFO("Loaded %zu groups from %s", groups.size(), options.csv_path.c_str());
        std::cout << "Loaded " << groups.size() << " groups from " << options.csv_path << '\n';
        checkInterrupted();

        auto robot_config = options.robot;
        robot_config.stop_requested = &stop_requested;
        openmind::locomotion::AuboPlugin plugin(robot_config);
        double actual_fraction = 0.0;
        const auto speed = plugin.SetSpeedFraction(options.speed_fraction, actual_fraction);
        if (!speed.IsSuccess())
            throw std::runtime_error(speed.message);
        checkInterrupted();
        LOG_INFO("Speed fraction confirmed: requested=%g actual=%g", options.speed_fraction, actual_fraction);
        std::cout << "Speed fraction confirmed: " << actual_fraction << '\n';

        // One plugin instance keeps its RPC and RTDE connections across all loops.
        for (size_t loop = 1; loop <= options.loop_count; ++loop)
        {
            checkInterrupted();
            std::cout << "Loop " << loop << '/' << options.loop_count << " started\n";
            LOG_INFO("Loop %zu/%zu started", loop, options.loop_count);
            for (size_t i = 0; i < groups.size(); ++i)
            {
                checkInterrupted();
                logGroup(groups[i], i + 1);
                std::cout << "Group " << i + 1 << " (" << groups[i].size() << " points)\n";
                const auto result = plugin.MoveX(groups[i]);
                if (!result.IsSuccess())
                    throw std::runtime_error("loop " + std::to_string(loop) + ", group " + std::to_string(i + 1) + ": "
                                             + result.message);
                checkInterrupted();
                LOG_INFO("Group %zu completed", i + 1);
            }
            std::cout << "Loop " << loop << '/' << options.loop_count << " completed\n";
            LOG_INFO("Loop %zu/%zu completed", loop, options.loop_count);
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("Replay failed: %s", error.what());
        std::cerr << "aubo_replay: " << error.what() << '\n';
        return stop_requested && std::string(error.what()).find("StopMotion failed") == std::string::npos ? 130 : 1;
    }
}
