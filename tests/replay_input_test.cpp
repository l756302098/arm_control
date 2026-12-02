#include "replay_config.h"
#include "waypoint_csv.h"

#include <cassert>
#include <cstdio>
#include <fstream>
#include <stdexcept>
#include <string>

using namespace openmind::locomotion;

int main(int argc, char** argv)
{
    assert(argc == 2);
    char* default_options[] = {argv[0]};
    const auto defaults = ParseReplayOptions(1, default_options);
    const AuboPluginConfig direct_config;
    assert(direct_config.line_vel_list[0] > 0);
    assert(direct_config.line_acc_list[0] > 0);
    assert(direct_config.joint_vel_list[4] == 1.8);
    assert(direct_config.joint_acc_list[4] == 2.0);
    assert(defaults.csv_path == "config/waypoints-is25.csv");
    assert(defaults.speed_fraction == 0.2);
    assert(std::ifstream(argv[1]).good());
    // Load the field export, including its legacy elapsed_ms column.
    const auto legacy = LoadWaypointGroups(argv[1]);
    assert(legacy.size() == 19);
    assert(legacy.front().size() == 2);
    assert(legacy.front().front().space == LocMotionSpace::JOINT);
    assert(legacy.front().front().vel_level == 5);
    assert(legacy.front().front().acc_level == 5);
    assert(legacy.front().front().blend_level == 5);

    // Generate a small current-format fixture so the test is self-contained.
    const std::string current_path = "current_waypoints_test.csv";
    {
        std::ofstream file(current_path);
        file << "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,"
                "vel_ratio,acc_ratio,blend_ratio\n";
        file << "1,2,1,0,0,0,0,0,0,,,,,,,L1,L1,L1\n";
        file << "2,2,2,0,0,0,0,0,0,0,0,0,0,0,0,L2,L2,L2\n";
    }
    const auto current = LoadWaypointGroups(current_path);
    std::remove(current_path.c_str());
    assert(current.size() == 1);
    assert(current.front().size() == 2);
    assert(current.front().front().space == LocMotionSpace::CARTESIAN);

    char command[] = "aubo_replay";
    char loop[] = "--loop=30";
    char speed[] = "--speed-fraction=0.1";
    char mode[] = "--mode=sequential";
    char* options[] = {command, loop, speed, mode};
    const auto parsed = ParseReplayOptions(4, options);
    assert(parsed.loop_count == 30);
    assert(parsed.speed_fraction == 0.1);
    assert(parsed.robot.mode == AuboPluginConfig::TrajectoryMode::Sequential);
    assert(parsed.robot.line_vel_list[1] == 0.3);
    assert(parsed.robot.joint_acc_list[4] == 2.0);

    const std::string motion_path = "motion_levels_test.conf";
    {
        std::ofstream file(motion_path);
        file << "speed_fraction=0.6\n";
        file << "line_vel_list=0.2,0.3,0.4,0.5,0.6\n";
        file << "line_acc_list=1,1,1,1,1\n";
        file << "line_blend_radius_list=0,0,0,0,0\n";
        file << "line_duration_list=0,0,0,0,0\n";
        file << "joint_vel_list=1,2,3,4,5\n";
        file << "joint_acc_list=1,2,3,4,5\n";
        file << "joint_blend_radius_list=0,0,0,0,0\n";
        file << "joint_duration_list=0,0,0,0,0\n";
    }
    char motion_flag[] = "--motion-config=motion_levels_test.conf";
    char* motion_args[] = {command, speed, motion_flag};
    const auto custom = ParseReplayOptions(3, motion_args);
    assert(custom.robot.joint_vel_list[4] == 5.0);
    assert(custom.speed_fraction == 0.1);
    char* configured_args[] = {command, motion_flag};
    const auto configured = ParseReplayOptions(2, configured_args);
    assert(configured.speed_fraction == 0.6);
    std::remove(motion_path.c_str());


    // A broken execution_index sequence must be rejected before robot startup.
    const std::string invalid_path = "invalid_waypoints_test.csv";
    {
        std::ofstream file(invalid_path);
        file << "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,"
                "vel_ratio,acc_ratio,blend_ratio\n";
        file << "2,2,1,0,0,0,0,0,0,,,,,,,L1,L1,L1\n";
    }
    bool rejected = false;
    try
    {
        LoadWaypointGroups(invalid_path);
    }
    catch (const std::runtime_error&)
    {
        rejected = true;
    }
    std::remove(invalid_path.c_str());
    assert(rejected);
}
