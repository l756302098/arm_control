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
    assert(defaults.csv_path == "config/waypoints-is25.csv");
    assert(std::ifstream(argv[1]).good());
    // Load the field export, including its legacy elapsed_ms column.
    const auto legacy = LoadWaypointGroups(argv[1]);
    assert(legacy.size() == 19);
    assert(legacy.front().size() == 2);
    assert(legacy.front().front().space == LocMotionSpace::JOINT);
    assert(legacy.front().front().vel == 1.8);
    assert(legacy.front().front().acc == 2.0);

    // Generate a small current-format fixture so the test is self-contained.
    const std::string current_path = "current_waypoints_test.csv";
    {
        std::ofstream file(current_path);
        file << "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,"
                "vel_ratio,acc_ratio,blend_ratio,vel,acc,blend\n";
        file << "1,2,1,0,0,0,0,0,0,,,,,,,L1,L1,L1,0.1,0.6,0\n";
        file << "2,2,2,0,0,0,0,0,0,0,0,0,0,0,0,L2,L2,L2,0.4,1,0.01\n";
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

    // A broken execution_index sequence must be rejected before robot startup.
    const std::string invalid_path = "invalid_waypoints_test.csv";
    {
        std::ofstream file(invalid_path);
        file << "execution_index,execution_total,type,x,y,z,rx,ry,rz,joint_1,joint_2,joint_3,joint_4,joint_5,joint_6,"
                "vel_ratio,acc_ratio,blend_ratio,vel,acc,blend\n";
        file << "2,2,1,0,0,0,0,0,0,,,,,,,L1,L1,L1,0.1,0.6,0\n";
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
