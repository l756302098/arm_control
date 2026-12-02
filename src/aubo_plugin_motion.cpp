#include "aubo_plugin_internal.h"
#include "log.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

namespace openmind::locomotion
{
namespace
{
struct UniversalWaypoint
{
    LocMotionSpace space;
    std::vector<double> target;
    double velocity;
    double acceleration;
    double radius;
    double duration;
};

// Match locomotion's Level2Value: level zero falls back to the default.
double level2Value(uint16_t level, const std::array<double, 5>& values, double fallback)
{
    return level == 0 ? fallback : values[level - 1];
}

std::vector<UniversalWaypoint> convertWaypointsToUniversal(const std::vector<LocWaypoint>& waypoints,
                                                            const AuboPluginConfig& config)
{
    std::vector<UniversalWaypoint> converted;
    converted.reserve(waypoints.size());
    for (const auto& wp : waypoints)
    {
        const bool joint = wp.space == LocMotionSpace::JOINT;
        const auto& velocities = joint ? config.joint_vel_list : config.line_vel_list;
        const auto& accelerations = joint ? config.joint_acc_list : config.line_acc_list;
        const auto& radii = joint ? config.joint_blend_radius_list : config.line_blend_radius_list;
        const auto& durations = joint ? config.joint_duration_list : config.line_duration_list;
        const auto target = joint ? std::get<std::vector<double>>(wp.target)
                                  : std::vector<double>(std::get<LocPose>(wp.target).values.begin(),
                                                        std::get<LocPose>(wp.target).values.end());
        const double velocity = level2Value(wp.vel_level, velocities, config.default_vel);
        const double acceleration = level2Value(wp.acc_level, accelerations, config.default_acc);
        const double radius = level2Value(wp.blend_level, radii, config.blend_radius);
        const double duration = level2Value(wp.duration_level, durations, config.default_duration);
        if (!std::isfinite(velocity) || !std::isfinite(acceleration) || !std::isfinite(radius)
            || !std::isfinite(duration) || velocity <= 0 || acceleration <= 0 || radius < 0 || duration < 0)
            throw std::runtime_error("invalid resolved waypoint motion parameters");
        converted.push_back({wp.space, target, velocity, acceleration, radius, duration});
    }
    return converted;
}

void validateWaypoints(const std::vector<LocWaypoint>& waypoints, const AuboPluginConfig& config)
{
    if (waypoints.empty())
        throw std::runtime_error("waypoints empty");
    if (config.default_acc <= 0 || config.default_vel <= 0 || config.blend_radius < 0)
        throw std::runtime_error("acc/vel must be positive and blend radius nonnegative");
    for (const auto& wp : waypoints)
    {
        if (wp.vel_level > 5 || wp.acc_level > 5 || wp.blend_level > 5 || wp.duration_level > 5)
            throw std::runtime_error("invalid waypoint level");
        if (wp.space == LocMotionSpace::JOINT
            && (!std::holds_alternative<std::vector<double>>(wp.target)
                || std::get<std::vector<double>>(wp.target).size() != 6))
            throw std::runtime_error("joint waypoint requires six joint values");
        if (wp.space == LocMotionSpace::CARTESIAN && !std::holds_alternative<LocPose>(wp.target))
            throw std::runtime_error("cartesian waypoint requires pose");
    }
    if (config.robot_ip.empty())
        throw std::runtime_error("robot IP required");
}

void logVector(const char* name, const std::vector<double>& values)
{
    if (values.size() != 6)
    {
        LOG_WARN("%s has %zu values; expected 6", name, values.size());
        return;
    }
    LOG_INFO("%s=[%.9f, %.9f, %.9f, %.9f, %.9f, %.9f]",
             name,
             values[0],
             values[1],
             values[2],
             values[3],
             values[4],
             values[5]);
}
} // namespace

// MoveX preserves the field plugin's two execution paths: sequential and
// RuntimeMachine batches (at most nine waypoints per batch).
Result AuboPlugin::MoveX(const std::vector<LocWaypoint>& waypoints) noexcept
{
    try
    {
        validateWaypoints(waypoints, config_);

        const auto universal_waypoints = convertWaypointsToUniversal(waypoints, config_);
        ensureRtde();
        auto& client = *session_->rpc;
        auto state = session_->state;
        auto rtde = session_->rtde;
        try
        {
            auto names = client.getRobotNames();
            if (names.empty())
                throw std::runtime_error("no robot available");
            auto robot = client.getRobotInterface(names.front());
            auto motion = robot->getMotionControl();
            auto robot_state = robot->getRobotState();
            LOG_INFO("MoveX begin: waypoints=%zu mode=%s",
                     waypoints.size(),
                     config_.mode == AuboPluginConfig::TrajectoryMode::Blend ? "blend" : "sequential");
            logVector("actual_start_joints_rad", robot_state->getJointPositions());
            logVector("actual_start_tcp_pose_m_rad", robot_state->getTcpPose());
            active_stop_ = [motion, robot]() -> Result {
                // Same SDK stopJoint operation as locomotion's Aubo::StopMotion.
                double stop_acc = 10.0;
                const auto joint_max_acc = robot->getRobotConfig()->getJointMaxAccelerations();
                if (!joint_max_acc.empty())
                    stop_acc = joint_max_acc.front();
                const int code = motion->stopJoint(stop_acc);
                LOG_WARN("StopMotion requested, stopJoint acc=%g result=%d", stop_acc, code);
                if (code != 0)
                    return {1, "stopJoint failed: " + std::to_string(code)};
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                while (std::chrono::steady_clock::now() < deadline)
                {
                    if (motion->getExecId() == -1 && motion->getQueueSize() == 0 && robot->getRobotState()->isSteady())
                    {
                        LOG_WARN("StopMotion confirmed: queue empty and robot steady");
                        return {};
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                return {1, "StopMotion confirmation timed out"};
            };
            auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
            while (!state->received && std::chrono::steady_clock::now() < deadline)
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (!state->received)
                throw std::runtime_error("RTDE status timeout");
            if (state->robot_mode != static_cast<int>(arcs::aubo_sdk::RobotModeType::Running))
                throw std::runtime_error("robot must already be Running");
            if (state->safety_mode != static_cast<int>(arcs::aubo_sdk::SafetyModeType::Normal))
                throw std::runtime_error("robot safety mode is not Normal");
            auto check_state = [&]() {
                if (config_.stop_requested && *config_.stop_requested)
                    throw std::runtime_error("interrupted by SIGINT");
                if (!rtde->hasConnected())
                    throw std::runtime_error("RTDE disconnected during motion");
                if (state->fault)
                    throw std::runtime_error("RTDE alarm during motion");
                if (state->robot_mode != static_cast<int>(arcs::aubo_sdk::RobotModeType::Running)
                    || state->safety_mode != static_cast<int>(arcs::aubo_sdk::SafetyModeType::Normal))
                    throw std::runtime_error("robot or safety mode changed during motion");
            };
            auto send = [&](const UniversalWaypoint& wp, size_t point_index) {
                check_state();
                const bool joint = wp.space == LocMotionSpace::JOINT;
                const auto& target = wp.target;
                LOG_INFO("SDK call point=%zu/%zu method=%s target=[%.9f, %.9f, %.9f, %.9f, %.9f, %.9f] "
                         "acceleration=%.9f velocity=%.9f blend_radius=%.9f duration=%.9f",
                         point_index,
                         waypoints.size(),
                         joint ? "moveJoint" : "moveLine",
                         target[0],
                         target[1],
                         target[2],
                         target[3],
                         target[4],
                         target[5],
                         wp.acceleration,
                         wp.velocity,
                         wp.radius,
                         wp.duration);
                int code;
                if (joint)
                    code = motion->moveJoint(target, wp.acceleration, wp.velocity, wp.radius, wp.duration);
                else
                    code = motion->moveLine(target, wp.acceleration, wp.velocity, wp.radius, wp.duration);
                LOG_INFO("SDK result point=%zu/%zu method=%s code=%d%s",
                         point_index,
                         waypoints.size(),
                         joint ? "moveJoint" : "moveLine",
                         code,
                         code == 13 ? " (MOVE_IGNORE: path too short)" : "");
                if (code != 0 && code != 13)
                    throw std::runtime_error("Aubo move failed: " + std::to_string(code));
                return code == 0;
            };
            auto wait_motion = [&](int target_line) {
                const auto end =
                    std::chrono::steady_clock::now() + std::chrono::milliseconds(config_.motion_timeout_ms);
                bool started = false;
                while (std::chrono::steady_clock::now() < end)
                {
                    check_state();
                    const int exec_id = motion->getExecId();
                    const int queue = motion->getQueueSize();
                    started |= exec_id >= 0 || queue > 0;
                    if (target_line >= 0)
                    {
                        if (state->line_number >= target_line && exec_id == -1 && queue == 0
                            && robot->getRobotState()->isSteady())
                        {
                            LOG_INFO("Blend motion arrived at line=%d", target_line);
                            return;
                        }
                    }
                    else if (started && exec_id == -1 && queue == 0 && robot->getRobotState()->isSteady())
                    {
                        LOG_INFO("Sequential motion arrived");
                        return;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                }
                throw std::runtime_error("motion timeout");
            };
            try
            {
                if (config_.mode == AuboPluginConfig::TrajectoryMode::Sequential || waypoints.size() < 2)
                {
                    LOG_INFO("MoveX sequential, waypoints=%zu", waypoints.size());
                    for (size_t i = 0; i < waypoints.size(); ++i)
                    {
                        check_state();
                        if (send(universal_waypoints[i], i + 1))
                            wait_motion(-1);
                    }
                }
                else
                {
                    LOG_INFO("MoveX blend, waypoints=%zu", waypoints.size());
                    const auto line_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
                    while (!state->line_received && std::chrono::steady_clock::now() < line_deadline)
                    {
                        check_state();
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    }
                    auto runtime = client.getRuntimeMachine();
                    for (size_t offset = 0; offset < waypoints.size(); offset += 9)
                    {
                        check_state();
                        const size_t end = std::min(offset + 9, waypoints.size());
                        if (!state->line_received)
                            LOG_WARN("RTDE line_number has not arrived; using initial line 0 as locomotion does");
                        if (runtime->start() != 0)
                            throw std::runtime_error("runtime start failed");
                        const int task = runtime->newTask();
                        if (task < 0)
                            throw std::runtime_error("runtime newTask failed");
                        try
                        {
                            int line = state->line_number;
                            bool any = false;
                            for (size_t i = offset; i < end; ++i)
                            {
                                check_state();
                                const int next_line = line + 1;
                                if (runtime->setLabel(next_line, "waypoint " + std::to_string(i + 1)) != 0)
                                    throw std::runtime_error("runtime setLabel failed");
                                if (send(universal_waypoints[i], i + 1))
                                {
                                    line = next_line;
                                    any = true;
                                }
                            }
                            if (any)
                                wait_motion(line);
                            LOG_INFO("Blend batch completed, start=%zu end=%zu", offset + 1, end);
                            runtime->stop();
                            const auto stopped_by = std::chrono::steady_clock::now() + std::chrono::seconds(5);
                            while (runtime->getStatus() != arcs::aubo_sdk::RuntimeState::Stopped
                                   && std::chrono::steady_clock::now() < stopped_by)
                                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                            if (runtime->getStatus() != arcs::aubo_sdk::RuntimeState::Stopped)
                                throw std::runtime_error("runtime stop timeout");
                            runtime->deleteTask(task);
                        }
                        catch (...)
                        {
                            runtime->stop();
                            runtime->deleteTask(task);
                            throw;
                        }
                    }
                }
            }
            catch (...)
            {
                auto stopped = StopMotion();
                if (!stopped.IsSuccess())
                    throw std::runtime_error("StopMotion failed: " + stopped.message);
                throw;
            }
            logVector("actual_end_joints_rad", robot_state->getJointPositions());
            logVector("actual_end_tcp_pose_m_rad", robot_state->getTcpPose());
            active_stop_ = {};
        }
        catch (...)
        {
            active_stop_ = {};
            throw;
        }
        return {};
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("MoveX failed: %s", error.what());
        return {1, error.what()};
    }
    catch (...)
    {
        return {1, "unknown Aubo error"};
    }
}
} // namespace openmind::locomotion
