#include "aubo_plugin.h"
#include "log.h"

#include <aubo/error_stack/error_stack.h>
#include <aubo_sdk/rpc.h>
#include <aubo_sdk/rtde.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>

namespace openmind::locomotion
{
struct RtdeState
{
    std::atomic<bool> received{false};
    std::atomic<int> robot_mode{-1};
    std::atomic<int> safety_mode{-1};
    std::atomic<int> line_number{0};
    std::atomic<bool> line_received{false};
    std::atomic<bool> fault{false};
};

struct AuboPlugin::Session
{
    std::shared_ptr<arcs::aubo_sdk::RpcClient> rpc;
    std::shared_ptr<arcs::aubo_sdk::RtdeClient> rtde;
    std::shared_ptr<RtdeState> state;
};

LocWaypoint
LocWaypoint::MakeJoint(const std::vector<double>& joints, uint16_t vel, uint16_t acc, uint16_t blend, uint16_t duration)
{
    LocWaypoint wp;
    wp.space = LocMotionSpace::JOINT;
    wp.target = joints;
    wp.vel_level = vel;
    wp.acc_level = acc;
    wp.blend_level = blend;
    wp.duration_level = duration;
    return wp;
}

LocWaypoint
LocWaypoint::MakeCartesian(const LocPose& pose, uint16_t vel, uint16_t acc, uint16_t blend, uint16_t duration)
{
    LocWaypoint wp;
    wp.space = LocMotionSpace::CARTESIAN;
    wp.target = pose;
    wp.vel_level = vel;
    wp.acc_level = acc;
    wp.blend_level = blend;
    wp.duration_level = duration;
    return wp;
}

AuboPlugin::AuboPlugin(AuboPluginConfig config)
    : config_(std::move(config))
{
}

AuboPlugin::~AuboPlugin()
{
    active_stop_ = {};
    if (!session_)
        return;
    try
    {
        if (session_->rtde)
        {
            session_->rtde->removeTopic(false, 0);
            session_->rtde->removeTopic(false, 1);
            session_->rtde->removeTopic(false, 10);
            session_->rtde->logout();
            session_->rtde->disconnect();
        }
        if (session_->rpc)
        {
            session_->rpc->logout();
            session_->rpc->disconnect();
        }
        LOG_INFO("Aubo RPC and RTDE sessions closed");
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("Aubo session cleanup failed: %s", error.what());
    }
}

Result AuboPlugin::StopMotion() noexcept
{
    if (!active_stop_)
        return {};
    try
    {
        return active_stop_();
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("StopMotion failed: %s", error.what());
        return {1, error.what()};
    }
    catch (...)
    {
        LOG_ERROR("StopMotion failed with unknown error");
        return {1, "unknown StopMotion error"};
    }
}

Result AuboPlugin::SetSpeedFraction(double fraction, double& actual) noexcept
{
    try
    {
        if (!std::isfinite(fraction) || fraction < 0.0 || fraction > 1.0)
            return {1, "speed fraction must be between 0 and 1"};
        if (session_)
            return {1, "speed fraction already initialized"};
        auto client = std::make_shared<arcs::aubo_sdk::RpcClient>();
        client->setRequestTimeout(config_.request_timeout_ms);
        if (client->connect(config_.robot_ip, config_.rpc_port) != 0)
            throw std::runtime_error("RPC connect failed while setting speed fraction");
        try
        {
            if (client->login(config_.user_name, config_.password) != 0)
                throw std::runtime_error("RPC login failed while setting speed fraction");
            auto names = client->getRobotNames();
            if (names.empty())
                throw std::runtime_error("no robot available");
            auto robot = client->getRobotInterface(names.front());
            auto state = robot->getRobotState();
            auto manage = robot->getRobotManage();
            using arcs::aubo_sdk::RobotModeType;
            using arcs::aubo_sdk::SafetyModeType;
            auto safety = state->getSafetyModeType();
            if (safety != SafetyModeType::Normal && safety != SafetyModeType::Undefined
                && safety != SafetyModeType::ReducedMode)
                throw std::runtime_error("robot safety mode blocks power-on: "
                                         + std::to_string(static_cast<int>(safety)));
            auto wait_mode = [&](RobotModeType target, const char* name) {
                const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
                while (std::chrono::steady_clock::now() < deadline)
                {
                    if (config_.stop_requested && *config_.stop_requested)
                        throw std::runtime_error("interrupted by SIGINT during power-on");
                    safety = state->getSafetyModeType();
                    if (safety != SafetyModeType::Normal && safety != SafetyModeType::Undefined
                        && safety != SafetyModeType::ReducedMode)
                        throw std::runtime_error("safety mode changed during power-on");
                    const auto current = state->getRobotModeType();
                    if (current == target || (target == RobotModeType::Idle && current == RobotModeType::Running))
                        return;
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                }
                throw std::runtime_error(std::string("timeout waiting for robot mode ") + name);
            };
            auto mode = state->getRobotModeType();
            LOG_INFO("Robot mode before startup: %d", static_cast<int>(mode));
            if (mode == RobotModeType::PowerOff)
            {
                const int code = manage->poweron();
                LOG_INFO("poweron result=%d", code);
                if (code != 0)
                    throw std::runtime_error("poweron failed: " + std::to_string(code));
                wait_mode(RobotModeType::Idle, "Idle");
                mode = state->getRobotModeType();
            }
            else if (mode == RobotModeType::PowerOn)
            {
                wait_mode(RobotModeType::Idle, "Idle");
                mode = state->getRobotModeType();
            }
            if (mode == RobotModeType::Idle)
            {
                const int code = manage->startup();
                LOG_INFO("startup result=%d", code);
                if (code != 0)
                    throw std::runtime_error("startup failed: " + std::to_string(code));
                wait_mode(RobotModeType::Running, "Running");
            }
            else if (mode != RobotModeType::Running)
            {
                throw std::runtime_error("unsupported robot mode before startup: "
                                         + std::to_string(static_cast<int>(mode)));
            }
            if (state->getSafetyModeType() != SafetyModeType::Normal)
                throw std::runtime_error("robot safety mode is not Normal after startup");
            LOG_INFO("Robot confirmed Running before speed fraction setup");
            auto motion = robot->getMotionControl();
            const int code = motion->setSpeedFraction(fraction);
            if (code != 0)
                throw std::runtime_error("setSpeedFraction failed: " + std::to_string(code));
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            do
            {
                actual = motion->getSpeedFraction();
                if (std::isfinite(actual) && std::abs(actual - fraction) <= 0.001)
                    break;
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
            } while (std::chrono::steady_clock::now() < deadline);
            if (!std::isfinite(actual) || std::abs(actual - fraction) > 0.001)
                throw std::runtime_error("speed fraction readback mismatch: requested=" + std::to_string(fraction)
                                         + " actual=" + std::to_string(actual));
            LOG_INFO("Speed fraction set and confirmed: requested=%g actual=%g", fraction, actual);
            session_ = std::make_unique<Session>();
            session_->rpc = client;
            LOG_INFO("RPC session retained for all trajectory groups");
        }
        catch (...)
        {
            client->logout();
            client->disconnect();
            throw;
        }
        return {};
    }
    catch (const std::exception& error)
    {
        LOG_ERROR("SetSpeedFraction failed: %s", error.what());
        return {1, error.what()};
    }
    catch (...)
    {
        LOG_ERROR("SetSpeedFraction failed with unknown error");
        return {1, "unknown speed fraction error"};
    }
}

Result AuboPlugin::MoveX(const std::vector<LocWaypoint>& waypoints) noexcept
{
    try
    {
        if (waypoints.empty())
            return {1, "waypoints empty"};
        if (config_.default_acc <= 0 || config_.default_vel <= 0 || config_.blend_radius < 0)
            return {1, "acc/vel must be positive and blend radius nonnegative"};
        for (const auto& wp : waypoints)
        {
            if (wp.vel_level > 5 || wp.acc_level > 5 || wp.blend_level > 5 || wp.duration_level)
                return {1, "invalid level or unsupported duration level"};
            if (wp.has_motion_params
                && (!std::isfinite(wp.vel) || !std::isfinite(wp.acc) || !std::isfinite(wp.blend) || wp.vel <= 0
                    || wp.acc <= 0 || wp.blend < 0))
                return {1, "invalid per-waypoint motion parameters"};
            if (wp.space == LocMotionSpace::JOINT
                && (!std::holds_alternative<std::vector<double>>(wp.target)
                    || std::get<std::vector<double>>(wp.target).size() != 6))
                return {1, "joint waypoint requires six joint values"};
            if (wp.space == LocMotionSpace::CARTESIAN && !std::holds_alternative<LocPose>(wp.target))
                return {1, "cartesian waypoint requires pose"};
        }
        if (config_.robot_ip.empty())
            return {1, "robot IP required"};

        if (!session_ || !session_->rpc || !session_->rpc->hasConnected())
            throw std::runtime_error("RPC session is not initialized; call SetSpeedFraction first");
        auto state = session_->state;
        auto rtde = session_->rtde;
        if (!rtde)
        {
            state = std::make_shared<RtdeState>();
            rtde = std::make_shared<arcs::aubo_sdk::RtdeClient>();
            if (rtde->connect(config_.robot_ip, config_.rtde_port) != 0)
                throw std::runtime_error("RTDE connect failed");
            if (rtde->login(config_.user_name, config_.password) != 0)
                throw std::runtime_error("RTDE login failed");
            auto subscribe = [&](const std::vector<std::string>& names,
                                 int frequency,
                                 int channel,
                                 std::function<void(arcs::aubo_sdk::InputParser&)> callback) {
                if (rtde->setTopic(false, names, frequency, channel) != channel
                    || rtde->subscribe(channel, std::move(callback)) != 0)
                    throw std::runtime_error("RTDE subscribe failed on channel " + std::to_string(channel));
            };
            subscribe({"R1_message"}, 10, 0, [state](arcs::aubo_sdk::InputParser& parser) {
                for (const auto& msg : parser.popRobotMsgVector())
                {
                    std::string description = arcs::error_stack::errorCode2Str(msg.code);
                    for (const auto& arg : msg.args)
                    {
                        auto pos = description.find("{}");
                        if (pos != std::string::npos)
                            description.replace(pos, 2, arg);
                    }
                    std::cerr << "[AUBO alarm] level=" << static_cast<int>(msg.level) << " source=" << msg.source
                              << " code=" << msg.code << " message=" << description << "\n";
                    LOG_WARN("AUBO message level=%d source=%s code=%d: %s",
                             static_cast<int>(msg.level),
                             msg.source.c_str(),
                             msg.code,
                             description.c_str());
                    if (static_cast<int>(msg.level) <= 1)
                        state->fault = true;
                }
            });
            subscribe({"line_number"}, 20, 1, [state](arcs::aubo_sdk::InputParser& parser) {
                const int line = parser.popInt32();
                state->line_number = line;
                if (!state->line_received.exchange(true))
                    LOG_INFO("First RTDE line_number=%d", line);
            });
            subscribe({"R1_robot_mode", "R1_safety_mode", "runtime_state", "R1_target_speed_fraction"},
                      10,
                      10,
                      [state](arcs::aubo_sdk::InputParser& parser) {
                          const int mode = static_cast<int>(parser.popRobotModeType());
                          const int safety = static_cast<int>(parser.popSafetyModeType());
                          parser.popRuntimeState();
                          parser.popDouble();
                          const int previous = state->safety_mode.exchange(safety);
                          state->robot_mode = mode;
                          state->received = true;
                          if (previous != safety)
                          {
                              std::cerr << "[AUBO status] robot_mode=" << mode << " safety_mode=" << safety << "\n";
                              LOG_INFO("AUBO status robot_mode=%d safety_mode=%d", mode, safety);
                          }
                      });

            session_->rtde = rtde;
            session_->state = state;
            LOG_INFO("RTDE session subscribed once for all trajectory groups");
        }

        auto& client = *session_->rpc;
        if (!rtde->hasConnected())
            throw std::runtime_error("RTDE session disconnected");
        try
        {
            auto names = client.getRobotNames();
            if (names.empty())
                throw std::runtime_error("no robot available");
            auto robot = client.getRobotInterface(names.front());
            auto motion = robot->getMotionControl();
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
            // Field configuration: L1-L5 map to array indices 0-4.
            const std::array<double, 5> line_vel = {0.1, 0.3, 0.5, 0.7, 1.0};
            const std::array<double, 5> line_acc = {0.6, 1.0, 1.2, 1.5, 1.8};
            const std::array<double, 5> line_blend = {0, 0.01, 0.025, 0.035, 0.05};
            const std::array<double, 5> joint_vel = {0.1, 0.4, 0.8, 1.3, 1.8};
            const std::array<double, 5> joint_acc = {0.6, 1.0, 1.2, 1.5, 2.0};
            const std::array<double, 5> joint_blend = {0, 0.01, 0.025, 0.035, 0.05};
            auto send = [&](const LocWaypoint& wp, bool blend_enabled) {
                check_state();
                const bool joint = wp.space == LocMotionSpace::JOINT;
                const auto& velocities = joint ? joint_vel : line_vel;
                const auto& accelerations = joint ? joint_acc : line_acc;
                const auto& radii = joint ? joint_blend : line_blend;
                const double velocity =
                    wp.has_motion_params ? wp.vel : (wp.vel_level ? velocities[wp.vel_level - 1] : config_.default_vel);
                const double acceleration =
                    wp.has_motion_params ? wp.acc
                                         : (wp.acc_level ? accelerations[wp.acc_level - 1] : config_.default_acc);
                const double radius =
                    blend_enabled
                        ? (wp.has_motion_params ? wp.blend
                                                : (wp.blend_level ? radii[wp.blend_level - 1] : config_.blend_radius))
                        : 0.0;
                int code;
                if (joint)
                    code = motion->moveJoint(
                        std::get<std::vector<double>>(wp.target), acceleration, velocity, radius, 0.0);
                else
                {
                    const auto& pose = std::get<LocPose>(wp.target).values;
                    code = motion->moveLine(
                        std::vector<double>(pose.begin(), pose.end()), acceleration, velocity, radius, 0.0);
                }
                if (code != 0 && code != 13)
                    throw std::runtime_error("Aubo move failed: " + std::to_string(code));
                LOG_INFO("Aubo %s command result=%d velocity=%g acceleration=%g radius=%g levels=L%u/L%u/L%u",
                         joint ? "MoveJ" : "MoveL",
                         code,
                         velocity,
                         acceleration,
                         radius,
                         wp.vel_level,
                         wp.acc_level,
                         wp.blend_level);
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
                    for (const auto& wp : waypoints)
                    {
                        check_state();
                        if (send(wp, true))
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
                                if (send(waypoints[i], true))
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
