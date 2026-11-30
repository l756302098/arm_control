#include "aubo_plugin_internal.h"
#include "log.h"

#include <aubo/error_stack/error_stack.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <thread>

namespace openmind::locomotion
{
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

void AuboPlugin::ensureRtde()
{
    if (!session_ || !session_->rpc || !session_->rpc->hasConnected())
        throw std::runtime_error("RPC session is not initialized; call SetSpeedFraction first");
    if (session_->rtde)
    {
        if (!session_->rtde->hasConnected())
            throw std::runtime_error("RTDE session disconnected");
        return;
    }
    auto state = std::make_shared<RtdeState>();
    auto rtde = std::make_shared<arcs::aubo_sdk::RtdeClient>();
    // Retain both client and callback state only after all subscriptions succeed.
    try
    {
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
    catch (...)
    {
        rtde->logout();
        rtde->disconnect();
        throw;
    }
}

} // namespace openmind::locomotion
