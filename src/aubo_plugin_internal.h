#pragma once

#include "aubo_plugin.h"

#include <aubo_sdk/rpc.h>
#include <aubo_sdk/rtde.h>

#include <atomic>
#include <memory>

namespace openmind::locomotion
{
// RTDE callbacks update this state while the motion thread reads it.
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

} // namespace openmind::locomotion
