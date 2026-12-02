#pragma once

#include <array>
#include <csignal>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace openmind::locomotion
{
// Standalone subset of the locomotion waypoint contract used by MoveX.
enum class LocMotionSpace : uint32_t
{
    JOINT = 0,
    CARTESIAN = 1
};

struct LocPose
{
    std::array<double, 6> values{};
};

struct LocWaypoint
{
    LocMotionSpace space = LocMotionSpace::JOINT;
    std::variant<std::vector<double>, LocPose> target;
    uint16_t vel_level = 0;
    uint16_t acc_level = 0;
    uint16_t blend_level = 0;
    uint16_t duration_level = 0;

    static LocWaypoint MakeJoint(const std::vector<double>& joints,
                                 uint16_t vel_level = 0,
                                 uint16_t acc_level = 0,
                                 uint16_t blend_level = 0,
                                 uint16_t duration_level = 0);
    static LocWaypoint MakeCartesian(const LocPose& pose,
                                     uint16_t vel_level = 0,
                                     uint16_t acc_level = 0,
                                     uint16_t blend_level = 0,
                                     uint16_t duration_level = 0);
};

struct Result
{
    int error_code = 0;
    std::string message;
    bool IsSuccess() const noexcept
    {
        return error_code == 0;
    }
};

struct AuboPluginConfig
{
    enum class TrajectoryMode
    {
        Blend,
        Sequential
    };
    std::string robot_ip = "192.168.192.10";
    std::string user_name = "aubo";
    std::string password = "123456";
    TrajectoryMode mode = TrajectoryMode::Blend;
    double default_acc = 0.2;
    double default_vel = 0.2;
    double blend_radius = 0.01;
    double default_duration = 0.0;
    std::array<double, 5> line_vel_list{0.1, 0.3, 0.5, 0.7, 1.0};
    std::array<double, 5> line_acc_list{0.6, 1.0, 1.2, 1.5, 1.8};
    std::array<double, 5> line_blend_radius_list{0, 0.01, 0.025, 0.035, 0.05};
    std::array<double, 5> line_duration_list{};
    std::array<double, 5> joint_vel_list{0.1, 0.4, 0.8, 1.3, 1.8};
    std::array<double, 5> joint_acc_list{0.6, 1.0, 1.2, 1.5, 2.0};
    std::array<double, 5> joint_blend_radius_list{0, 0.01, 0.025, 0.035, 0.05};
    std::array<double, 5> joint_duration_list{};
    int rpc_port = 30004;
    int rtde_port = 30010;
    int request_timeout_ms = 2000;
    int motion_timeout_ms = 120000;
    const volatile std::sig_atomic_t* stop_requested = nullptr;
};

class AuboPlugin
{
  public:
    explicit AuboPlugin(AuboPluginConfig config);
    ~AuboPlugin();
    // Set the robot-wide speed multiplier and confirm the value read back.
    Result SetSpeedFraction(double fraction, double& actual) noexcept;
    Result StopMotion() noexcept;
    // Same MoveX entry point and waypoint ordering as the locomotion plugin.
    Result MoveX(const std::vector<LocWaypoint>& waypoints) noexcept;

  private:
    void ensureRtde();
    AuboPluginConfig config_;
    std::function<Result()> active_stop_;
    struct Session;
    std::unique_ptr<Session> session_;
};
} // namespace openmind::locomotion
