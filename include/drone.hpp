#pragma once
#include <array>
#include <cstddef>

enum class dronestate {
    IDLE, FLYING, LANDED, CRASHED
};

enum class CrashReason {
    NONE, GROUND_IMPACT, OBSTACLE_HIT, BATTERY_DEPLETED
};

enum class ControlMode {
    MANUAL,
    AUTOPILOT,
    AUTO_LAND
};

namespace Axis {
    constexpr std::size_t x{0};
    constexpr std::size_t y{1};
}

namespace ThrustLimits {
    constexpr double MIN_X = -20.0;
    constexpr double MAX_X =  20.0;
    constexpr double MIN_Y =   0.0;
    constexpr double MAX_Y =  20.0;
}

namespace Physics {
    constexpr double GRAVITY = 9.81;           // m/s^2
    constexpr double DRAG = 0.1;               // 1/s linear drag factor
    constexpr double BATTERY_DRAIN_RATE = 0.02; // % per (m/s^2 * s)
}

//Structure of drone
struct Drone {
    CrashReason crash_reason = CrashReason::NONE;
    double battery = 100.0;
    dronestate state = dronestate::IDLE;

    std::array<double, 2> pos{};                 // bottom-left corner (meters)
    std::array<double, 2> velocity{};            // m/s
    std::array<double, 2> thrust{};              // m/s^2
    const std::array<float, 2> size{4.2f, 4.2f}; // width, height (meters)
};

void start_flight(Drone &drone);
void reset(Drone &drone, std::array<double, 2> start_pos = {20.0, 10.0});
void movement_ofdrone(Drone &drone, double dt);

std::array<double, 2> compute_autopilot_thrust(const Drone &drone, std::array<double, 2> target);
void auto_land(Drone &drone);

//convertions (again, legal when i do it). -lunaticapollo0
const char *state_to_string(dronestate state);
const char *crash_reason_to_string(CrashReason reason);
const char *mode_to_string(ControlMode mode);
