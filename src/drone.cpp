#include "drone.hpp"
#include <cmath>
#include <algorithm>
using namespace Axis;

void start_flight(Drone &drone) {
    //changing state of drone from idle to flying 
    if (drone.state == dronestate::IDLE && drone.battery > 0.0) { 
            drone.state = dronestate::FLYING;
    }
}

void reset(Drone &drone, std::array<double, 2> start_pos) {
    drone.state = dronestate::IDLE;
    drone.crash_reason = CrashReason::NONE;
    drone.battery = 100.0;
    drone.pos = start_pos;
    drone.velocity = {};
    drone.thrust = {};
}

std::array<double, 2> compute_autopilot_thrust(const Drone &drone, std::array<double, 2> target) {
    if (drone.battery <= 0.0) {
        return {};
    }
    constexpr double Kp = 1.5;
    constexpr double Kd = 2.0;

    const double error_x = target[x] - drone.pos[x];
    const double error_y = target[y] - drone.pos[y];

    const double thrust_x = Kp * error_x - Kd * drone.velocity[x];
    const double thrust_y = Physics::GRAVITY + Kp * error_y - Kd * drone.velocity[y];

    return {
        std::clamp(thrust_x, ThrustLimits::MIN_X, ThrustLimits::MAX_X),
        std::clamp(thrust_y, ThrustLimits::MIN_Y, ThrustLimits::MAX_Y)
    };
}

void auto_land(Drone &drone) {
    if (drone.state != dronestate::FLYING || drone.battery <= 0.0) {
        return;
    }

    const double thrust_x = -2.0 * drone.velocity[x];
    const double height = std::max(0.0, drone.pos[y]);
    const double desired_vy = -std::min(2.0, std::sqrt(3.0 * height));
    const double thrust_y = Physics::GRAVITY + 2.0 * (desired_vy - drone.velocity[y]);

    drone.thrust[x] = std::clamp(thrust_x, ThrustLimits::MIN_X, ThrustLimits::MAX_X);
    drone.thrust[y] = std::clamp(thrust_y, ThrustLimits::MIN_Y, ThrustLimits::MAX_Y);
}

void movement_ofdrone(Drone &drone, double dt) {
    if (dt <= 0.0 || drone.state != dronestate::FLYING) {
        return;
    }

    if (drone.battery <= 0.0) {
        drone.battery = 0.0;
        drone.thrust = {};
    } else {
        drone.thrust[x] = std::clamp(drone.thrust[x], ThrustLimits::MIN_X, ThrustLimits::MAX_X);
        drone.thrust[y] = std::clamp(drone.thrust[y], ThrustLimits::MIN_Y, ThrustLimits::MAX_Y);
    }
    const double ax = drone.thrust[x] - Physics::DRAG * drone.velocity[x];
    const double ay = drone.thrust[y] - Physics::GRAVITY - Physics::DRAG * drone.velocity[y];
    drone.velocity[x] += ax * dt;
    drone.velocity[y] += ay * dt;
    drone.pos[x] += drone.velocity[x] * dt;
    drone.pos[y] += drone.velocity[y] * dt;
    const double thrust_usage = std::abs(drone.thrust[x]) + std::abs(drone.thrust[y]);
    drone.battery -= Physics::BATTERY_DRAIN_RATE * thrust_usage * dt;

    if (drone.battery <= 0.0) {
        drone.battery = 0.0;
        drone.thrust = {};
    }
}

//converting custom type to string, only used in main for now, will need for logs. added by lunaticapollo0
const char *state_to_string(dronestate state) {  
    switch (state) {
        case dronestate::IDLE:    return "IDLE";
        case dronestate::FLYING:  return "FLYING";
        case dronestate::LANDED:  return "LANDED";
        case dronestate::CRASHED: return "CRASHED";
    }
    return "UNKNOWN";
}

const char *crash_reason_to_string(CrashReason reason) {
    switch (reason) {
        case CrashReason::NONE:             return "NONE";
        case CrashReason::GROUND_IMPACT:    return "GROUND_IMPACT";
        case CrashReason::OBSTACLE_HIT:     return "OBSTACLE_HIT";
        case CrashReason::BATTERY_DEPLETED: return "BATTERY_DEPLETED";
    }
    return "UNKNOWN";
}

const char *mode_to_string(ControlMode mode) {
    switch (mode) {
        case ControlMode::MANUAL:    return "MANUAL";
        case ControlMode::AUTOPILOT: return "AUTOPILOT";
        case ControlMode::AUTO_LAND: return "AUTO_LAND";
    }
    return "UNKNOWN";
}