#include <algorithm>
#include "drone.hpp"
#include "world.hpp"
using namespace Axis;

void clamp_to_borders(Drone &drone, const World &world) {
    const double minX = 0.0;
    const double maxX = world.max_size[x] - static_cast<double>(drone.size[x]);
    const double maxY = world.max_size[y] - static_cast<double>(drone.size[y]);

    if (drone.pos[x] < minX) {
        drone.pos[x] = minX;
        if (drone.velocity[x] < 0.0) drone.velocity[x] = 0.0;
    } else if (drone.pos[x] > maxX) {
        drone.pos[x] = maxX;
        if (drone.velocity[x] > 0.0) drone.velocity[x] = 0.0;
    }

    // Ceiling only — leave pos[y] <= 0.0 and downward velocity untouched for check_environment()
    if (drone.pos[y] > maxY) {
        drone.pos[y] = maxY;
        if (drone.velocity[y] > 0.0) drone.velocity[y] = 0.0;
    }
}

bool is_colliding(const Drone &drone, const Obstacle &obs) {
    const std::array<double, 2> d_max{
        drone.pos[x] + static_cast<double>(drone.size[x]),
        drone.pos[y] + static_cast<double>(drone.size[y])
    };
    const std::array<double, 2> o_max{
        obs.pos[x] + obs.span[x],
        obs.pos[y] + obs.span[y]
    };

    return drone.pos[x] < o_max[x] && d_max[x] > obs.pos[x] &&
           drone.pos[y] < o_max[y] && d_max[y] > obs.pos[y];
}

void avoid_obstacle(Drone &drone, const Obstacle &obs) {
    if (drone.state != dronestate::FLYING || drone.battery <= 0.0) {
        return;
    }

    constexpr double CLEARANCE_X = 5.0; // meters ahead of drone edge
    constexpr double CLEARANCE_Y = 2.0; // meters above obstacle top

    const double obs_left  = obs.pos[x];
    const double obs_right = obs.pos[x] + obs.span[x];
    const double obs_top   = obs.pos[y] + obs.span[y];

    const double target_y = obs_top + CLEARANCE_Y;
    if (drone.pos[y] >= target_y) {
        return;
    }

    const double drone_left  = drone.pos[x];
    const double drone_right = drone.pos[x] + static_cast<double>(drone.size[x]);

    const double dist_from_left  = obs_left - drone_right;
    const double dist_from_right = drone_left - obs_right;

    const bool heading_right_hit = dist_from_left >= 0.0 && dist_from_left < CLEARANCE_X && drone.velocity[x] > 0.0;
    const bool heading_left_hit  = dist_from_right >= 0.0 && dist_from_right < CLEARANCE_X && drone.velocity[x] < 0.0;
    const bool overlaps_x        = drone_right > obs_left && drone_left < obs_right;

    if (heading_right_hit || heading_left_hit || overlaps_x) {
        const double error_y  = target_y - drone.pos[y];
        const double thrust_x = -2.0 * drone.velocity[x];
        const double thrust_y = Physics::GRAVITY + 2.0 * error_y - 2.0 * drone.velocity[y];

        drone.thrust[x] = std::clamp(thrust_x, ThrustLimits::MIN_X, ThrustLimits::MAX_X);
        drone.thrust[y] = std::clamp(thrust_y, ThrustLimits::MIN_Y, ThrustLimits::MAX_Y);
    }
}

void check_environment(Drone &drone, const World &world) {
    if (drone.state != dronestate::FLYING) {
        return;
    }

    auto end_flight = [&](dronestate new_state, CrashReason reason = CrashReason::NONE) {
        drone.state = new_state;
        drone.crash_reason = reason;
        drone.velocity = {};
        drone.thrust = {};
    };

    for (const auto &obs : world.obstacles) {
        if (is_colliding(drone, obs)) {
            end_flight(dronestate::CRASHED, CrashReason::OBSTACLE_HIT);
            return;
        }
    }

    if (drone.pos[y] <= 0.0) {
        drone.pos[y] = 0.0;

        if (drone.velocity[y] < world.max_safe_land_velocity) {
            end_flight(
                dronestate::CRASHED,
                (drone.battery <= 0.0) ? CrashReason::BATTERY_DEPLETED : CrashReason::GROUND_IMPACT
            );
        } else {
            end_flight(dronestate::LANDED);
        }
    }
}