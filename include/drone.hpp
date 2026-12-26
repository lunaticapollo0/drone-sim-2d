#pragma once
#include <cstddef>
#include <vector>
#include <array>
//Declaration of the elements related to drone

//Different states of drone
enum class dronestate{
    IDLE,FLYING,LANDED,CRASHED 
};

// Different reasons for a crash
enum class CrashReason {
    NONE,GROUND_IMPACT,OBSTACLE_HIT,BATTERY_DEPLETED,GEOFENCE_BREACH
};

namespace Axis{
    constexpr std::size_t x{0};
    constexpr std::size_t y{1};
}

//Structure of drone
struct Drone{
    //Crashreason
    CrashReason crash_reason = CrashReason::NONE;
    //Battery of drone
    double battery=100.0; 
    //State of drone
    dronestate state = dronestate::IDLE; //Initial drone state obv
    //Position, velocity and thrust of drone
    std::array<double,2> pos{};
    std::array<double,2> velocity{};
    std::array<double,2> thrust{};
    const std::array<float,2> size{4.2,4.2};
    // refer to the vectors like pos[Axis::x]=new_x_pos; or thrust[Axis::y]=new_y_thrust;
}; 

//Function declarations using call by reference
void movement_ofdrone(Drone &drone,double dt); //movement of drone
void start_flight(Drone &d); //start flying
