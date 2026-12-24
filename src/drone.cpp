#include "drone.hpp"
#include <cmath>
//Function declaration using call by reference
using namespace Axis;
void start_flight(drone& drone) {
    //changing state of drone from idle to flying 
    if (drone.state == dronestate::IDLE && drone.battery > 0) { 
            drone.state = dronestate::FLYING;
    }
}

void movement_ofdrone(drone& drone,double dt) {
    //If the drone is not flying, return exits the function.
    if (drone.state != dronestate::FLYING) {
        return;
    }
    if (drone.battery <= 0) {
        drone.thrust[x] = 0;
        drone.thrust[y] = 0;
    }

    //Calculation of Acceleration and Velocity Update:
    //9.81 = downward acceleration of gravity
    //acceleration_y = net acceleration
    //drone.thrust_y = upward acceleration provided by thrust
    //drag resistance = -0.1 * velocity
    double acceleration_x = drone.thrust[x] - 0.1 * drone.velocity[x];
    double acceleration_y = drone.thrust[y] - 9.81 - 0.1 * drone.velocity[y];
    drone.velocity[x] = drone.velocity[x] + acceleration_x * dt;
    drone.velocity[y] = drone.velocity[y] + acceleration_y * dt;

    //Calculate change of positions first:
    //New position = Old position + Velocity*dt
    drone.pos[x] = drone.pos[x] + drone.velocity[x] * dt;
    drone.pos[y] = drone.pos[y] + drone.velocity[y] * dt;
    //Battery drain
    double thrust_usage = std::abs(drone.thrust[x]) + std::abs(drone.thrust[y]);
    double battery_drain = 0.1 * thrust_usage * dt;
    //Overall battery will be removal of battery drain from original battery value
    drone.battery = drone.battery - battery_drain;
    //condition for thrust
    if (drone.battery <= 0) {
        drone.battery = 0;
        drone.thrust[x] = 0;
        drone.thrust[y] = 0;
    }
    if (drone.pos[y] <= 0) {
        drone.pos[y] = 0;
        drone.velocity[x] = 0;
        drone.velocity[y] = 0;
        if (drone.battery <= 0 || drone.thrust[y] <= 0) {
            drone.state = dronestate::IDLE;
        }
    }
}