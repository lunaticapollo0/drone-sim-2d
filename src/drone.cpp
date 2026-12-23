#include "drone.h"
#include <cmath>
//Function declaration using call by reference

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
    drone.thrust_x = 0;
    drone.thrust_y = 0;
}

//Calculation of Acceleration and Velocity Update:
//9.81 = downward acceleration of gravity
//acceleration_y = net acceleration
//drone.thrust_y = upward acceleration provided by thrust
//drag resistance = -0.1 * velocity
double acceleration_x = drone.thrust_x - 0.1 * drone.vx;
double acceleration_y = drone.thrust_y - 9.81 - 0.1 * drone.vy;
drone.vx = drone.vx + acceleration_x * dt;
drone.vy = drone.vy + acceleration_y * dt;

//Calculate change of positions first:
//New position = Old position + Velocity*dt
drone.x= drone.x + drone.vx * dt;
drone.y= drone.y + drone.vy * dt;

//Battery drain
double thrust_usage = std::abs(drone.thrust_x) + std::abs(drone.thrust_y);
double battery_drain = 0.1 * thrust_usage * dt;
//Overall battery will be removal of battery drain from original battery value
drone.battery = drone.battery - battery_drain;
//condition for thrust
if (drone.battery <= 0) {
    drone.battery = 0;

    drone.thrust_x = 0;
    drone.thrust_y = 0;
}
if (drone.y <= 0) {
    drone.y = 0;
    drone.vx = 0;
    drone.vy = 0;
        if (drone.battery <= 0 || drone.thrust_y <= 0) {
        drone.state = dronestate::IDLE;
    }
}
}
