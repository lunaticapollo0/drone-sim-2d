#include "drone.hpp"
#include "world.hpp"
using namespace Axis;

void clamp_to_borders(Drone &drone, const World &world){
    const double minX=0.0;
    const double maxX=world.max_size[x]-static_cast<double>(drone.size[x]);
    const double minY=0.0;
    const double maxY=world.max_size[y]-static_cast<double>(drone.size[y]);
    if (drone.pos[x] < minX) {
        drone.pos[x] = minX;
        if (drone.velocity[x] < 0.0f) drone.velocity[x] = 0.0f;
    } else if (drone.pos[x] > maxX) {
        drone.pos[x] = maxX;
        if (drone.velocity[x] > 0.0f) drone.velocity[x] = 0.0f;
    }
    if (drone.pos[y] < minY) {
        drone.pos[y] = minY;
        if (drone.velocity[y] < 0.0f) drone.velocity[y] = 0.0f;
    } else if (drone.pos[y] > maxY) {
        drone.pos[y] = maxY;
        if (drone.velocity[y] > 0.0f) drone.velocity[y] = 0.0f;
    }
}