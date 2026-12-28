#pragma once
#include <vector>
#include <array>
#include "drone.hpp"
namespace Screen {
    constexpr int width{1280}; //in pixels
    constexpr int height{720};
}
struct Obstacle{
    std::array<double, 2> pos{};  //position of obstacle
    std::array<double, 2> span{}; //size of obstacle
};
struct World{
    const std::array<double, 2> max_size{200.0,100.0}; //in meters 
    double max_safe_land_velocity=-3.0; //in m/s
    std::vector<Obstacle> obstacles;
};
void avoid_obstacle(Drone &drone, const Obstacle &obs);
void check_environment(Drone &drone, const World &world);
void clamp_to_borders(Drone &drone, const World &world);
bool is_colliding(const Drone &drone, const Obstacle &obs);