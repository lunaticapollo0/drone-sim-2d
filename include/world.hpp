#pragma once
#include <vector>
#include <array>
#include "drone.hpp"
namespace _startScreen {
    constexpr int width{1280}; //in pixels
    constexpr int height{720};
}
struct Obstacle{
    std::array<double, 2> pos{0.0,0.0};  //position of obstacle
    std::array<double, 2> span{0.0,0.0}; //size of obstacle
};
struct World{
    const std::array<double, 2> max_size{200.0,100.0}; //in meters 
    double max_safe_land_velocity=-3.0;
    std::vector<Obstacle> obstacles;
};
void check_environment(Drone &drone, const World &world);
void clamp_to_borders(Drone &d, const World &world);