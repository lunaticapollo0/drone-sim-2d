#pragma once
#include <vector>
#include <array>
//#include "drone.hpp"
namespace Axis{
    constexpr std::size_t x{0};
    constexpr std::size_t y{1};
}
struct Obstacle{
    std::array<double, 2> pos{0.0,0.0};  //position of obstacle
    std::array<double, 2> span{0.0,0.0}; //size of obstacle
};
enum class CrashReason{
    None, GROUND_IMPACT, OBSTACLE_HIT, BATTERY_DEPELTED
};

