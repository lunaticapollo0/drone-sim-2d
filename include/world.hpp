#pragma once
#include <vector>
#include <array>
#include "drone.hpp"
using namespace Axis;
struct Obstacle{
    std::array<double, 2> pos{0.0,0.0};  //position of obstacle
    std::array<double, 2> span{0.0,0.0}; //size of obstacle
};


