#include <iostream>
#include <raylib.h>
#include "world.hpp"
#include "drone.hpp"
#include <array>
#include <vector>
namespace Screen{
    constexpr std::size_t width{1000};
    constexpr std::size_t height{600};
    
}
int main(){
    const std::array<size_t, 2> ScreenSize{Screen::width,Screen::height};
    const float SCALE=10.0f;
    const float GRID_STEP=10.0f;
    std::cout << "Hello World";
}