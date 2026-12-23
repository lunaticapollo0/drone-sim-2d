cmake_minimum_required(VERSION 3.20)
project(drone_sim_2d LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
include(FetchContent)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_GAMES    OFF CACHE BOOL "" FORCE)
FetchContent_Declare(
    raylib
    GIT_REPOSITORY https://github.com/raysan5/raylib.git
    GIT_TAG        5.5
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(raylib)
add_executable(drone_sim
    src/main.cpp
    src/drone.cpp
    src/world.cpp
)
target_include_directories(drone_sim PRIVATE include)
target_link_libraries(drone_sim PRIVATE raylib)
if (MSVC)
    target_compile_options(drone_sim PRIVATE /W4)
else()
    target_compile_options(drone_sim PRIVATE -Wall -Wextra)
endif()