#include <iostream>
#include <raylib.h>
#include "world.hpp"
#include "drone.hpp"
#include <array>
#include <cmath>
#include <algorithm>
#include <vector>
using namespace Axis;

struct Window{
    Window(int width, int height, const char *title){
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_MAXIMIZED);
        InitWindow(width, height, title); 
    }
    ~Window(){CloseWindow();}
    Window(const Window&)              = delete;
    Window& operator = (const Window&) = delete;
    Window(Window&&)                   = delete;
    Window& operator = (Window&&)      = delete;
};

void update_camera(Camera2D &camera, Vector2 target, Rectangle bounds){
    camera.offset={GetScreenWidth()/2.0f,GetScreenHeight()/2.0f};
    auto clamp_axis=[](float val, float minB, float maxB, float halfView){
        float lo=halfView+minB;
        float hi=maxB-halfView;
        return (lo>hi) ? (minB+maxB)*0.5f : std::clamp(val, lo, hi);
    };
    camera.target = {
        clamp_axis(target.x, bounds.x, bounds.x+ bounds.width, camera.offset.x/camera.zoom),
        clamp_axis(target.y, bounds.y,bounds.y+bounds.height, camera.offset.y/camera.zoom)
    };
}

int main(){
    //canvas init
    World world;
    Camera2D camera{.offset={}, .target={}, .rotation=0.0f, .zoom=1.0f};
    Drone drone{.pos={20.0f,10.0f}};
    constexpr float SCALE=10.0f;
    constexpr float GRID_STEP=10.0f;
    constexpr float PADDING=30.0f; //pixels
    Window window{_startScreen::width, _startScreen::height, "test"}; //CHANGE TITLE LATER
    SetTargetFPS(60);

    const float worldW=static_cast<float>(world.max_size[x])*SCALE;
    const float worldH=static_cast<float>(world.max_size[y])*SCALE;
    const Rectangle worldBorder{-PADDING, -worldH-PADDING, worldW + PADDING*2.0f, worldH + PADDING*2.0f};
    const std::array<float, 2> droneSize{drone.size[x]*SCALE, drone.size[y]*SCALE};

    //drawing
    while(!WindowShouldClose()){
        //movement
        float moveSpeed=30.0f * GetFrameTime();
        float dx = static_cast<float>(IsKeyDown(KEY_RIGHT) - IsKeyDown(KEY_LEFT));
        float dy = static_cast<float>(IsKeyDown(KEY_UP)  - IsKeyDown(KEY_DOWN)); 
        if (dx!=0.0f || dy!=0.0f) {
            float len = std::sqrt(dx*dx + dy*dy);
            drone.pos[x] += (dx/len)*moveSpeed;
            drone.pos[y] += (dy/len)*moveSpeed;
        }
        clamp_to_borders(drone, world);

        //raylib conversions (not illegal when i do it)
        float droneLeft=static_cast<float>(drone.pos[x])*SCALE;
        float droneUp=-static_cast<float>(drone.pos[y]+drone.size[y])*SCALE;
        update_camera(camera, {droneLeft+droneSize[x]/2.0f, droneUp+droneSize[y]/2.0f}, worldBorder);

        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode2D(camera);

        //gridlines
        for(float gx=0.0f; gx<=world.max_size[x];gx+=GRID_STEP){
            DrawLineV({gx*SCALE,0.0f},{gx*SCALE, -worldH}, LIGHTGRAY);
        }
        for(float gy=0.0f; gy<=world.max_size[y];gy+=GRID_STEP){
            DrawLineV({0.0f,-gy*SCALE},{worldW,-gy*SCALE}, LIGHTGRAY);
        }

        //blackborder
        DrawRectangleLinesEx(worldBorder,4.0f, BLACK);

        //drone temp CHANGE LATER
        DrawRectangleRec({droneLeft,droneUp,droneSize[x],droneSize[y]},BLACK);        
        EndMode2D();
        DrawText(TextFormat("Pos: (%.1f m, %.1f m)", drone.pos[x], drone.pos[y]), 15, 15, 20, DARKGRAY);
        EndDrawing();
    }
    return 0;
}