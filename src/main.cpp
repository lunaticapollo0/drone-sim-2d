#include <raylib.h>
#include <algorithm>
#include <array>
#include "drone.hpp"
#include "world.hpp"

using namespace Axis;

// World meters (+Y up, bottom-left) -> Raylib pixels (+Y down, top-left)
Rectangle to_screen_rect(std::array<double, 2> pos, std::array<double, 2> span, float scale) {
    return {
        static_cast<float>(pos[x]) * scale,
        -static_cast<float>(pos[y] + span[y]) * scale,
        static_cast<float>(span[x]) * scale,
        static_cast<float>(span[y]) * scale
    };
}

struct Window {
    Window(int width, int height, const char *title) {
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_MAXIMIZED);
        InitWindow(width, height, title);
    }
    ~Window() { CloseWindow(); }
    Window(const Window &)            = delete;
    Window &operator=(const Window &) = delete;
    Window(Window &&)                 = delete;
    Window &operator=(Window &&)      = delete;
};

void update_camera(Camera2D &camera, Vector2 target, Rectangle bounds) {
    camera.offset = {GetScreenWidth() / 2.0f, GetScreenHeight() / 2.0f};
    auto clamp_axis = [](float val, float minB, float maxB, float halfView) {
        const float lo = minB + halfView;
        const float hi = maxB - halfView;
        return (lo > hi) ? (minB + maxB) * 0.5f : std::clamp(val, lo, hi);
    };
    camera.target = {
        clamp_axis(target.x, bounds.x, bounds.x + bounds.width,  camera.offset.x / camera.zoom),
        clamp_axis(target.y, bounds.y, bounds.y + bounds.height, camera.offset.y / camera.zoom)
    };
}

int main() {
    constexpr float SCALE     = 10.0f;  // 1 meter = 10 pixels
    constexpr float GRID_STEP = 10.0f;  // meters
    constexpr float PADDING   = 100.0f; // pixels around world border for camera breathing room
    constexpr double MAX_DT   = 0.05;   // prevents tunneling on frame spikes

    const std::array<double, 2> start_pos{20.0, 10.0};
    const std::array<double, 2> waypoint{140.0, 35.0};

    World world;
    world.obstacles = {
        {{55.0, 0.0},  {12.0, 30.0}},
        {{95.0, 0.0},  {15.0, 48.0}},
        {{160.0, 0.0}, {14.0, 25.0}}
    };

    Drone drone{.pos = start_pos};
    ControlMode mode = ControlMode::MANUAL;

    Window window{Screen::width, Screen::height, "2D Drone Simulator"};
    SetTargetFPS(60);

    Camera2D camera{.offset = {}, .target = {}, .rotation = 0.0f, .zoom = 1.0f};

    const float worldW = static_cast<float>(world.max_size[x]) * SCALE;
    const float worldH = static_cast<float>(world.max_size[y]) * SCALE;
    const Rectangle worldBorder{0.0f, -worldH, worldW, worldH};
    const Rectangle camBounds{-PADDING, -worldH - PADDING, worldW + PADDING * 2.0f, worldH + PADDING * 2.0f};
    const std::array<double, 2> droneSpan{
        static_cast<double>(drone.size[x]),
        static_cast<double>(drone.size[y])
    };

    while (!WindowShouldClose()) {
        const double dt = std::min(static_cast<double>(GetFrameTime()), MAX_DT);

        if (IsKeyPressed(KEY_SPACE)) start_flight(drone);
        if (IsKeyPressed(KEY_R))     reset(drone, start_pos);
        if (IsKeyPressed(KEY_ONE))   mode = ControlMode::MANUAL;
        if (IsKeyPressed(KEY_TWO))   mode = ControlMode::AUTOPILOT;
        if (IsKeyPressed(KEY_THREE)) mode = ControlMode::AUTO_LAND;

        if (drone.state == dronestate::FLYING && drone.battery > 0.0) {
            switch (mode) {
                case ControlMode::MANUAL: {
                    constexpr double HORIZ_THRUST = 15.0;
                    const int ix = (IsKeyDown(KEY_RIGHT) || IsKeyDown(KEY_D)) - (IsKeyDown(KEY_LEFT) || IsKeyDown(KEY_A));
                    const int iy = (IsKeyDown(KEY_UP)    || IsKeyDown(KEY_W)) - (IsKeyDown(KEY_DOWN) || IsKeyDown(KEY_S));

                    drone.thrust[x] = ix * HORIZ_THRUST;
                    if (iy > 0)      drone.thrust[y] = ThrustLimits::MAX_Y;
                    else if (iy < 0) drone.thrust[y] = ThrustLimits::MIN_Y;
                    else             drone.thrust[y] = Physics::GRAVITY;
                    break;
                }
                case ControlMode::AUTOPILOT: {
                    drone.thrust = compute_autopilot_thrust(drone, waypoint);
                    for (const auto &obs : world.obstacles) {
                        avoid_obstacle(drone, obs);
                    }
                    break;
                }
                case ControlMode::AUTO_LAND: {
                    auto_land(drone);
                    break;
                }
            }
        } else {
            drone.thrust = {};
        }

        // Simulation tick order: physics -> wall/ceiling clamp -> obstacles & ground
        movement_ofdrone(drone, dt);
        clamp_to_borders(drone, world);
        check_environment(drone, world);

        const Rectangle droneRect = to_screen_rect(drone.pos, droneSpan, SCALE);
        update_camera(camera, {droneRect.x + droneRect.width * 0.5f, droneRect.y + droneRect.height * 0.5f}, camBounds);

        BeginDrawing();
        ClearBackground(RAYWHITE);
        BeginMode2D(camera);

            for (float gx = 0.0f; gx <= static_cast<float>(world.max_size[x]); gx += GRID_STEP) {
                DrawLineV({gx * SCALE, 0.0f}, {gx * SCALE, -worldH}, LIGHTGRAY);
            }
            for (float gy = 0.0f; gy <= static_cast<float>(world.max_size[y]); gy += GRID_STEP) {
                DrawLineV({0.0f, -gy * SCALE}, {worldW, -gy * SCALE}, LIGHTGRAY);
            }

            DrawRectangleLinesEx(worldBorder, 4.0f, BLACK);

            for (const auto &obs : world.obstacles) {
                DrawRectangleRec(to_screen_rect(obs.pos, obs.span, SCALE), GRAY);
            }

            DrawCircleV({static_cast<float>(waypoint[x]) * SCALE, -static_cast<float>(waypoint[y]) * SCALE}, 6.0f, BLUE);

            Color droneColor = BLACK;
            if (drone.state == dronestate::CRASHED)     droneColor = RED;
            else if (drone.state == dronestate::LANDED) droneColor = DARKGREEN;
            DrawRectangleRec(droneRect, droneColor);

        EndMode2D();

        DrawText(TextFormat("State: %s | Mode: %s", state_to_string(drone.state), mode_to_string(mode)), 15, 15, 20, DARKGRAY);
        DrawText(TextFormat("Pos: (%.1f m, %.1f m)", drone.pos[x], drone.pos[y]), 15, 40, 20, DARKGRAY);
        DrawText(TextFormat("Vel: (%.1f, %.1f) m/s", drone.velocity[x], drone.velocity[y]), 15, 65, 20, DARKGRAY);
        DrawText(TextFormat("Thrust: (%.1f, %.1f) m/s^2", drone.thrust[x], drone.thrust[y]), 15, 90, 20, DARKGRAY);
        DrawText(TextFormat("Battery: %.1f%%", drone.battery), 15, 115, 20,
                 drone.battery > 20.0 ? DARKGREEN : RED);
        if (drone.state == dronestate::CRASHED) {
            DrawText(TextFormat("Crash: %s", crash_reason_to_string(drone.crash_reason)), 15, 145, 22, RED);
        }
        DrawText("SPACE: Start | 1: Manual 2: Autopilot 3: Auto-Land | Arrows/WASD: Thrust | R: Reset",
                 15, GetScreenHeight() - 30, 18, GRAY);

        EndDrawing();
    }

    return 0;
}