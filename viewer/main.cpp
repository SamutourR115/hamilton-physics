#include <raylib.h>
#include <hamilton/dynamics/integrator.hpp>
#include <hamilton/dynamics/particle.hpp>
#include <hamilton/math/vec3.hpp>

using hamilton::Particle;
using hamilton::Vec3;

int main() {
    InitWindow(800, 600, "Hamilton Physics Engine");
    SetTargetFPS(60);

    Camera3D camera = {};
    camera.position = {5.0f, 3.0f, 5.0f};
    camera.target = {0.0f, 1.5f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    
    const Vec3 rest{0.0, 1.5, 0.0};
    Particle p;
    p.position = {0.0, 2.5, 0.0};
    auto spring = [rest](const Particle& q) { return -10.0 * (q.position - rest); };

    const double dt = 0.01;      
    double accumulator = 0.0;    

    while (!WindowShouldClose()) {
        accumulator += GetFrameTime();                

        while (accumulator >= dt) {                   
            hamilton::integrate_rk4(p, dt, spring);   
            accumulator -= dt;                        
        }

        
        const Vector3 center{(float)p.position.x, (float)p.position.y, (float)p.position.z};

        BeginDrawing();
        ClearBackground(BLACK);
        BeginMode3D(camera);
        DrawGrid(10, 1.0f);
        DrawLine3D({0.0f, 4.0f, 0.0f}, center, GRAY);
        DrawSphere(center, 0.2f, RED);
        EndMode3D();
        EndDrawing();
    }

    CloseWindow();
    return 0;
}
