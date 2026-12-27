#include <raylib.h>
#include <hamilton/dynamics/integrator.hpp>
#include <hamilton/dynamics/rigid_body.hpp>

using hamilton::Mat3;
using hamilton::Particle;
using hamilton::RigidBody;
using hamilton::Vec3;


Vector3 to_world(const RigidBody& body, const Vec3& point) {
    const Vec3 w = body.particle.position + rotate_vector(body.orientation, point);                 
    return Vector3{(float)w.x, (float)w.y, (float)w.z};
}

int main() {
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(800, 600, "Hamilton - Dzhanibekov effect");
    SetTargetFPS(60);

    Camera3D camera = {};
    camera.position = {3.0f, 2.0f, 4.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    RigidBody body;
    body.inertia_tensor = Mat3{                                   
        Vec3{1.0, 0.0, 0.0},
        Vec3{0.0, 2.0, 0.0},
        Vec3{0.0, 0.0, 3.0}
    };
    body.angular_velocity = Vec3{0.01, 6.0, 0.0};                                 
    auto no_force = [](const Particle&) { return Vec3{}; };

    const double dt = 0.001;
    double accumulator = 0.0;

    while (!WindowShouldClose()) {
        accumulator += GetFrameTime();
        while (accumulator >= dt) {
            hamilton::integrate_rk4(body, dt, no_force);                                                 
            accumulator -= dt;                                                 
        }

        BeginDrawing();
        ClearBackground(BLACK);
        BeginMode3D(camera);
        DrawCylinderEx(to_world(body, {-1.0, 0.0, 0.0}), to_world(body, {1.0, 0.0, 0.0}), 0.15f, 0.15f, 16, RED);
        DrawCylinderEx(to_world(body, {0.0, 0.0, 0.0}), to_world(body, {0.0, 1.0, 0.0}), 0.12f, 0.12f, 16, GOLD);
        EndMode3D();
        EndDrawing();
    }

    CloseWindow();
    return 0;
}