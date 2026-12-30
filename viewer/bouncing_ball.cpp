#include <raylib.h>
#include "hamilton/math/vec3.hpp"
#include "hamilton/dynamics/particle.hpp"
#include "hamilton/dynamics/rigid_body.hpp"
#include "hamilton/collision/narrow_phase.hpp"
#include "hamilton/collision/contact_solver.hpp"

using hamilton::Contact;
using hamilton::Vec3;
using hamilton::Particle;
using hamilton::RigidBody;

int main(){
    InitWindow(800, 600, "Hamilton - Ball bouncing");
    SetTargetFPS(60);

    Camera3D camera = {};
    camera.position = {5.0f, 3.0f, 5.0f};
    camera.target = {0.0f, 1.5f, 0.0f};
    camera.up = {0.0f, 1.0f, 0.0f};
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    Particle ball;
    ball.position = Vec3{0.0, 5.0, 0.0};
    ball.velocity = Vec3{0.0, 0.0, 0.0};
    ball.mass = 1.0;    

    const double dt = 0.001;
    double accumulator = 0.0;
    
    while (!WindowShouldClose()) {
        accumulator += GetFrameTime();
        while (accumulator >= dt) {
            ball.velocity.y -= 9.81 * dt; 
            ball.position.x += ball.velocity.x * dt;
            ball.position.y += ball.velocity.y * dt;
            ball.position.z += ball.velocity.z * dt;

            Contact contact = collide_sphere_ground(ball.position, 1.0);
            resolve_static_contact(ball, contact, 0.8);

            accumulator -= dt;
        }

        BeginDrawing();
        ClearBackground(BLACK);
        BeginMode3D(camera);
        DrawGrid(10, 1.0f);
        DrawSphere((Vector3){(float)ball.position.x, (float)ball.position.y, (float)ball.position.z}, 1.0f, RED);
        EndMode3D();
        EndDrawing();
    }
    CloseWindow();
    return 0;
}
