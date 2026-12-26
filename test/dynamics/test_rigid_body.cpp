#include <gtest/gtest.h>
#include <algorithm>
#include "hamilton/dynamics/integrator.hpp"
#include "hamilton/dynamics/rigid_body.hpp"
#include "hamilton/math/vec3.hpp"

using namespace hamilton;

// Angular momentum in the world frame
Vec3 world_angular_momentum(const RigidBody& body) {
    return rotate_vector(body.orientation, body.inertia_tensor * body.angular_velocity);
}

TEST(RigidBodyTest, BoxInertia) {
    Mat3 inertia = box_inertia(12.0, Vec3{1.0, 2.0, 3.0});

    EXPECT_NEAR(inertia.rows[0].x, 13.0, 1e-12); 
    EXPECT_NEAR(inertia.rows[1].y, 10.0, 1e-12);  
    EXPECT_NEAR(inertia.rows[2].z, 5.0, 1e-12);  
}

TEST(RigidBodyTest, SphereInertia) {
    Mat3 inertia = sphere_inertia(10.0, 0.5);

    EXPECT_NEAR(inertia.rows[0].x, 1.0, 1e-12);
    EXPECT_NEAR(inertia.rows[1].y, 1.0, 1e-12);
    EXPECT_NEAR(inertia.rows[2].z, 1.0, 1e-12);
}

TEST(RigidBodyTest, GyroscopicTermChangesOmegaWithoutTorque) {
    RigidBody body;                               
    body.inertia_tensor = Mat3{
        Vec3{1.0, 0.0, 0.0},
        Vec3{0.0, 2.0, 0.0},
        Vec3{0.0, 0.0, 3.0}
    };
    body.angular_velocity = {1.0, 1.0, 1.0};

    Vec3 alpha = angular_acceleration(body);
    EXPECT_NEAR(alpha.x, -1.0, 1e-12);
    EXPECT_NEAR(alpha.y, 1.0, 1e-12);
    EXPECT_NEAR(alpha.z, -1.0 / 3.0, 1e-12);
}

TEST(RigidBodyTest, IntermediateAxisFlips) {
    RigidBody body;
    body.inertia_tensor = box_inertia(12.0, Vec3{1.0, 2.0, 3.0});   
    body.angular_velocity = {0.01, 5.0, 0.0};
    auto no_force = [](const Particle&) { return Vec3{}; };

    double lowest = body.angular_velocity.y;
    for (int i = 0; i < 10000; ++i) {
        integrate_rk4(body, 0.001, no_force);
        lowest = std::min(lowest, body.angular_velocity.y);   
    }
    EXPECT_LT(lowest, -4.9);
}

TEST(RigidBodyTest, AngularMomentumIsConservedWithoutTorque) {
    RigidBody body;
    body.inertia_tensor = box_inertia(12.0, Vec3{1.0, 2.0, 3.0});
    body.angular_velocity = {0.01, 5.0, 0.0};
    auto no_force = [](const Particle&) { return Vec3{}; };

    const Vec3 start = world_angular_momentum(body);
    for (int i = 0; i < 10000; ++i) {
        integrate_rk4(body, 0.001, no_force);
        EXPECT_NEAR(norm(world_angular_momentum(body) - start), 0.0, 1e-6);
    }
}