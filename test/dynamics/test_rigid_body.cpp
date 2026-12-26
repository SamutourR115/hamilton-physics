#include <gtest/gtest.h>
#include "hamilton/dynamics/rigid_body.hpp"
#include "hamilton/math/vec3.hpp"

using namespace hamilton;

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