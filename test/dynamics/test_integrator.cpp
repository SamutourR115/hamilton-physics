#include <gtest/gtest.h>
#include "hamilton/dynamics/integrator.hpp"

TEST(IntegratorTest, ExplicitEulerIntegration) {
    hamilton::Particle p;
    p.position = {0.0, 0.0, 0.0};
    p.velocity = {1.0, 0.0, 0.0};
    p.force = {1.0, 0.0, 0.0};
    p.mass = 1.0;

    double dt = 1.0;
    hamilton::integrate_explicit_euler(p, dt);

    EXPECT_NEAR(p.position.x, 1.0, 1e-9);
    EXPECT_NEAR(p.position.y, 0.0, 1e-9);
    EXPECT_NEAR(p.position.z, 0.0, 1e-9);

    EXPECT_NEAR(p.velocity.x, 2.0, 1e-9);
    EXPECT_NEAR(p.velocity.y, 0.0, 1e-9);
    EXPECT_NEAR(p.velocity.z, 0.0, 1e-9);

    EXPECT_EQ(p.force.x, 0.0);
    EXPECT_EQ(p.force.y, 0.0);
    EXPECT_EQ(p.force.z, 0.0);
}

TEST(IntegratorTest, SemiExplicitEulerIntegration) {
    hamilton::Particle p;
    p.position = {0.0, 0.0, 0.0};
    p.velocity = {1.0, 0.0, 0.0};
    p.force = {1.0, 0.0, 0.0};
    p.mass = 1.0;

    double dt = 1.0;
    hamilton::integrate_symplectic_euler(p, dt);

    EXPECT_NEAR(p.position.x, 2.0, 1e-9);
    EXPECT_NEAR(p.position.y, 0.0, 1e-9);
    EXPECT_NEAR(p.position.z, 0.0, 1e-9);

    EXPECT_NEAR(p.velocity.x, 2.0, 1e-9);
    EXPECT_NEAR(p.velocity.y, 0.0, 1e-9);
    EXPECT_NEAR(p.velocity.z, 0.0, 1e-9);

    EXPECT_EQ(p.force.x, 0.0);
    EXPECT_EQ(p.force.y, 0.0);
    EXPECT_EQ(p.force.z, 0.0);
}