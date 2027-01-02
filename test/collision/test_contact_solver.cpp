#include <gtest/gtest.h>
#include "hamilton/collision/contact_solver.hpp"

using namespace hamilton;

TEST(ContactSolverTest, ResolveStaticContactPushesParticleOutOfGround) {
    Particle p;
    p.position = Vec3{0.0, 0.8, 0.0};
    p.velocity = Vec3{0.0, -1.0, 0.0};

    Contact contact = collide_sphere_ground(p.position, 1.0);
    resolve_static_contact(p, contact, 1.0);

    EXPECT_NEAR(p.position.y, 1.0, 1e-12);
}

TEST(ContactSolverTest, BounceKeepsRestitutionOfSpeed){
    Particle p;
    p.position = Vec3{0.0, 0.8, 0.0};
    p.velocity = Vec3{0.0, -5.0, 0.0};

    Contact contact = collide_sphere_ground(p.position, 1.0);
    resolve_static_contact(p, contact, 0.8);

    EXPECT_NEAR(p.velocity.y, 4.0, 1e-12);
}

TEST(ContactSolverTest, ResolveContactPushesParticlesOutOfEachOther) {
    Particle p_a;
    p_a.position = Vec3{0.0, 0.0, 0.0};
    p_a.velocity = Vec3{0.0, 0.0, 0.0};
    p_a.mass = 1.0;

    Particle p_b;
    p_b.position = Vec3{1.5, 0.0, 0.0};
    p_b.velocity = Vec3{0.0, 0.0, 0.0};
    p_b.mass = 1.0;

    Contact contact = collide_spheres(p_a.position, 1.0, p_b.position, 1.0);
    resolve_contact(p_a, p_b, contact, 1.0);

    EXPECT_NEAR(p_a.position.x, -0.25, 1e-12);
    EXPECT_NEAR(p_b.position.x, 1.75, 1e-12);
}

TEST(ContactSolverTest, BounceKeepsRestitutionOfSpeedBetweenParticles){
    Particle p_a;
    p_a.position = Vec3{0.0, 0.0, 0.0};
    p_a.velocity = Vec3{5.0, 0.0, 0.0};
    p_a.mass = 1.0;

    Particle p_b;
    p_b.position = Vec3{1.5, 0.0, 0.0};
    p_b.velocity = Vec3{-5.0, 0.0, 0.0};
    p_b.mass = 1.0;

    Contact contact = collide_spheres(p_a.position, 1.0, p_b.position, 1.0);
    resolve_contact(p_a, p_b, contact, 1.0);

    EXPECT_NEAR(p_a.velocity.x, -5.0, 1e-12);
    EXPECT_NEAR(p_b.velocity.x, 5.0, 1e-12);
}