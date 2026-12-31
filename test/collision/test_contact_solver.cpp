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