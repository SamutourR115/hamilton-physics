#include <gtest/gtest.h>
#include "hamilton/collision/narrow_phase.hpp"

using namespace hamilton;

TEST(NarrowPhaseTest, SphereInTheAirDoesNotTouchGround) {
    EXPECT_FALSE(collide_sphere_ground(Vec3{0.0, 1.5, 0.0}, 1.0).touching);
}

TEST(NarrowPhaseTest, SphereOverlapsGround) {
    Contact contact = collide_sphere_ground(Vec3{0.0, 0.8, 0.0}, 1.0);
    EXPECT_TRUE(contact.touching);
    EXPECT_NEAR(contact.depth, 0.2, 1e-12);
    EXPECT_NEAR(contact.normal.y, 1.0, 1e-12);
}

TEST(NarrowPhaseTest, SphereTouchesGround) {
    Contact contact = collide_spheres(Vec3{0.0, 0.0, 0.0},1.0,
                                      Vec3{1.5, 0.0, 0.0},1.0);
    EXPECT_TRUE(contact.touching);
    EXPECT_NEAR(contact.depth, 0.5, 1e-12);
    EXPECT_NEAR(contact.normal.x, -1.0, 1e-12); 
}

TEST(NarrowPhaseTest, SphereDoesNotTouchGround){
    Contact contact = collide_spheres(Vec3{0.0, 0.0, 0.0},1.0,
                                      Vec3{3.0, 0.0, 0.0},1.0);
    EXPECT_FALSE(contact.touching);
}
    


