#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>

using hamilton::Vec3;

TEST(Vec3Test, Addition){
    Vec3 a{1.0, 2.0, 3.0};
    Vec3 b{4.0, 5.0, 6.0};
    Vec3 c = a + b;
    EXPECT_DOUBLE_EQ(c.x, 5.0);
    EXPECT_DOUBLE_EQ(c.y, 7.0);
    EXPECT_DOUBLE_EQ(c.z, 9.0);
}

TEST(Vec3Test, Soustraction){
    Vec3 a{1.0, 2.0, 3.0};
    Vec3 b{4.0, 5.0, 6.0};
    Vec3 c = a - b;
    EXPECT_DOUBLE_EQ(c.x, -3.0);
    EXPECT_DOUBLE_EQ(c.y, -3.0);
    EXPECT_DOUBLE_EQ(c.z, -3.0);
}

TEST(Vec3Test, MultpicationByScalar){
    Vec3 a{1.0, 2.0, 3.0};
    Vec3 c = a * 3;
    EXPECT_DOUBLE_EQ(c.x, 3.0);
    EXPECT_DOUBLE_EQ(c.y, 6.0);
    EXPECT_DOUBLE_EQ(c.z, 9.0);
}

TEST(Vec3Test, DivisionByScalar){
    Vec3 a{1.0, 2.0, 3.0};
    Vec3 c = a / 2;
    EXPECT_DOUBLE_EQ(c.x, 0.5);
    EXPECT_DOUBLE_EQ(c.y, 1.0);
    EXPECT_DOUBLE_EQ(c.z, 1.5);
}

TEST(Vec3Test, DotProduct){
    Vec3 a{1.0, 2.0, 3.0};
    Vec3 b{4.0, 5.0, 6.0};
    double dot_product = hamilton::dot(a, b);
    EXPECT_DOUBLE_EQ(dot_product, 32.0);
}

TEST(Vec3Test, Norm){
    Vec3 a{3.0, 4.0, 0.0};
    double norm = hamilton::norm(a);
    EXPECT_DOUBLE_EQ(norm, 5.0);
}

TEST(Vec3Test, CrossProduct){
    Vec3 a{1.0, 0.0, 0.0};
    Vec3 b{0.0, 1.0, 0.0};
    Vec3 c = hamilton::cross_product(a, b);
    EXPECT_DOUBLE_EQ(c.x, 0.0);
    EXPECT_DOUBLE_EQ(c.y, 0.0);
    EXPECT_DOUBLE_EQ(c.z, 1.0);
}
