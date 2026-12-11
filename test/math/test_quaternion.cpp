#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>
#include <hamilton/math/mat3.hpp>
#include <hamilton/math/quaternion.hpp>

TEST(QuaternionTest, Multiplication){
    hamilton::Quaternion q1(1.0, 2.0, 3.0, 4.0);
    hamilton::Quaternion q2(5.0, 6.0, 7.0, 8.0);
    hamilton::Quaternion result = q1 * q2;

    EXPECT_DOUBLE_EQ(result.w, -60.0);
    EXPECT_DOUBLE_EQ(result.x, 12.0);
    EXPECT_DOUBLE_EQ(result.y, 30.0);
    EXPECT_DOUBLE_EQ(result.z, 24.0);
}

TEST(QuaternionTest, ToRotationMatrix){
    hamilton::Quaternion q(0.7071068, 0.0, 0.7071068, 0.0); // 90 degrees rotation around Y-axis
    hamilton::Mat3 rotation_matrix = hamilton::to_rotation_matrix(q);

    EXPECT_NEAR(rotation_matrix.rows[0].x, 0.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[0].y, 0.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[0].z, -1.0, 1e-6);

    EXPECT_NEAR(rotation_matrix.rows[1].x, 0.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[1].y, 1.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[1].z, 0.0, 1e-6);

    EXPECT_NEAR(rotation_matrix.rows[2].x, 1.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[2].y, 0.0, 1e-6);
    EXPECT_NEAR(rotation_matrix.rows[2].z, 0.0, 1e-6);
}
