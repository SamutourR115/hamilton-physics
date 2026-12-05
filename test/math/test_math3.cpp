#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>
#include <hamilton/math/math3.hpp>

TEST(Mat3Test, MatrixVectorMultiplication){
    hamilton::Mat3 mat{
        hamilton::Vec3{1.0, 0.0, 0.0},
        hamilton::Vec3{0.0, 1.0, 0.0},
        hamilton::Vec3{0.0, 0.0, 1.0}
    };

    hamilton::Vec3 vec{1.0, 2.0, 3.0};
    hamilton::Vec3 result = mat * vec;

    EXPECT_DOUBLE_EQ(result.x, 1.0);
    EXPECT_DOUBLE_EQ(result.y, 2.0);
    EXPECT_DOUBLE_EQ(result.z, 3.0);
}