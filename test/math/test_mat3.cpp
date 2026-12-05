#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>
#include <hamilton/math/mat3.hpp>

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

TEST(Mat3Test, IdentityMatrixMultiplication){
    hamilton::Mat3 identity = hamilton::identity_mat3();
    hamilton::Vec3 vec{4.0, 5.0, 6.0};
    hamilton::Vec3 result = identity * vec;

    EXPECT_DOUBLE_EQ(result.x, 4.0);
    EXPECT_DOUBLE_EQ(result.y, 5.0);
    EXPECT_DOUBLE_EQ(result.z, 6.0);
}

TEST(Mat3Test, TransposeMatrix){
    hamilton::Mat3 mat{
        hamilton::Vec3{1.0, 2.0, 3.0},
        hamilton::Vec3{4.0, 5.0, 6.0},
        hamilton::Vec3{7.0, 8.0, 9.0}
    };

    hamilton::Mat3 transposed = hamilton::transpose(mat);

    EXPECT_DOUBLE_EQ(transposed.rows[0].x, 1.0);
    EXPECT_DOUBLE_EQ(transposed.rows[0].y, 4.0);
    EXPECT_DOUBLE_EQ(transposed.rows[0].z, 7.0);

    EXPECT_DOUBLE_EQ(transposed.rows[1].x, 2.0);
    EXPECT_DOUBLE_EQ(transposed.rows[1].y, 5.0);
    EXPECT_DOUBLE_EQ(transposed.rows[1].z, 8.0);

    EXPECT_DOUBLE_EQ(transposed.rows[2].x, 3.0);
    EXPECT_DOUBLE_EQ(transposed.rows[2].y, 6.0);
    EXPECT_DOUBLE_EQ(transposed.rows[2].z, 9.0);
}

TEST(Mat3Test, MatrixAddition){
    hamilton::Mat3 matA{
        hamilton::Vec3{1.0, 2.0, 3.0},
        hamilton::Vec3{4.0, 5.0, 6.0},
        hamilton::Vec3{7.0, 8.0, 9.0}
    };

    hamilton::Mat3 matB{
        hamilton::Vec3{9.0, 8.0, 7.0},
        hamilton::Vec3{6.0, 5.0, 4.0},
        hamilton::Vec3{3.0, 2.0, 1.0}
    };

    hamilton::Mat3 result = matA + matB;

    EXPECT_DOUBLE_EQ(result.rows[0].x, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[0].y, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[0].z, 10.0);

    EXPECT_DOUBLE_EQ(result.rows[1].x, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[1].y, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[1].z, 10.0);

    EXPECT_DOUBLE_EQ(result.rows[2].x, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[2].y, 10.0);
    EXPECT_DOUBLE_EQ(result.rows[2].z, 10.0);
}

TEST(Mat3Test_IdentityMatrixMultiplication_Test, IdentityMatrixMultiplication){
    hamilton::Mat3 identity = hamilton::identity_mat3();
    hamilton::Vec3 vec{4.0, 5.0, 6.0};
    hamilton::Vec3 result = identity * vec;

    EXPECT_DOUBLE_EQ(result.x, 4.0);
    EXPECT_DOUBLE_EQ(result.y, 5.0);
    EXPECT_DOUBLE_EQ(result.z, 6.0);
}

TEST(Mat3Test_TransposeMatrix_Test, TransposeMatrix){
    hamilton::Mat3 mat{
        hamilton::Vec3{1.0, 2.0, 3.0},
        hamilton::Vec3{4.0, 5.0, 6.0},
        hamilton::Vec3{7.0, 8.0, 9.0}
    };

    hamilton::Mat3 transposed = hamilton::transpose(mat);

    EXPECT_DOUBLE_EQ(transposed.rows[0].x, 1.0);
    EXPECT_DOUBLE_EQ(transposed.rows[0].y, 4.0);
    EXPECT_DOUBLE_EQ(transposed.rows[0].z, 7.0);

    EXPECT_DOUBLE_EQ(transposed.rows[1].x, 2.0);
    EXPECT_DOUBLE_EQ(transposed.rows[1].y, 5.0);
    EXPECT_DOUBLE_EQ(transposed.rows[1].z, 8.0);

    EXPECT_DOUBLE_EQ(transposed.rows[2].x, 3.0);
    EXPECT_DOUBLE_EQ(transposed.rows[2].y, 6.0);
    EXPECT_DOUBLE_EQ(transposed.rows[2].z, 9.0);
}

