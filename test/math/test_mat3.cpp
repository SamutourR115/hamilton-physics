#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>
#include <hamilton/math/mat3.hpp>

TEST(Mat3Test_MatrixVectorMultiplication, MatrixVectorMultiplication){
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

TEST(Mat3Test_IdentityMatrixMultiplication, IdentityMatrixMultiplication){
    hamilton::Mat3 identity = hamilton::identity_mat3();
    hamilton::Vec3 vec{4.0, 5.0, 6.0};
    hamilton::Vec3 result = identity * vec;

    EXPECT_DOUBLE_EQ(result.x, 4.0);
    EXPECT_DOUBLE_EQ(result.y, 5.0);
    EXPECT_DOUBLE_EQ(result.z, 6.0);
}

TEST(Mat3Test_TransposeMatrix, TransposeMatrix){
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

TEST(Mat3Test_MatrixAddition, MatrixAddition){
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

TEST(Mat3Test_MatrixAddition_Test, MatrixAddition){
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

TEST(Mat3Test_MatrixMultiplication_Test, MatrixMultiplication){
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

    hamilton::Mat3 result = matA * matB;

    EXPECT_DOUBLE_EQ(result.rows[0].x, 30.0);
    EXPECT_DOUBLE_EQ(result.rows[0].y, 24.0);
    EXPECT_DOUBLE_EQ(result.rows[0].z, 18.0);

    EXPECT_DOUBLE_EQ(result.rows[1].x, 84.0);
    EXPECT_DOUBLE_EQ(result.rows[1].y, 69.0);
    EXPECT_DOUBLE_EQ(result.rows[1].z, 54.0);

    EXPECT_DOUBLE_EQ(result.rows[2].x, 138.0);
    EXPECT_DOUBLE_EQ(result.rows[2].y, 114.0);
    EXPECT_DOUBLE_EQ(result.rows[2].z, 90.0);
}

TEST(Mat3Test_Determinant_Test, Determinant){
    hamilton::Mat3 mat{
        hamilton::Vec3{1.0, 2.0, 3.0},
        hamilton::Vec3{0.0, 1.0, 4.0},
        hamilton::Vec3{5.0, 6.0, 0.0}
    };

    double det = hamilton::determinant(mat);

    EXPECT_DOUBLE_EQ(det, 1.0);
}

TEST(Mat3Test_Inverse_Test, Inverse){
    hamilton::Mat3 mat{
        hamilton::Vec3{4.0, 7.0, 2.0},
        hamilton::Vec3{3.0, 6.0, 1.0},
        hamilton::Vec3{2.0, 5.0, 1.0}
    };

    hamilton::Mat3 inv = hamilton::inverse(mat);
    hamilton::Mat3 identity = hamilton::identity_mat3();
    hamilton::Mat3 result = mat * inv;

    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(result.rows[i].x, identity.rows[i].x, 1e-9);
        EXPECT_NEAR(result.rows[i].y, identity.rows[i].y, 1e-9);
        EXPECT_NEAR(result.rows[i].z, identity.rows[i].z, 1e-9);
    }
}

TEST(Mat3Test_InverseSingularMatrix_Test, InverseSingularMatrix){
    hamilton::Mat3 singularMat{
        hamilton::Vec3{1.0, 2.0, 3.0},
        hamilton::Vec3{4.0, 5.0, 6.0},
        hamilton::Vec3{7.0, 8.0, 9.0}
    };

    EXPECT_THROW(hamilton::inverse(singularMat), std::runtime_error);
}