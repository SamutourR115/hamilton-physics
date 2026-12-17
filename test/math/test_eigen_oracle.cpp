#include <gtest/gtest.h>
#include <Eigen/Dense>
#include <hamilton/math/mat3.hpp>
#include <hamilton/math/quaternion.hpp>

TEST(EigenOracleTest, MatrixInverse) {
    // La même matrice, des deux côtés
    hamilton::Mat3 h{
        hamilton::Vec3{4.0, 7.0, 2.0},
        hamilton::Vec3{3.0, 6.0, 1.0},
        hamilton::Vec3{2.0, 5.0, 1.0}
    };
    Eigen::Matrix3d e;
    e << 4.0, 7.0, 2.0,
         3.0, 6.0, 1.0,
         2.0, 5.0, 1.0;

    hamilton::Mat3 h_inv = hamilton::inverse(h);
    Eigen::Matrix3d e_inv = e.inverse();

    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(h_inv.rows[i].x, e_inv(i, 0), 1e-12);
        EXPECT_NEAR(h_inv.rows[i].y, e_inv(i, 1), 1e-12);
        EXPECT_NEAR(h_inv.rows[i].z, e_inv(i, 2), 1e-12);
    }
}

TEST(EigenOracleTest, QuaternionProduct) {
    hamilton::Quaternion h1{1.0, 2.0, 3.0, 4.0};
    hamilton::Quaternion h2{5.0, 6.0, 7.0, 8.0};

    Eigen::Quaterniond e1(h1.w, h1.x, h1.y, h1.z); 
    Eigen::Quaterniond e2(h2.w, h2.x, h2.y, h2.z);

    hamilton::Quaternion h_prod = h1 * h2;
    Eigen::Quaterniond e_prod = e1 * e2;

    EXPECT_NEAR(h_prod.w, e_prod.w(), 1e-12);
    EXPECT_NEAR(h_prod.x, e_prod.x(), 1e-12);
    EXPECT_NEAR(h_prod.y, e_prod.y(), 1e-12);
    EXPECT_NEAR(h_prod.z, e_prod.z(), 1e-12);
}
