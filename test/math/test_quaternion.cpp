#include <cmath>
#include <gtest/gtest.h>
#include <hamilton/math/vec3.hpp>
#include <hamilton/math/mat3.hpp>
#include <hamilton/math/quaternion.hpp>

using hamilton::Mat3;
using hamilton::Quaternion;

namespace {
    const double kPi = std::acos(-1.0);   // portable, unlike M_PI

    // Compare two matrices element by element
    void expect_mat3_near(const Mat3& a, const Mat3& b, double tol) {
        for (int i = 0; i < 3; ++i) {
            EXPECT_NEAR(a.rows[i].x, b.rows[i].x, tol);
            EXPECT_NEAR(a.rows[i].y, b.rows[i].y, tol);
            EXPECT_NEAR(a.rows[i].z, b.rows[i].z, tol);
        }
    }
}

// Convention: Quaternion{x, y, z, w}

TEST(QuaternionTest, DefaultIsIdentity) {
    Quaternion q;
    EXPECT_DOUBLE_EQ(q.x, 0.0);
    EXPECT_DOUBLE_EQ(q.y, 0.0);
    EXPECT_DOUBLE_EQ(q.z, 0.0);
    EXPECT_DOUBLE_EQ(q.w, 1.0);
}

TEST(QuaternionTest, Multiplication) {
    Quaternion q1{1.0, 2.0, 3.0, 4.0};   // x=1, y=2, z=3, w=4
    Quaternion q2{5.0, 6.0, 7.0, 8.0};   // x=5, y=6, z=7, w=8
    Quaternion r = q1 * q2;

    EXPECT_DOUBLE_EQ(r.w, -6.0);    // 4*8 - 1*5 - 2*6 - 3*7
    EXPECT_DOUBLE_EQ(r.x, 24.0);    // 4*5 + 1*8 + 2*7 - 3*6
    EXPECT_DOUBLE_EQ(r.y, 48.0);    // 4*6 - 1*7 + 2*8 + 3*5
    EXPECT_DOUBLE_EQ(r.z, 48.0);    // 4*7 + 1*6 - 2*5 + 3*8
}

TEST(QuaternionTest, NormAndNormalization) {
    Quaternion q{1.0, 2.0, 3.0, 4.0};
    EXPECT_DOUBLE_EQ(hamilton::norm(q), std::sqrt(30.0));

    Quaternion n = hamilton::normalized(q);
    EXPECT_NEAR(hamilton::norm(n), 1.0, 1e-12);
}

TEST(QuaternionTest, ToRotationMatrix90AroundZ) {
    const double s = std::sin(kPi / 4.0);
    const double c = std::cos(kPi / 4.0);
    Quaternion q{0.0, 0.0, s, c};   // 90 degrees around Z

    Mat3 r = hamilton::quaternion_to_rotation_matrix(q);
    Mat3 expected{
        hamilton::Vec3{0.0, -1.0, 0.0},
        hamilton::Vec3{1.0,  0.0, 0.0},
        hamilton::Vec3{0.0,  0.0, 1.0}
    };
    expect_mat3_near(r, expected, 1e-12);
}

TEST(QuaternionTest, CompositionMatchesMatrixProduct) {
    const double s = std::sin(kPi / 4.0);
    const double c = std::cos(kPi / 4.0);
    Quaternion qa{0.0, 0.0, s, c};   // 90 degrees around Z
    Quaternion qb{s, 0.0, 0.0, c};   // 90 degrees around X

    // R(qa * qb) must equal R(qa) * R(qb)
    Mat3 from_quaternion = hamilton::quaternion_to_rotation_matrix(qa * qb);
    Mat3 from_matrices = hamilton::quaternion_to_rotation_matrix(qa)
                       * hamilton::quaternion_to_rotation_matrix(qb);

    expect_mat3_near(from_quaternion, from_matrices, 1e-12);
}

TEST(QuaternionTest, Conjugate) {
    Quaternion q{1.0, 2.0, 3.0, 4.0};
    Quaternion qc = hamilton::conjugate(q);

    EXPECT_DOUBLE_EQ(qc.x, -1.0);
    EXPECT_DOUBLE_EQ(qc.y, -2.0);
    EXPECT_DOUBLE_EQ(qc.z, -3.0);
    EXPECT_DOUBLE_EQ(qc.w, 4.0);
}

TEST(QuaternionTest, AxisAngleToQuaternion) {
    hamilton::Vec3 axis{0.0, 0.0, 2.0};
    Quaternion q = hamilton::axis_angle_to_quaternion(axis, kPi / 2.0); 
    
    const double half_sqrt2 = std::sqrt(2.0) / 2.0;
    EXPECT_NEAR(q.x, 0.0,        1e-12);
    EXPECT_NEAR(q.y, 0.0,        1e-12);
    EXPECT_NEAR(q.z, half_sqrt2, 1e-12);
    EXPECT_NEAR(q.w, half_sqrt2, 1e-12);
}


TEST(QuaternionTest, NormalizedSafe) {
    Quaternion q{0.0, 0.0, 0.0, 0.0};
    Quaternion n = hamilton::normalized_safe(q);
    EXPECT_DOUBLE_EQ(n.x, 0.0);
    EXPECT_DOUBLE_EQ(n.y, 0.0);
    EXPECT_DOUBLE_EQ(n.z, 0.0);
    EXPECT_DOUBLE_EQ(n.w, 1.0); // Identity quaternion
}

TEST(QuaternionTest, NormalizedSafeNonZero) {
    Quaternion q{1.0, 2.0, 3.0, 4.0};
    Quaternion n = hamilton::normalized_safe(q);
    EXPECT_NEAR(hamilton::norm(n), 1.0, 1e-12);
}

TEST(QuaternionTest, RotationMatrixIsOrthogonal) {
    const double angle = kPi / 3.0; // 60 degrees
    hamilton::Vec3 axis{1.0, 1.0, 1.0}; // Diagonal axis

    Quaternion q = hamilton::axis_angle_to_quaternion(axis, angle);
    Mat3 r = hamilton::quaternion_to_rotation_matrix(q);

    // A rotation matrix is orthogonal and has determinant 1
    Mat3 rt = hamilton::transpose(r);
    Mat3 identity = r * rt;

    expect_mat3_near(identity, hamilton::identity_mat3(), 1e-12);
    EXPECT_NEAR(hamilton::determinant(r), 1.0, 1e-12);
}

TEST(QuaternionTest, RotateVector) {
    const double angle = kPi / 2.0; // 90 degrees
    hamilton::Vec3 axis{0.0, 0.0, 1.0}; // Z-axis
    hamilton::Vec3 v{1.0, 0.0, 0.0}; // X-axis

    Quaternion q = hamilton::axis_angle_to_quaternion(axis, angle);
    hamilton::Vec3 rotated_v = hamilton::rotate_vector(q, v);

    EXPECT_NEAR(rotated_v.x, 0.0, 1e-12);
    EXPECT_NEAR(rotated_v.y, 1.0, 1e-12);
    EXPECT_NEAR(rotated_v.z, 0.0, 1e-12);
}

TEST(QuaternionTest, RotateVectorMatchesMatrix) {
    Quaternion q = hamilton::axis_angle_to_quaternion(hamilton::Vec3{1.0, -2.0, 0.5}, 0.7);
    hamilton::Vec3 v{0.3, 2.0, -1.0};

    hamilton::Vec3 from_quaternion = hamilton::rotate_vector(q, v);
    hamilton::Vec3 from_matrix = hamilton::quaternion_to_rotation_matrix(q) * v;

    EXPECT_NEAR(from_quaternion.x, from_matrix.x, 1e-12);
    EXPECT_NEAR(from_quaternion.y, from_matrix.y, 1e-12);
    EXPECT_NEAR(from_quaternion.z, from_matrix.z, 1e-12);
}

TEST(QuaternionTest, ConjugateIsInverseForUnitQuaternion) {
    Quaternion q = hamilton::normalized(Quaternion{1.0, 2.0, 3.0, 4.0});
    Quaternion r = q * hamilton::conjugate(q);

    // q × q* doit donner l'identité {0, 0, 0, 1}
    EXPECT_NEAR(r.x, 0.0, 1e-12);
    EXPECT_NEAR(r.y, 0.0, 1e-12);
    EXPECT_NEAR(r.z, 0.0, 1e-12);
    EXPECT_NEAR(r.w, 1.0, 1e-12);
}

TEST(QuaternionTest, OrientationDerivativeFromIdentity) {
    Quaternion q;   
    Quaternion dq = hamilton::orientation_derivative(q, hamilton::Vec3{0.0, 0.0, 2.0});

    EXPECT_NEAR(dq.x, 0.0, 1e-12);
    EXPECT_NEAR(dq.y, 0.0, 1e-12);
    EXPECT_NEAR(dq.z, 1.0, 1e-12);
    EXPECT_NEAR(dq.w, 0.0, 1e-12);
}

TEST(QuaternionTest, ScalarMultiplicationBothWays) {
    Quaternion a = Quaternion{1.0, 2.0, 3.0, 4.0} * 2.0;
    Quaternion b = 2.0 * Quaternion{1.0, 2.0, 3.0, 4.0};

    EXPECT_DOUBLE_EQ(a.x, 2.0);
    EXPECT_DOUBLE_EQ(a.w, 8.0);
    EXPECT_DOUBLE_EQ(b.x, 2.0);
    EXPECT_DOUBLE_EQ(b.w, 8.0);
}

TEST(QuaternionTest, OrientationDerivativeUsesBodyFrame) {
    const double h = std::sqrt(2.0) / 2.0;
    Quaternion q{h, 0.0, 0.0, h};  
    Quaternion dq = hamilton::orientation_derivative(q, hamilton::Vec3{0.0, 0.0, 2.0});

    EXPECT_NEAR(dq.x, 0.0, 1e-12);
    EXPECT_NEAR(dq.y, -h,  1e-12);  
    EXPECT_NEAR(dq.z, h,   1e-12);
    EXPECT_NEAR(dq.w, 0.0, 1e-12);
}
