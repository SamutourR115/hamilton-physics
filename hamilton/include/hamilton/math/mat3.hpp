#pragma once
#include <cmath>
#include <stdexcept>
#include "hamilton/math/vec3.hpp"

namespace hamilton{

    /**
     * @brief 3x3 matrix stored as three Vec3 rows.
     *
     * The free functions below provide addition, multiplication by a scalar,
     * a vector or a matrix, transpose, determinant and inverse.
     */
    struct Mat3{
        Vec3 rows[3];
    };

    inline Vec3 operator*(const Mat3& a, const Vec3& b){
        return {
            Vec3{
                dot(a.rows[0], b),
                dot(a.rows[1], b),
                dot(a.rows[2], b)
            }
        };
    }

    inline Mat3 identity_mat3(){
        return Mat3{
            Vec3{1.0, 0.0, 0.0},
            Vec3{0.0, 1.0, 0.0},
            Vec3{0.0, 0.0, 1.0}
        };
    }

    inline Mat3 transpose(const Mat3& a){
        return Mat3{
            Vec3{a.rows[0].x, a.rows[1].x, a.rows[2].x},
            Vec3{a.rows[0].y, a.rows[1].y, a.rows[2].y},
            Vec3{a.rows[0].z, a.rows[1].z, a.rows[2].z}
        };
    }

    inline Mat3 operator+(const Mat3& a, const Mat3& b){
        return Mat3{ a.rows[0] + b.rows[0], a.rows[1] + b.rows[1], a.rows[2] + b.rows[2] };
    }

    inline Mat3 operator*(const Mat3& a, const Mat3& b){
        Mat3 bt = transpose(b);
        Mat3 result;
        for (int i = 0; i < 3; ++i) {
            result.rows[i] = Vec3{
                dot(a.rows[i], bt.rows[0]),
                dot(a.rows[i], bt.rows[1]),
                dot(a.rows[i], bt.rows[2])
            };
        }
    return result;
    }

    inline Mat3 operator*(const Mat3& a, double scalar){
        return Mat3{ a.rows[0] * scalar, a.rows[1] * scalar, a.rows[2] * scalar };
    }

    inline double determinant(const Mat3& a){
        double det = dot(a.rows[0],cross_product(a.rows[1], a.rows[2]));
        return det;
    }

    /**
     * @brief Inverse of a, computed from its cofactors.
     * @throws std::runtime_error if |det(a)| < kEpsilon.
     */
    inline Mat3 inverse(const Mat3& a){
        double det = determinant(a);

        if(std::abs(det) < kEpsilon){
            throw std::runtime_error("Matrix is singular and cannot be inverted.");
        }

        double invDet = 1.0 / det;

        Mat3 cofactor;
        cofactor.rows[0] = cross_product(a.rows[1], a.rows[2]);
        cofactor.rows[1] = cross_product(a.rows[2], a.rows[0]);
        cofactor.rows[2] = cross_product(a.rows[0], a.rows[1]);

        return transpose(cofactor) * invDet;
    }
}
