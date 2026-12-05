#pragma once
#include "hamilton/math/vec3.hpp"

namespace hamilton{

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
}