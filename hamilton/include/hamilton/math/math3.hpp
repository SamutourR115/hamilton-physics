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


}