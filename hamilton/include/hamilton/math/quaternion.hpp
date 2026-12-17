#pragma once

#include "hamilton/math/mat3.hpp"

/**
 * @brief Quaternion structure and operations
 * 
 * This structure represents a quaternion using four components: w, x, y, and z.
 * It provides basic quaternion operations such as multiplication, normalization,
 * conjugation, and conversion to rotation matrices.
 * 
 */
namespace hamilton{
    
    struct Quaternion{
        double x = 0;
        double y = 0;
        double z = 0;
        double w = 1;

    };

    inline Quaternion operator*(const Quaternion& a, const Quaternion& b){
        Quaternion r;
        r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
        r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
        r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
        r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
        return r;
    }

    inline double norm(const Quaternion& q){
        return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    }
    
    inline Quaternion normalize(const Quaternion& q){
        double n = norm(q);
        assert(n != 0.0 && "Quaternion: normalization of zero quaternion");
        return Quaternion{q.x / n, q.y / n, q.z / n, q.w / n};
    }

    inline Mat3 quaternion_to_rotation_matrix(const Quaternion& q){
        double xx = q.x * q.x;
        double yy = q.y * q.y;
        double zz = q.z * q.z;
        double xy = q.x * q.y;
        double xz = q.x * q.z;
        double yz = q.y * q.z;
        double wx = q.w * q.x;
        double wy = q.w * q.y;
        double wz = q.w * q.z;

        return Mat3{
            1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
            2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
            2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)
        };
    }
}