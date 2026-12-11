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
        double w, x, y, z;

        Quaternion(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}
    };

    inline Quaternion operator*(const Quaternion& a, const Quaternion& b){
        return Quaternion{
            a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
        };
    }

    inline Mat3 to_rotation_matrix(const Quaternion& q){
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
            Vec3{1.0 - 2.0*(yy + zz), 2.0*(xy - wz), 2.0*(xz + wy)},
            Vec3{2.0*(xy + wz), 1.0 - 2.0*(xx + zz), 2.0*(yz - wx)},
            Vec3{2.0*(xz - wy), 2.0*(yz + wx), 1.0 - 2.0*(xx + yy)}
        };
    }
    
}