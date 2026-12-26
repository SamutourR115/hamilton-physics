#pragma once
#include <cmath>
#include <cassert>
#include "hamilton/math/mat3.hpp"

namespace hamilton{

    /**
     * @brief Quaternion q = w + xi + yj + zk, used to represent 3D rotations.
     *
     * Components are stored in the order x, y, z, w (scalar part last), so
     * Quaternion{0, 0, 0, 1} is the identity, which is also the default value.
     * Only unit quaternions represent rotations.
     *
     * The free functions below provide the Hamilton product, norm,
     * normalization, conjugate, conversion from axis-angle, conversion to a
     * rotation matrix and vector rotation.
     */
    struct Quaternion{
        double x = 0;
        double y = 0;
        double z = 0;
        double w = 1;
    };

    inline Quaternion operator+(const Quaternion& a, const Quaternion& b){
        return Quaternion{a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
    }

    inline Quaternion operator*(const Quaternion& a, const Quaternion& b){
        Quaternion r;
        r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
        r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
        r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
        r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
        return r;
    }

    inline Quaternion operator*(double s, const Quaternion& q){
        return Quaternion{s * q.x, s * q.y, s * q.z, s * q.w};
    }

    inline Quaternion operator*(const Quaternion& q, double scalar){
        return scalar * q;
    }

    inline Quaternion operator/(const Quaternion& q, double scalar){
        return q * (1.0 / scalar);
    }

    inline double norm(const Quaternion& q){
        return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    }

    inline Quaternion normalized(const Quaternion& q){
        double n = norm(q);
        assert(n > kEpsilon && "Quaternion: normalization of zero quaternion");
        return Quaternion{q.x / n, q.y / n, q.z / n, q.w / n};
    }

    inline Quaternion normalized_safe(const Quaternion& q){
        double n = norm(q);
        if (n < kEpsilon) {
            return Quaternion{0.0, 0.0, 0.0, 1.0};
        }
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
            Vec3{1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)},
            Vec3{2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)},
            Vec3{2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)}
        };
    }

    inline Quaternion conjugate(const Quaternion& q){
        return Quaternion{-q.x, -q.y, -q.z, q.w};
    }

    /**
     * @brief Unit quaternion for a rotation of angle_rad around axis.
     * @param axis      Rotation axis. Normalized internally, must not be zero.
     * @param angle_rad Angle in radians, counterclockwise around axis (right-hand rule).
     */
    inline Quaternion axis_angle_to_quaternion(const Vec3& axis, double angle_rad){
        Vec3 n = normalized(axis);
        double half_angle = angle_rad / 2.0;
        double s = std::sin(half_angle);
        return Quaternion{n.x * s, n.y * s, n.z * s,
                            std::cos(half_angle)};
    }

    /**
     * @brief Computes the derivative of the orientation quaternion given the current orientation and angular velocity.
     * 
     * @param q The current orientation quaternion.
     * @param angular_velocity Angular velocity in the body frame, in rad/s..
     * 
     * @return The derivative of the orientation quaternion.
     */
    inline Quaternion orientation_derivative(const Quaternion& q, const Vec3& angular_velocity){
        Quaternion omega{angular_velocity.x, angular_velocity.y, angular_velocity.z, 0.0};
        Quaternion q_dot = 0.5 * (q * omega);
        return q_dot;
    }

    inline Vec3 rotate_vector(const Quaternion& q, const Vec3& v){
        Quaternion p{v.x, v.y, v.z, 0.0};
        Quaternion r = q * p * conjugate(q);
        return Vec3{r.x, r.y, r.z};
    }
}
