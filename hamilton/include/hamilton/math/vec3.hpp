#pragma once
#include <cassert>
#include <cmath>

namespace hamilton{

    struct Vec3{
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
    };

    inline Vec3 operator+(const Vec3& a, const Vec3& b){
        return {a.x + b.x, a.y + b.y, a.z + b.z};
    }

    inline Vec3 operator-(const Vec3& a, const Vec3& b){
        return {a.x - b.x, a.y - b.y, a.z - b.z};
    }

    inline Vec3 operator*(const Vec3& a, double scalar){
        return {a.x * scalar, a.y * scalar, a.z * scalar};
    }

    inline Vec3 operator*(double scalar, const Vec3& a){
        return a * scalar;
    }

    inline Vec3 operator/(const Vec3& a, double scalar){
        assert(scalar != 0.0 && "Vec3: division by zero");
        return {a.x / scalar, a.y / scalar, a.z / scalar};
    }

    inline double dot(const Vec3& a, const Vec3& b){
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    inline double norm(const Vec3& a){
        return std::sqrt(dot(a, a));
    }

    inline Vec3 cross_product(const Vec3& a, const Vec3& b){
        return {
            a.y* b.z - a.z*b.y,
            a.z* b.x - a.x*b.z,
            a.x* b.y - a.y*b.x
        };
    }
    
}