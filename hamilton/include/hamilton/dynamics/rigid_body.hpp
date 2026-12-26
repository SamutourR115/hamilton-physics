#pragma once
#include <functional>
#include "hamilton/dynamics/particle.hpp"
#include "hamilton/math/mat3.hpp"
#include "hamilton/math/quaternion.hpp"

namespace hamilton{

    struct RigidBody{
        Particle particle;
        Mat3 inertia_tensor = identity_mat3();
        Vec3 angular_velocity;
        Vec3 torque;
        Quaternion orientation;
    };

    Mat3 box_inertia(double mass, const Vec3& dimensions);
}