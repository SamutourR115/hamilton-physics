#pragma once
#include <cmath>
#include "hamilton/math/vec3.hpp"
#include "hamilton/math/mat3.hpp"
#include "hamilton/math/quaternion.hpp"

namespace hamilton{
    struct particule{

        hamilton::Vec3 position;
        hamilton::Vec3 velocity;
        hamilton::Vec3 acceleration;
        hamilton::Vec3 force;
        hamilton::Mat3 inertia_tensor;
        hamilton::Mat3 inverse_inertia_tensor;
        hamilton::Quaternion orientation;
        hamilton::Vec3 angular_velocity;
        hamilton::Vec3 angular_acceleration;
        hamilton::Vec3 torque;
        double mass;

    };

}

