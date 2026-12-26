#include "hamilton/dynamics/rigid_body.hpp"

namespace hamilton{

    struct RigidBody{
        Particle particle;
        Mat3 inertia_tensor = identity_mat3();
        Vec3 angular_velocity;
        Vec3 torque;
        Quaternion orientation;
    };
}