#pragma once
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

    /**
     * @brief Computes the inertia tensor of a box given its mass and dimensions.
     * 
     * @param mass The mass of the box.
     * @param dimensions The dimensions of the box (width, height, depth).
     * 
     * @return The inertia tensor of the box as a Mat3.
     */
    Mat3 box_inertia(double mass, const Vec3& dimensions);

    /**
     * @brief Computes the inertia tensor of a solid sphere given its mass and radius.
     * 
     * @param mass The mass of the sphere.
     * @param radius The radius of the sphere.
     * 
     * @return The inertia tensor of the sphere as a Mat3.
     */
    Mat3 sphere_inertia(double mass, double radius);
}