#pragma once
#include <functional>
#include "hamilton/dynamics/particle.hpp"
#include "hamilton/dynamics/rigid_body.hpp"

namespace hamilton{

    /**
     * @brief Integrates the motion of a particle using the explicit Euler method.
     * 
     * @param p The particle to integrate.
     * @param dt The time step for integration.
     * 
     */
    void integrate_explicit_euler(Particle& p, double dt);

    /**
     * @brief Integrates the motion of a particle using the symplectic Euler method.
     * 
     * @param p The particle to integrate.
     * @param dt The time step for integration.
     */
    void integrate_symplectic_euler(Particle& p, double dt);

    /**
     * @brief A function that takes a particle and returns the force acting on it.
     */
    using ForceFunction = std::function<Vec3(const Particle&)>;

    /**
     * @brief Advances p by dt with RK4. Calls force 4 times; p.force is ignored, then cleared.
     * 
     * @param p The particle to integrate.
     * @param dt The time step for integration.
     * @param force A function that computes the force acting on the particle based on its current state.
     * 
     */
    void integrate_rk4(Particle& p, double dt, const ForceFunction& force);

    /** @brief Advances a rigid body by dt with RK4. body.torque (body frame) is held         constant during the step. The force and torque are then cleared. */
    void integrate_rk4(RigidBody& body, double dt, const ForceFunction& force);
}
