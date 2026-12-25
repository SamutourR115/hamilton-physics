#pragma once
#include <functional>
#include "hamilton/dynamics/particle.hpp"

using namespace std;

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
     * @brief Computes the spring force acting on a particle based on its position.
     * 
     * @param p The particle for which to compute the spring force.
     * 
     * @return The spring force vector acting on the particle.
     */
    using ForceFunction = std::function<Vec3(const Particle&)>;

    /**
     * @brief Advances p by dt with RK4. Calls force 4 times; p.force is ignored. 
     * 
     * @param p The particle to integrate.
     * @param dt The time step for integration.
     * @param force A function that computes the force acting on the particle based on its current state.
     * 
     */
    void integrate_rk4(Particle& p, double dt, const ForceFunction& force);
}
