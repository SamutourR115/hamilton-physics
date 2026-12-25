#pragma once
#include "hamilton/dynamics/particle.hpp"


namespace hamilton{

    /**
     * @brief Integrates the motion of a particle using the explicit Euler method.
     */
    void integrate_explicit_euler(Particle& p, double dt);

    /**
     * @brief Integrates the motion of a particle using the symplectic Euler method.
     */
    void integrate_symplectic_euler(Particle& p, double dt);

}