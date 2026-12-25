#pragma once
#include "hamilton/dynamics/particle.hpp"

namespace hamilton{

    void integrate_explicit_euler(Particle& p, double dt);

    void integrate_symplectic_euler(Particle& p, double dt);

}