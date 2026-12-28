#pragma once
#include "hamilton/collision/narrow_phase.hpp"
#include "hamilton/dynamics/particle.hpp"

namespace hamilton{

    /** @brief Pushes p out of a fixed surface and makes it bounce.
     * 
     *  @param restitution 0 = no bounce, 1 = no energy lost. 
     *  @param p The particle to resolve the contact for.
     *  @param contact The contact information from the collision test.
     * 
    */
    void resolve_static_contact(Particle& p, const Contact& contact, double restitution);
}