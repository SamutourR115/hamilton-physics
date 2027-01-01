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


    /** @brief Pushes two particles out of each other and makes them bounce.
     * 
     *  @param restitution 0 = no bounce, 1 = no energy lost. 
     *  @param p_a The first particle to resolve the contact for.
     *  @param p_b The second particle to resolve the contact for.
     *  @param contact The contact information from the collision test.
     * 
    */
    void resolve_contact(Particle& p_a, Particle& p_b, const Contact& contact, double restitution);
}