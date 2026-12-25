#include <hamilton/dynamics/integrator.hpp>

namespace hamilton{

    void integrate_explicit_euler(Particle& p, double dt){
        p.position = p.position + p.velocity * dt;
        p.velocity = p.velocity + (p.force/p.mass) * dt;
        p.force = Vec3{};
    }

    void integrate_symplectic_euler(Particle& p, double dt){
        p.velocity = p.velocity + (p.force/p.mass) * dt;
        p.position = p.position + p.velocity * dt;
        p.force = Vec3{};
    }
}