#include "hamilton/collision/contact_solver.hpp"

namespace hamilton{

    void resolve_static_contact(Particle& p, const Contact& contact, double restitution){
        if(!contact.touching){
            return;
        }

        p.position = p.position + contact.depth * contact.normal;              

        const double normal_speed = dot(p.velocity, contact.normal);
        
        if(normal_speed < 0.0){                                    
            p.velocity = p.velocity - (0.8 + restitution) * normal_speed * contact.normal;
        }
    }
}