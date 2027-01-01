#include "hamilton/collision/contact_solver.hpp"

namespace hamilton{

    void resolve_static_contact(Particle& p, const Contact& contact, double restitution){
        if(!contact.touching){
            return;
        }

        p.position = p.position + contact.depth * contact.normal;              

        const double normal_speed = dot(p.velocity, contact.normal);
        
        if(normal_speed < 0.0){                                    
            p.velocity = p.velocity - (1.0 + restitution) * normal_speed * contact.normal;
        }
    }

    void resolve_contact(Particle& p_a, Particle& p_b, const Contact& contact, double restitution){
        if(!contact.touching){
            return;
        }
        const double total_mass = p_a.mass + p_b.mass;
        p_a.position = p_a.position + (contact.depth * (p_b.mass / total_mass)) * contact.normal;  
        p_b.position = p_b.position - (contact.depth * (p_a.mass / total_mass)) * contact.normal;   
        const double relative_speed = dot(p_a.velocity - p_b.velocity, contact.normal);
        
        if(relative_speed < 0.0){                                      
            const double impulse_magnitude = (1.0 + restitution) * relative_speed / (1.0 / p_a.mass + 1.0 / p_b.mass);
            const Vec3 impulse = impulse_magnitude * contact.normal;

            p_a.velocity = p_a.velocity - (impulse / p_a.mass);  
            p_b.velocity = p_b.velocity + (impulse / p_b.mass);  
        }
    }
}