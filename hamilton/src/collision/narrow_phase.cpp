#include "hamilton/collision/narrow_phase.hpp"

namespace hamilton{

    Contact collide_sphere_ground(const Vec3& center, double radius){
        Contact contact;
        contact.depth = radius - center.y;              
        contact.touching = (contact.depth > 0.0);           
        contact.normal = Vec3{0.0, 1.0, 0.0};      
        return contact;
    }

    Contact collide_spheres(const Vec3& center_a, double radius_a, const Vec3& center_b, double radius_b){
        Contact contact;
        Vec3 delta = center_a - center_b;                  
        double distance = norm(delta);                   
        contact.depth = (radius_a + radius_b) - distance;  
        contact.touching = (contact.depth > 0.0);           
        contact.normal = normalized_safe(delta, Vec3{0.0, 1.0, 0.0});                
        return contact;
    }
}