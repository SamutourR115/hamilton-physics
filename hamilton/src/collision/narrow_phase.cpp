#include "hamilton/collision/narrow_phase.hpp"

namespace hamilton{

    Contact collide_sphere_ground(const Vec3& center, double radius){
        Contact contact;
        contact.depth = radius - center.y;              
        contact.touching = (contact.depth > 0.0);           
        contact.normal = Vec3{0.0, 1.0, 0.0};      
        return contact;
    }
}