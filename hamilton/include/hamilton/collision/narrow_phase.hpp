#pragma once
#include "hamilton/math/vec3.hpp"

namespace hamilton{

    /** @brief Result of a collision test. The other fields are only valid if touching is true.  
    */
    struct Contact{
        bool touching = false;
        Vec3 normal;          
        double depth = 0.0;  
    };

    /** 
     * @brief Tests a sphere against the ground, the plane y = 0. 
     * 
     * @param center The center of the sphere.
     * @param radius The radius of the sphere.
     * 
     * @return A Contact struct with the results of the collision test.
    */
    Contact collide_sphere_ground(const Vec3& center, double radius);

    /** 
     * @brief Tests two spheres against each other. 
     * 
     * @param center_a The center of the first sphere.
     * @param radius_a The radius of the first sphere.
     * @param center_b The center of the second sphere.
     * @param radius_b The radius of the second sphere.
     * 
     * @return A Contact struct with the results of the collision test.
    */
    Contact collide_spheres(const Vec3& center_a, double radius_a, const Vec3& center_b, double radius_b);

}