#include "hamilton/dynamics/rigid_body.hpp"

namespace hamilton{

    Mat3 box_inertia(double mass, const Vec3& dimensions){
        double width = dimensions.x;
        double height = dimensions.y;
        double depth = dimensions.z;

        double Ixx = (1.0 / 12.0) * mass * (height * height + depth * depth);
        double Iyy = (1.0 / 12.0) * mass * (width * width + depth * depth);
        double Izz = (1.0 / 12.0) * mass * (width * width + height * height);

        return Mat3{
            Vec3{Ixx, 0.0, 0.0},
            Vec3{0.0, Iyy, 0.0},
            Vec3{0.0, 0.0, Izz}
        };
        
    }

    Mat3 sphere_inertia(double mass, double radius){
        return identity_mat3() * (2.0 / 5.0) * mass * radius * radius;
    }
}