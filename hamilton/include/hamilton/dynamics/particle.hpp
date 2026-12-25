#pragma once
#include "hamilton/math/vec3.hpp"

namespace hamilton{
    struct Particle{

        Vec3 position;
        Vec3 velocity;
        Vec3 force;
        double mass = 1.0;

    };

}

