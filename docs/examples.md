[← Back to the README](../README.md)

# Examples

Each example uses only the public headers of the engine.

## Solve a linear system

```cpp
#include <hamilton/math/mat3.hpp>

using namespace hamilton;

Mat3 a{
    Vec3{4.0, 7.0, 2.0},
    Vec3{3.0, 6.0, 1.0},
    Vec3{2.0, 5.0, 1.0}
};
Vec3 b{1.0, 2.0, 3.0};

Vec3 x = inverse(a) * b;    // solves a * x = b
```

## Rotate a vector with a quaternion

```cpp
#include <cmath>
#include <hamilton/math/quaternion.hpp>

using namespace hamilton;

const double pi = std::acos(-1.0);

Quaternion q = axis_angle_to_quaternion(Vec3{0.0, 0.0, 1.0}, pi / 2.0);    // 90° around Z
Vec3 v = rotate_vector(q, Vec3{1.0, 0.0, 0.0});                            // ≈ (0, 1, 0)
```

## Simulate one second of free fall

```cpp
#include <hamilton/dynamics/integrator.hpp>

using namespace hamilton;

Particle p;                                   // at the origin, at rest, mass 1 kg
const double dt = 0.001;

for (int i = 0; i < 1000; ++i) {              // 1000 steps of 1 ms
    p.force = Vec3{0.0, -9.81 * p.mass, 0.0}; // gravity, recomputed every step
    integrate_symplectic_euler(p, dt);        // advances p, then clears p.force
}
// p.velocity.y ≈ -9.81, p.position.y ≈ -4.91 (exact value: -4.905)
```

## Simulate a mass on a spring with RK4, passing the force as a function

```cpp
#include <hamilton/dynamics/integrator.hpp>

using namespace hamilton;

Particle p;
p.position = Vec3{0.1, 0.0, 0.0};             // released from 10 cm

auto spring = [](const Particle& q) { return -10.0 * q.position; };   // F = -k x

for (int i = 0; i < 100; ++i) {               // 100 steps of 10 ms
    integrate_rk4(p, 0.01, spring);           // evaluates the force 4 times per step
}
```

## Spin a box freely around its intermediate axis

```cpp
#include <hamilton/dynamics/integrator.hpp>

using namespace hamilton;

RigidBody body;
body.particle.mass = 12.0;
body.inertia_tensor = box_inertia(12.0, Vec3{1.0, 2.0, 3.0});
body.angular_velocity = Vec3{0.01, 5.0, 0.0};        // body frame, in rad/s

auto no_force = [](const Particle&) { return Vec3{}; };

for (int i = 0; i < 4000; ++i) {                     // 4 s: the box has flipped
    integrate_rk4(body, 0.001, no_force);
}
// body.angular_velocity.y is now negative
```
