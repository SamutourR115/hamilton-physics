[← Back to the README](../README.md)

# Design

## Choices

### Math

- **Double precision** for every component.
- **Row storage**: a `Mat3` is three `Vec3` rows, so its products and determinant reuse `dot` and `cross_product`.
- **Quaternion convention**: components are stored as `x, y, z, w` (scalar last), and `qa * qb` applies `qb` first, then `qa`. Note that Eigen's `Quaterniond` constructor takes `w` first.
- **Header-only math**: the `Vec3`, `Mat3` and `Quaternion` functions are small, free and `inline`.
- **Explicit failure cases**: `inverse` throws `std::runtime_error` when the determinant is close to zero, `normalized` asserts on a zero vector or quaternion, and `normalized_safe` returns a fallback instead (the identity for a quaternion). Asserts are disabled in release builds.

### Dynamics

- **Physics separate from integration**: an integrator only advances a state by one step. It knows nothing about gravity or springs, so the same problem can be run with each integrator and the results compared.
- **Two ways to supply forces**: the Euler methods read `Particle::force`, an accumulator filled before each step. RK4 needs the force at intermediate states, so it takes a `ForceFunction` instead and ignores `Particle::force`. All of them clear the accumulator at the end of the step. The acceleration is not stored, since it always follows from `force / mass`.
- **Translation first**: a `Particle` has no orientation. A rigid body's motion splits into the translation of its centre of mass, which behaves exactly like a particle, and a rotation about it, added in milestone 3.
- **A rigid body contains a particle**: `RigidBody` holds a `Particle` instead of repeating its fields, so the mass is stored in one place. The inverse inertia tensor is not stored either, since it follows from `inertia_tensor`. Caching it is left for later, if a measurement shows that it matters.
- **Rotation in the body frame**: `angular_velocity`, `torque` and `inertia_tensor` are expressed in the axes of the body, like the readings of a drone's gyroscope. The inertia tensor is then constant. The orientation quaternion is normalized after every step.
- **Dynamics code in `.cpp` files**: unlike the header-only math, the integrators are declared in headers and defined in source files.

## Repository structure

Dependencies only point towards the engine: `test/` and `viewer/` use `hamilton/`, which depends on nothing but the C++ standard library.

```
.
├── CMakeLists.txt                   # root build: library, tests, viewer
├── README.md
├── docs/                            # validation, design, examples, references, images
│
├── hamilton/                        # the engine, built as a static library
│   ├── include/hamilton/
│   │   ├── math/                    # header-only
│   │   │   ├── vec3.hpp             # 3D vectors
│   │   │   ├── mat3.hpp             # 3x3 matrices
│   │   │   └── quaternion.hpp       # 3D orientation and its derivative
│   │   ├── dynamics/
│   │   │   ├── particle.hpp         # point mass: translation only
│   │   │   ├── rigid_body.hpp       # rigid body state, inertia tensors, Euler's equations
│   │   │   ├── integrator.hpp       # explicit Euler, symplectic Euler, RK4
│   │   │   └── world.hpp            # planned
│   │   └── collision/
│   │       ├── narrow_phase.hpp     # sphere against ground
│   │       ├── contact_solver.hpp   # bounce on a fixed surface
│   │       ├── shape.hpp            # planned
│   │       └── broad_phase.hpp      # planned
│   └── src/                         # .cpp files, same layout as include/hamilton/
│
├── test/                            # GoogleTest unit tests, same layout as the engine
│   ├── math/
│   │   ├── test_vec3.cpp
│   │   ├── test_mat3.cpp
│   │   ├── test_quaternion.cpp
│   │   └── test_eigen_oracle.cpp    # comparison with Eigen
│   ├── dynamics/
│   │   ├── test_integrator.cpp      # exact solutions and energy drift
│   │   └── test_rigid_body.cpp      # inertia, angular momentum, Dzhanibekov effect
│   └── collision/
│       ├── test_narrow_phase.cpp    # sphere against ground
│       └── test_contact_solver.cpp  # push out of the ground
│
└── viewer/
    ├── main.cpp                     # live RK4 spring demo
    ├── dzhanibekov.cpp              # live Dzhanibekov effect demo
    └── bouncing_ball.cpp            # live bouncing ball demo
```
