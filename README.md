<div align="center">
<img src="docs/images/hamilton-banner.jpg" alt="Hamilton — rigid-body physics engine with Road to Zurich branding" width="100%">

# Hamilton: A Rigid-Body Physics Engine from Scratch

**Physics Simulation · Modern C++ · Robotics**

![C++](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.20+-064F8C?logo=cmake&logoColor=white)
![Field](https://img.shields.io/badge/Field-Physics%20Simulation-0A7EA4)
![Status](https://img.shields.io/badge/Status-In%20Progress-FFA500)

*A 3D rigid-body physics engine written from first principles, as the dynamics core of a future 6-DOF quadrotor simulator.*

*Named after William Rowan Hamilton, who invented the quaternions used here to represent 3D orientation.*

</div>

---

## Table of Contents

- [About](#about)
- [Motivation](#motivation)
- [Current Status](#current-status)
- [Roadmap](#roadmap)
- [Repository Structure](#repository-structure)
- [Getting Started](#getting-started)
- [Demo](#demo)
- [References](#references)
- [AI Use](#ai-use)
- [Author](#author)

---

## About

Hamilton aims to simulate the motion of rigid bodies in 3D: numerical integration of the equations of motion, quaternion-based orientation, collision detection and impulse-based contact resolution. Everything is written from scratch, from the linear algebra up, and each part is tested before the next one starts.

The first milestone, the math core, is complete: vectors, matrices and quaternions are implemented, unit-tested and validated against Eigen. The second milestone, numerical integration, is complete too: explicit Euler, symplectic (semi-implicit) Euler and RK4 are implemented, and their [energy drift](#energy-drift) has been measured over 10,000 steps. The third milestone, rigid-body rotation, is complete as well: rigid bodies are integrated with RK4 from Euler's equations, angular momentum is conserved, and the [Dzhanibekov effect](#rigid-body-rotation) appears in the simulation. Two [live demos](#demo) show the results. Collision detection comes next. See [Current Status](#current-status).

### Learning objectives

Through this project, I aim to:

1. Build a small **linear algebra** library (`Vec3`, `Mat3`, `Quaternion`) and validate it against a reference
2. Compare **numerical integrators** (Euler, semi-implicit Euler, RK4) on stability and energy drift
3. Model **rigid-body rotation** with the inertia tensor, Euler's equations and quaternions
4. Implement **collision detection** with a broad phase (AABB) and a narrow phase (SAT)
5. Resolve contacts with **impulses**, restitution and friction
6. Structure a C++ project with **CMake**, unit tests and a separate visual viewer

---

## Motivation

This engine is the first link in a chain of projects:

| # | Project | Role |
|---|---|---|
| 1 | **Hamilton** | Rigid-body physics engine (this repository) |
| 2 | **Quadrotor simulator** | 6-DOF drone dynamics built on top of Hamilton |
| 3 | **Model Predictive Control** | Controller for the simulated quadrotor |

The goal is to understand the dynamics a robot's controller relies on, not just to call a library that hides them.

---

## Current Status

| Module | State | What it contains |
|---|---|---|
| `Vec3` | Implemented, tested | `+`, `-`, scalar `*` and `/`, `dot`, `cross_product`, `norm`, `normalized`, `normalized_safe` |
| `Mat3` | Implemented, tested, checked against Eigen | `+`, matrix × scalar, matrix × vector, matrix × matrix, `identity_mat3`, `transpose`, `determinant`, `inverse` |
| `Quaternion` | Implemented, tested, checked against Eigen | Hamilton product, `+`, scalar `*` and `/`, `norm`, `normalized`, `normalized_safe`, `conjugate`, `axis_angle_to_quaternion`, `quaternion_to_rotation_matrix`, `rotate_vector`, `orientation_derivative` |
| `Particle` | Implemented | Point mass for translation only: `position`, `velocity`, `force` (accumulator), `mass` |
| Integrators | Implemented, tested | `integrate_explicit_euler`, `integrate_symplectic_euler`, `integrate_rk4` (for particles and rigid bodies) |
| `RigidBody` | Implemented, tested | A `Particle` for translation, plus `orientation`, `angular_velocity`, `torque` and `inertia_tensor`; `box_inertia`, `sphere_inertia`, `angular_acceleration` |
| World, collision | Planned | Empty files that set out the architecture |
| Viewer | Started | Two live demos: a mass on a spring, and the Dzhanibekov effect |

The tests check mathematical properties rather than single examples. The `Mat3` inverse is checked through `A * inverse(A) = I`, and inverting a singular matrix must throw an exception. Quaternion composition is checked against the matrix product, `R(qa * qb) = R(qa) * R(qb)`, the rotation matrix built from a quaternion must be orthogonal with determinant 1, and `q * conjugate(q)` must give the identity for a unit quaternion. `rotate_vector` must give the same result as that matrix.

The matrix inverse and the quaternion product are also compared with [Eigen](https://eigen.tuxfamily.org), used as a reference oracle: the same inputs go to both libraries, and the results must agree to 10⁻¹².

The integrators are tested at three levels: single steps, exact solutions, and energy over a long run. For the two Euler methods, a single-step test checks the update rule and that the force accumulator is cleared afterwards. A free-fall test then runs 1000 steps of 1 ms under gravity and compares the result with the exact solution, `v = -g t` and `y = -½ g t²`. Both methods get the final velocity exactly, since the acceleration is constant, but not the position: explicit Euler moves the particle with the velocity from the start of each step and lands about 5 mm short, while symplectic Euler uses the updated velocity and lands about 5 mm too far. The tests check the sign of each error, not just its size.

RK4 is checked against two exact solutions. It reproduces one second of free fall in a **single** step, because the position is then a quadratic function of time, which RK4 integrates exactly. On a mass-spring system, it matches `x = A cos(ωt)` to within 10⁻⁶ m after one second.

The inertia tensors of a solid box and a solid sphere, and the angular acceleration given by Euler's equations, are compared with values computed by hand. Long simulations then check the rotation itself, as described [below](#rigid-body-rotation).

### Energy drift

A 1 kg mass on a frictionless spring (k = 10 N/m) is released from 10 cm and simulated for 10,000 steps of 0.01 s. Its total energy, `½ m v² + ½ k x²`, should stay constant, so any change comes from the integrator:

| Method | Final energy / initial energy | Force evaluations per step |
|---|---:|:---:|
| Explicit Euler | 21,916.68 | 1 |
| Symplectic Euler | 1.0139 | 1 |
| RK4 | 0.9999998611 | 4 |

- **Explicit Euler** gains energy at every step. Theory predicts a factor of `1 + (k/m) dt² = 1.001` per step, and `1.001¹⁰⁰⁰⁰ ≈ 21,916.68`, which matches the measurement.
- **Symplectic Euler** does not conserve the energy exactly, but its error oscillates around zero instead of growing.
- **RK4** loses about 1.4 × 10⁻⁷ of the energy over the whole run. The loss is tiny at this step size, but it is systematic and grows quickly with `dt`.

To reproduce these numbers, build the project and run:

```bash
./build/test/hamilton_tests --gtest_filter='EnergyDriftTest.*'
```

### Rigid-body rotation

The angular acceleration follows from Euler's equations, `α = I⁻¹ (τ - ω × (I ω))`. Even without torque, the gyroscopic term `ω × (I ω)` can change the angular velocity.

To test this, a 12 kg box of 1 × 2 × 3 m spins freely at 5 rad/s around each of its axes in turn, with a tiny push of 0.01 rad/s on another axis. Each run lasts 10,000 steps of 1 ms:

| Spin axis | Moment of inertia (kg·m²) | Lowest spin rate over 10 s (rad/s) | Result |
|---|---:|---:|---|
| X | 13 (largest) | +5.000 | Stable |
| Y | 10 (intermediate) | **-5.000** | **Flips after about 3 s, then again at 9 s** |
| Z | 5 (smallest) | +5.000 | Stable |

This is the **Dzhanibekov effect**, or intermediate axis theorem: rotation is unstable only around the axis with the intermediate moment of inertia. It is not programmed anywhere in the engine. It comes out of the equations.

During the run that flips, the angular momentum seen from the world frame stays constant to within a relative error of 10⁻¹¹. This test also protects the choice of reference frame: computing the quaternion derivative in the wrong frame makes it fail immediately.

### Examples

Solve a linear system:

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

Rotate a vector with a quaternion:

```cpp
#include <cmath>
#include <hamilton/math/quaternion.hpp>

using namespace hamilton;

const double pi = std::acos(-1.0);

Quaternion q = axis_angle_to_quaternion(Vec3{0.0, 0.0, 1.0}, pi / 2.0);    // 90° around Z
Vec3 v = rotate_vector(q, Vec3{1.0, 0.0, 0.0});                            // ≈ (0, 1, 0)
```

Simulate one second of free fall:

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

Simulate a mass on a spring with RK4, passing the force as a function:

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

Spin a box freely around its intermediate axis:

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

### Design choices

- **Double precision** for every component.
- **Row storage**: a `Mat3` is three `Vec3` rows, so its products and determinant reuse `dot` and `cross_product`.
- **Quaternion convention**: components are stored as `x, y, z, w` (scalar last), and `qa * qb` applies `qb` first, then `qa`. Note that Eigen's `Quaterniond` constructor takes `w` first.
- **Header-only math**: the `Vec3`, `Mat3` and `Quaternion` functions are small, free and `inline`.
- **Explicit failure cases**: `inverse` throws `std::runtime_error` when the determinant is close to zero, `normalized` asserts on a zero vector or quaternion, and `normalized_safe` returns a fallback instead (the identity for a quaternion). Asserts are disabled in release builds.
- **Physics separate from integration**: an integrator only advances a state by one step. It knows nothing about gravity or springs, so the same problem can be run with each integrator and the results compared.
- **Two ways to supply forces**: the Euler methods read `Particle::force`, an accumulator filled before each step. RK4 needs the force at intermediate states, so it takes a `ForceFunction` instead and ignores `Particle::force`. All of them clear the accumulator at the end of the step. The acceleration is not stored, since it always follows from `force / mass`.
- **Translation first**: a `Particle` has no orientation. A rigid body's motion splits into the translation of its centre of mass, which behaves exactly like a particle, and a rotation about it, added in milestone 3.
- **Rotation in the body frame**: `angular_velocity`, `torque` and `inertia_tensor` are expressed in the axes of the body, like the readings of a drone's gyroscope. The inertia tensor is then constant. The orientation quaternion is normalized after every step.
- **A rigid body contains a particle**: `RigidBody` holds a `Particle` instead of repeating its fields, so the mass is stored in one place. The inverse inertia tensor is not stored either, since it follows from `inertia_tensor`. Caching it is left for later, if a measurement shows that it matters.
- **Dynamics code in `.cpp` files**: unlike the header-only math, the integrators are declared in headers and defined in source files.

---

## Roadmap

Each milestone counts as done only when it has a passing test or a reproducible measurement.

☐ to do · ◐ in progress · ☑ done

| # | Milestone | Validation | Status |
|---|---|---|:---:|
| 1 | **Math core**: `Vec3`, `Mat3`, `Quaternion` | Unit tests checked against Eigen as a reference oracle | ☑ |
| 2 | **Integrators**: explicit Euler, semi-implicit Euler, RK4 | Energy drift compared on a harmonic oscillator over 10⁴ steps ([results](#energy-drift)) | ☑ |
| 3 | **Rigid-body rotation**: inertia tensor, Euler's equations, quaternion orientation | Angular momentum conserved in torque-free motion; Dzhanibekov effect reproduced ([results](#rigid-body-rotation)) | ☑ |
| 4 | **Collision detection**: sphere, box and plane; AABB broad phase, SAT narrow phase | Tests on known configurations | ☐ |
| 5 | **Contact resolution**: impulses with restitution and friction | A stable stack of boxes | ☐ |
| 6 | **Quadrotor dynamics** | Continued in a separate repository | ☐ |

---

## Repository Structure

Dependencies only point towards the engine: `test/` and `viewer/` use `hamilton/`, which depends on nothing but the C++ standard library.

```
.
├── CMakeLists.txt                   # root build: library, tests, viewer
├── README.md
├── docs/images/                     # README banner and demo GIFs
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
│   │   └── collision/               # planned
│   │       ├── shape.hpp
│   │       ├── broad_phase.hpp
│   │       ├── narrow_phase.hpp
│   │       └── contact_solver.hpp
│   └── src/                         # .cpp files, same layout as include/hamilton/
│
├── test/                            # GoogleTest unit tests, same layout as the engine
│   ├── math/
│   │   ├── test_vec3.cpp
│   │   ├── test_mat3.cpp
│   │   ├── test_quaternion.cpp
│   │   └── test_eigen_oracle.cpp    # comparison with Eigen
│   └── dynamics/
│       ├── test_integrator.cpp      # exact solutions and energy drift
│       └── test_rigid_body.cpp      # inertia, angular momentum, Dzhanibekov effect
│
└── viewer/
    ├── main.cpp                     # live RK4 spring demo
    └── dzhanibekov.cpp              # live Dzhanibekov effect demo
```

---

## Getting Started

### Requirements

- A C++17 compiler (`clang` or `gcc`) and CMake 3.20+
- [Eigen](https://eigen.tuxfamily.org) (tests only): `brew install eigen` on macOS, `libeigen3-dev` on Debian/Ubuntu
- [GoogleTest](https://github.com/google/googletest) and [raylib](https://www.raylib.com) are downloaded automatically by CMake

### Installation

```bash
git clone https://github.com/SamutourR115/hamilton-physics.git
cd hamilton-physics
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

`Debug` keeps the asserts active. Use `Release` for an optimized build without them.

### Usage

```bash
ctest --test-dir build --output-on-failure    # run the unit tests
./build/viewer/viewer                         # open the viewer (RK4 spring demo)
./build/viewer/dzhanibekov                    # open the Dzhanibekov effect demo
```

---

## Demo

![A T-handle flipping in free rotation](docs/images/dzhanibekov.gif)

*The Dzhanibekov effect: a T-handle spinning around its intermediate axis flips over, with no torque applied.*

![A sphere oscillating on a spring](docs/images/spring-rk4.gif)

*A 1 kg mass on a spring (k = 10 N/m), simulated with RK4 at a fixed 10 ms step.*

---

## References

- D. Baraff, A. Witkin, *Physically Based Modeling* (SIGGRAPH course notes): <https://www.cs.cmu.edu/~baraff/sigcourse/>
- G. Fiedler, *Integration Basics* (Gaffer on Games): <https://gafferongames.com/post/integration_basics/>
- E. Catto, Box2D publications: <https://box2d.org/publications/>
- A. Chou, *Game Physics Series*: <https://allenchou.net/game-physics-series/>
- codecrafters-io, *Build your own X: Physics Engine*: <https://github.com/codecrafters-io/build-your-own-x#build-your-own-physics-engine>
- Wolfram MathWorld, mathematics reference: <https://mathworld.wolfram.com/>
- RK4, Runge–Kutta methods from Wikipedia: <https://en.wikipedia.org/wiki/Runge%E2%80%93Kutta_methods>
- Semi-implicit Euler, from Wikipedia: <https://en.wikipedia.org/wiki/Semi-implicit_Euler_method>
- Euler method, from Wikipedia: <https://en.wikipedia.org/wiki/Euler_method>
- Hamilton mechanics, from Wikipedia: <https://en.wikipedia.org/wiki/Hamiltonian_mechanics>
- Eigen repository: <https://gitlab.com/libeigen/eigen>
- raylib repository: <https://github.com/raysan5/raylib>

---

## AI Use

I use AI as a learning assistant: to explain concepts, discuss design trade-offs, review my code and edit the documentation. I write the engine code in `hamilton/` myself; during code review, the AI pointed out errors and sometimes showed a corrected snippet or a partly completed skeleton, which I then finished and integrated. 

---

## Author

**Sam**, BSc student in Computer Science (Intelligent Systems), University of Liège
[GitHub](https://github.com/SamutourR115) · [LinkedIn](https://www.linkedin.com/in/samuel-mastroscianni-395b6126b)
