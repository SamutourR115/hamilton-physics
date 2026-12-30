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

![A T-handle flipping in free rotation](docs/images/dzhanibekov.gif)

*Nothing touches this T-handle, yet it flips over by itself. This is the **Dzhanibekov effect**. It is not programmed anywhere: it comes out of the equations of motion that Hamilton solves.*

---

## What it does

- **Moves objects in 3D**, with three integration methods: explicit Euler, symplectic Euler and RK4
- **Rotates rigid bodies**, with quaternions, inertia tensors and Euler's equations
- **Starts to handle contacts**: a ball falls, hits the ground and bounces (in progress)

The engine is written from scratch, from the linear algebra up. It depends on nothing but the C++ standard library.

## Does it work?

| Check | Result |
|---|---|
| Energy kept by RK4 on a spring, after 10,000 steps | **99.99999 %** |
| Same test with explicit Euler, for comparison | 21,917 times too much energy |
| Angular momentum in free rotation, over 10 s | constant to within 10⁻¹¹ |
| Matrix inverse and quaternion product, against Eigen | equal to within 10⁻¹² |

The method and the full results are in [Validation](docs/validation.md).

## Quick start

You need a C++17 compiler, CMake 3.20+ and [Eigen](https://eigen.tuxfamily.org) (used by the tests only): `brew install eigen` on macOS, `sudo apt install libeigen3-dev` on Ubuntu. CMake downloads [GoogleTest](https://github.com/google/googletest) and [raylib](https://www.raylib.com) by itself.

```bash
git clone https://github.com/SamutourR115/hamilton-physics.git
cd hamilton-physics
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

```bash
ctest --test-dir build --output-on-failure    # run the unit tests
./build/viewer/dzhanibekov                    # demo: the Dzhanibekov effect
./build/viewer/viewer                         # demo: a mass on a spring
./build/viewer/bouncing_ball                  # demo: a ball bouncing on the ground
```

## Example

```cpp
#include <hamilton/dynamics/integrator.hpp>

using namespace hamilton;

RigidBody body;
body.particle.mass = 12.0;
body.inertia_tensor = box_inertia(12.0, Vec3{1.0, 2.0, 3.0});
body.angular_velocity = Vec3{0.01, 5.0, 0.0};        // rad/s

auto no_force = [](const Particle&) { return Vec3{}; };

for (int i = 0; i < 4000; ++i) {                     // 4 seconds
    integrate_rk4(body, 0.001, no_force);
}
// the box has flipped: body.angular_velocity.y is now negative
```

More in [Examples](docs/examples.md).

## Roadmap

A milestone is done only when a test or a measurement proves it.

| | Milestone | Proof |
|:---:|---|---|
| ☑ | **Math core**: vectors, matrices, quaternions | Same results as Eigen |
| ☑ | **Integrators**: Euler, symplectic Euler, RK4 | [Energy drift measured](docs/validation.md#energy-drift) |
| ☑ | **Rigid-body rotation** | [Angular momentum conserved, Dzhanibekov effect reproduced](docs/validation.md#rigid-body-rotation) |
| ◐ | **Collision detection**: sphere, box, plane | Tests on known configurations |
| ◐ | **Contact response**: bounce, friction | A stable stack of boxes |
| ☐ | **Quadrotor simulator** | In a separate repository |

## Why this project

A robot's controller relies on a model of how the robot moves. I want to understand that model, not just call a library that hides it. Hamilton is the first of three projects:

**Physics engine** (this repository) → **6-DOF quadrotor simulator** → **Model Predictive Control**

## Documentation

| Page | What you will find |
|---|---|
| [Validation](docs/validation.md) | How each part is tested, with measurements |
| [Design](docs/design.md) | Technical choices and repository structure |
| [Examples](docs/examples.md) | Short programs that use the engine |
| [References](docs/references.md) | Courses, articles and libraries |

## AI use

I use AI as a learning assistant: to explain concepts, discuss design trade-offs, review my code and edit the documentation. I write the engine code in `hamilton/` myself; during code review, the AI pointed out errors and sometimes showed a corrected snippet or a partly completed skeleton, which I then finished and integrated. The CMake files, the viewer demos and part of the unit tests started from AI drafts, which I typed in, tested and adapted.

## Author

**Sam**, BSc student in Computer Science (Intelligent Systems), University of Liège
[GitHub](https://github.com/SamutourR115) · [LinkedIn](https://www.linkedin.com/in/samuel-mastroscianni-395b6126b)
