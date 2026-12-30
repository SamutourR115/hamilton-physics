[← Back to the README](../README.md)

# Validation

How each part of Hamilton is checked, and the results it gives.

- [Math core](#math-core)
- [Integrators](#integrators)
- [Energy drift](#energy-drift)
- [Rigid-body rotation](#rigid-body-rotation)
- [Collisions](#collisions)

Run everything with:

```bash
ctest --test-dir build --output-on-failure
```

## Math core

The tests check mathematical properties rather than single examples. The `Mat3` inverse is checked through `A * inverse(A) = I`, and inverting a singular matrix must throw an exception. Quaternion composition is checked against the matrix product, `R(qa * qb) = R(qa) * R(qb)`, the rotation matrix built from a quaternion must be orthogonal with determinant 1, and `q * conjugate(q)` must give the identity for a unit quaternion. `rotate_vector` must give the same result as that matrix.

The matrix inverse and the quaternion product are also compared with [Eigen](https://eigen.tuxfamily.org), used as a reference oracle: the same inputs go to both libraries, and the results must agree to 10⁻¹².

## Integrators

The integrators are tested at three levels: single steps, exact solutions, and energy over a long run. For the two Euler methods, a single-step test checks the update rule and that the force accumulator is cleared afterwards. A free-fall test then runs 1000 steps of 1 ms under gravity and compares the result with the exact solution, `v = -g t` and `y = -½ g t²`. Both methods get the final velocity exactly, since the acceleration is constant, but not the position: explicit Euler moves the particle with the velocity from the start of each step and lands about 5 mm short, while symplectic Euler uses the updated velocity and lands about 5 mm too far. The tests check the sign of each error, not just its size.

RK4 is checked against two exact solutions. It reproduces one second of free fall in a **single** step, because the position is then a quadratic function of time, which RK4 integrates exactly. On a mass-spring system, it matches `x = A cos(ωt)` to within 10⁻⁶ m after one second.

## Energy drift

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

## Rigid-body rotation

The inertia tensors of a solid box and a solid sphere, and the angular acceleration given by Euler's equations, are compared with values computed by hand. Long simulations then check the rotation itself.

The angular acceleration follows from Euler's equations, `α = I⁻¹ (τ - ω × (I ω))`. Even without torque, the gyroscopic term `ω × (I ω)` can change the angular velocity.

To test this, a 12 kg box of 1 × 2 × 3 m spins freely at 5 rad/s around each of its axes in turn, with a tiny push of 0.01 rad/s on another axis. Each run lasts 10,000 steps of 1 ms:

| Spin axis | Moment of inertia (kg·m²) | Lowest spin rate over 10 s (rad/s) | Result |
|---|---:|---:|---|
| X | 13 (largest) | +5.000 | Stable |
| Y | 10 (intermediate) | **-5.000** | **Flips after about 3 s, then again at 9 s** |
| Z | 5 (smallest) | +5.000 | Stable |

This is the **Dzhanibekov effect**, or intermediate axis theorem: rotation is unstable only around the axis with the intermediate moment of inertia. It is not programmed anywhere in the engine. It comes out of the equations.

During the run that flips, the angular momentum seen from the world frame stays constant to within a relative error of 10⁻¹¹. This test also protects the choice of reference frame: computing the quaternion derivative in the wrong frame makes it fail immediately.

## Collisions

In progress. The only contact handled so far is a sphere against the ground.

| Check | Status |
|---|---|
| A sphere above the ground is not in contact | Tested |
| A sphere overlapping the ground by 0.2 m: contact found, with the right depth and normal | Tested |
| After the contact, the sphere is pushed back exactly onto the surface | Tested |
| After the contact, the sphere leaves with the right speed | Not tested yet |

### Order of a time step

Each step of the bouncing ball demo runs in this order:

1. Apply gravity
2. Integrate: the ball moves
3. Detect the contact
4. Resolve it: push the ball out of the ground and make it bounce

Detection must come after integration. A contact describes the ball at one instant, so a contact computed before the move is already out of date. For example, a ball 5 cm above the ground, falling at 10 m/s with a step of 0.01 s, would be drawn 5 cm inside the ground.
