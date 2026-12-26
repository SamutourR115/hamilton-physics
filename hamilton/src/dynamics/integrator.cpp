#include <hamilton/dynamics/integrator.hpp>
#include <hamilton/dynamics/rigid_body.hpp>

namespace hamilton{

    struct Derivative{
        Vec3 velocity;
        Vec3 acceleration;
    };

    /**
     * @brief Tries a state dt seconds ahead along slope d, and returns the slope there.
     *
     * @param p The particle at the start of the step. It is not modified.
     * @param d The previous slope within the same RK4 step.
     * @param force A function that computes the force acting on a particle.
     * @param dt How far ahead to try: 0, half a step or a full step.
     *
     * @return The velocity and acceleration at the tried state.
     */
    static Derivative evaluate(const Particle& p, const Derivative& d, const ForceFunction& force, double dt){
        Particle temp = p;
        temp.position = temp.position + d.velocity * dt;
        temp.velocity = temp.velocity + d.acceleration * dt;
        Derivative output;
        output.velocity = temp.velocity;
        output.acceleration = force(temp)/temp.mass;
        return output;
    }

    void integrate_explicit_euler(Particle& p, double dt){
        p.position = p.position + p.velocity * dt;
        p.velocity = p.velocity + (p.force/p.mass) * dt;
        p.force = Vec3{};
    }

    void integrate_symplectic_euler(Particle& p, double dt){
        p.velocity = p.velocity + (p.force/p.mass) * dt;
        p.position = p.position + p.velocity * dt;
        p.force = Vec3{};
    }

    void integrate_rk4(Particle& p, double dt, const ForceFunction& force){
        Derivative a = evaluate(p, Derivative{}, force, 0.0);
        Derivative b = evaluate(p, a, force, dt * 0.5);
        Derivative c = evaluate(p, b, force, dt * 0.5);
        Derivative d = evaluate(p, c, force, dt);

        Vec3 dxdt = (a.velocity + 2.0 * (b.velocity + c.velocity) + d.velocity) / 6.0;
        Vec3 dvdt = (a.acceleration + 2.0 * (b.acceleration + c.acceleration) + d.acceleration) / 6.0;

        p.position = p.position + dxdt * dt;
        p.velocity = p.velocity + dvdt * dt;
        p.force = Vec3{};
    }
}