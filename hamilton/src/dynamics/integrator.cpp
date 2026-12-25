#include <hamilton/dynamics/integrator.hpp>

namespace hamilton{

    struct Derivative{
        Vec3 velocity;
        Vec3 acceleration;
    };

    /**
     * @brief Advances p by dt with RK4. Forces come only from `force`:
     *         p.force is ignored, then cleared.
     *
     * @param p The particle whose state is being evaluated.
     * @param d The derivative of the particle's state at the previous time step.
     * @param force A function that computes the force acting on the particle based on its current
     * state.
     * @param dt The time step for integration.
     * 
     * @return The derivative of the particle's state at the current time step.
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