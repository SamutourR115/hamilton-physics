#include "hamilton/dynamics/integrator.hpp"
#include "hamilton/dynamics/rigid_body.hpp"

namespace hamilton{

    struct Derivative{
        Vec3 velocity;
        Vec3 acceleration;
    };

    struct RigidBodyDerivative {
        Vec3 velocity;
        Vec3 acceleration;
        Quaternion orientation_rate;
        Vec3 angular_acceleration;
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

        /**
     * 
     * @brief Tries a state dt seconds ahead along slope d, and returns the slope there for a rigid body.
     * 
     * @param body The rigid body at the start of the step. It is not modified.
     * @param d The previous slope within the same RK4 step.
     * @param force A function that computes the force acting on a particle.
     * @param dt How far ahead to try: 0, half a step or a
     * 
     * @return The velocity, acceleration, orientation rate, and angular acceleration at the tried state.
     * 
     */
    static RigidBodyDerivative evaluate(const RigidBody& body, const RigidBodyDerivative& d, const ForceFunction& force, double dt){
        RigidBody temp = body;
        temp.particle.position = temp.particle.position + d.velocity * dt;
        temp.particle.velocity = temp.particle.velocity + d.acceleration * dt;
        temp.orientation = temp.orientation + d.orientation_rate * dt;
        temp.angular_velocity = temp.angular_velocity + d.angular_acceleration * dt;

        RigidBodyDerivative output;
        output.velocity = temp.particle.velocity;
        output.acceleration = force(temp.particle) / temp.particle.mass;
        output.orientation_rate = orientation_derivative(temp.orientation, temp.angular_velocity);
        output.angular_acceleration = angular_acceleration(temp);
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

    void integrate_rk4(RigidBody& body, double dt, const ForceFunction& force){
        RigidBodyDerivative a = evaluate(body, RigidBodyDerivative{}, force, 0.0);
        RigidBodyDerivative b = evaluate(body, a, force, dt * 0.5);
        RigidBodyDerivative c = evaluate(body, b, force, dt * 0.5);
        RigidBodyDerivative d = evaluate(body, c, force, dt);

        Vec3 dxdt = (a.velocity + 2.0 * (b.velocity + c.velocity) + d.velocity) / 6.0;
        Vec3 dvdt = (a.acceleration + 2.0 * (b.acceleration + c.acceleration) + d.acceleration) / 6.0;
        Quaternion dorientation_dt = (a.orientation_rate + 2.0 * (b.orientation_rate + c.orientation_rate) + d.orientation_rate) / 6.0;
        Vec3 domega_dt = (a.angular_acceleration + 2.0 * (b.angular_acceleration + c.angular_acceleration) + d.angular_acceleration) / 6.0;

        body.particle.position = body.particle.position + dxdt * dt;
        body.particle.velocity = body.particle.velocity + dvdt * dt;
        body.orientation = body.orientation + dorientation_dt * dt;
        body.angular_velocity = body.angular_velocity + domega_dt * dt;

        body.orientation = normalized(body.orientation);
        body.particle.force = Vec3{};
        body.torque = Vec3{};
    }

}

