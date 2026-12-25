#include <gtest/gtest.h>
#include <cmath>  
#include <functional> 
#include <cstdio>
#include "hamilton/dynamics/integrator.hpp"
#include "hamilton/dynamics/particle.hpp"
#include "hamilton/math/vec3.hpp"

using namespace hamilton;

Vec3 spring_force(const Particle& p){
        const double k = 10.0;
        const Vec3 equilibrium_position{0.0, 0.0, 0.0}; 
        Vec3 displacement = p.position - equilibrium_position;
        return -k * displacement; 
}

double spring_energy(const Particle& p) {
    const double k = 10.0;
    const double kinetic   = 0.5 * p.mass * dot(p.velocity, p.velocity); 
    const double potential = 0.5 * k * dot(p.position, p.position);    
    return kinetic + potential;
}

double energy_ratio(const std::function<void(Particle&, double)>& step) {
    Particle p;
    p.position = {0.1, 0.0, 0.0};
    const double start = spring_energy(p);

    for (int i = 0; i < 10000; ++i) {
        step(p, 0.01);
    }
    return spring_energy(p) / start;
}

TEST(IntegratorTest, ExplicitEulerIntegration){
    hamilton::Particle p;
    p.position = {0.0, 0.0, 0.0};
    p.velocity = {1.0, 0.0, 0.0};
    p.force = {1.0, 0.0, 0.0};
    p.mass = 1.0;

    double dt = 1.0;
    hamilton::integrate_explicit_euler(p, dt);

    EXPECT_NEAR(p.position.x, 1.0, 1e-9);
    EXPECT_NEAR(p.position.y, 0.0, 1e-9);
    EXPECT_NEAR(p.position.z, 0.0, 1e-9);

    EXPECT_NEAR(p.velocity.x, 2.0, 1e-9);
    EXPECT_NEAR(p.velocity.y, 0.0, 1e-9);
    EXPECT_NEAR(p.velocity.z, 0.0, 1e-9);

    EXPECT_EQ(p.force.x, 0.0);
    EXPECT_EQ(p.force.y, 0.0);
    EXPECT_EQ(p.force.z, 0.0);
}

TEST(IntegratorTest, SymplecticEulerIntegration){
    hamilton::Particle p;
    p.position = {0.0, 0.0, 0.0};
    p.velocity = {1.0, 0.0, 0.0};
    p.force = {1.0, 0.0, 0.0};
    p.mass = 1.0;

    double dt = 1.0;
    hamilton::integrate_symplectic_euler(p, dt);

    EXPECT_NEAR(p.position.x, 2.0, 1e-9);
    EXPECT_NEAR(p.position.y, 0.0, 1e-9);
    EXPECT_NEAR(p.position.z, 0.0, 1e-9);

    EXPECT_NEAR(p.velocity.x, 2.0, 1e-9);
    EXPECT_NEAR(p.velocity.y, 0.0, 1e-9);
    EXPECT_NEAR(p.velocity.z, 0.0, 1e-9);

    EXPECT_EQ(p.force.x, 0.0);
    EXPECT_EQ(p.force.y, 0.0);
    EXPECT_EQ(p.force.z, 0.0);
}

TEST(IntegratorTest, ExplicitEulerFreeFall){
    hamilton::Particle p;              
    const double g  = 9.81;
    const double dt = 0.001;

    for (int i = 0; i < 1000; ++i){ 
        p.force = hamilton::Vec3{0.0, -g * p.mass, 0.0};
        hamilton::integrate_explicit_euler(p, dt);
    }

    EXPECT_NEAR(p.velocity.y, -9.81, 1e-9);
    EXPECT_NEAR(p.position.y, -4.905, 0.01);

    EXPECT_GT(p.position.y, -4.905);
}

TEST(IntegratorTest, SymplecticEulerFreeFall){
    hamilton::Particle p;              
    const double g  = 9.81;
    const double dt = 0.001;

    for (int i = 0; i < 1000; ++i){ 
        p.force = hamilton::Vec3{0.0, -g * p.mass, 0.0};
        hamilton::integrate_symplectic_euler(p, dt);
    }

    EXPECT_NEAR(p.velocity.y, -9.81, 1e-9);
    EXPECT_NEAR(p.position.y, -4.905, 0.01);

    EXPECT_LT(p.position.y, -4.905);
}

TEST(IntegratorTest, RK4SpringMatchesExactSolution) {
    hamilton::Particle p;
    p.position = {0.1, 0.0, 0.0};        // lâchée à 10 cm, sans vitesse

    for (int i = 0; i < 100; ++i) {      // 100 × 0,01 s = 1 s
        hamilton::integrate_rk4(p, 0.01, spring_force);
    }

    const double omega = std::sqrt(10.0 / p.mass);   // #include <cmath>
    EXPECT_NEAR(p.position.x, 0.1 * std::cos(omega * 1.0), 1e-6);
}

TEST(IntegratorTest, RK4FreeFallInOneStep){
    hamilton::Particle p;
    const double g  = 9.81;
    const double dt = 1.0;

    auto free_fall_force = [g](const hamilton::Particle& p) {
        return hamilton::Vec3{0.0, -g * p.mass, 0.0};
    };

    hamilton::integrate_rk4(p, dt, free_fall_force);

    EXPECT_NEAR(p.velocity.y, -9.81, 1e-9);
    EXPECT_NEAR(p.position.y, -4.905, 1e-6);
}

TEST(EnergyDriftTest, ExplicitEulerEnergyDrift) {
    auto step = [](Particle& p, double dt) {
        p.force = spring_force(p);
        integrate_explicit_euler(p, dt);
    };
    double ratio = energy_ratio(step);

    std::printf("Euler explicite : %.10f\n", ratio);
    EXPECT_GT(ratio, 1000.0);            
}

TEST(EnergyDriftTest, SymplecticEulerEnergyDrift) {
    auto step = [](Particle& p, double dt) {
        p.force = spring_force(p);
        integrate_symplectic_euler(p, dt);
    };
    double ratio = energy_ratio(step);

    std::printf("Euler semi-implicite : %.10f\n", ratio);
    EXPECT_NEAR(ratio, 1.0, 0.02);     
}

TEST(EnergyDriftTest, RK4EnergyDrift) {
    auto step = [](Particle& p, double dt) {
        integrate_rk4(p, dt, spring_force);
    };
    double ratio = energy_ratio(step);

    std::printf("RK4 : %.10f\n", ratio);
    EXPECT_NEAR(ratio, 1.0, 1e-6);
}   
