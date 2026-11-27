#include "physics/pendulum.hpp"

#include <algorithm>
#include <cmath>

namespace ip
{
    State derivative(const State& s, const PendulumParams& p, double force) noexcept
    {
        const auto m = p.pole_mass;
        const auto l = p.com_distance();
        const auto total_mass = p.cart_mass + m;
        const auto pivot_inertia = p.pivot_inertia();

        const auto sin_t = std::sin(s.theta);
        const auto cos_t = std::cos(s.theta);
        const auto coupling = m * l * cos_t;

        const auto rhs_cart = force - p.cart_damping * s.v + m * l * sin_t * s.omega * s.omega;
        const auto rhs_pole = m * p.gravity * l * sin_t - p.pivot_damping * s.omega;

        const auto det = total_mass * pivot_inertia - coupling * coupling;

        return {
            .x = s.v,
            .v = (pivot_inertia * rhs_cart - coupling * rhs_pole) / det,
            .theta = s.omega,
            .omega = (total_mass * rhs_pole - coupling * rhs_cart) / det
        };
    }

    State step(const State& s, const PendulumParams& p, double actuator_force, double dt, double disturbance_force) noexcept
    {
        const auto applied = std::clamp(actuator_force, -p.max_force, p.max_force) + disturbance_force;
        auto next = integrate_rk4(s, dt, [&](const State& y) {
            return derivative(y, p, applied);
        });

        if (next.x > p.track_half_length)
        {
            next.x = p.track_half_length;
            next.v = std::min(next.v, 0.0);
        }
        else if (next.x < -p.track_half_length)
        {
            next.x = -p.track_half_length;
            next.v = std::max(next.v, 0.0);
        }
        return next;
    }

    double pole_energy(const State& s, const PendulumParams& p) noexcept
    {
        const auto l = p.com_distance();
        const auto kinetic = 0.5 * p.pivot_inertia() * s.omega * s.omega;
        const auto potential = p.pole_mass * p.gravity * l * (std::cos(s.theta) - 1.0);
        return kinetic + potential;
    }

    Point tip_position(const State& s, const PendulumParams& p) noexcept
    {
        return {.x = s.x + p.pole_length * std::sin(s.theta), .y = p.pole_length * std::cos(s.theta)};
    }
} // namespace ip
