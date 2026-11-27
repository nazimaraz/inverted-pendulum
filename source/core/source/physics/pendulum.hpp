#pragma once

#include <concepts>
#include <numbers>

namespace ip
{
    [[nodiscard]] constexpr double wrap_pi(double angle) noexcept
    {
        constexpr auto two_pi = 2.0 * std::numbers::pi;
        while (angle > std::numbers::pi)
            angle -= two_pi;
        while (angle <= -std::numbers::pi)
            angle += two_pi;
        return angle;
    }

    struct State
    {
        double x{0.0};
        double v{0.0};
        double theta{0.0};
        double omega{0.0};

        [[nodiscard]] friend constexpr State operator+(const State& a, const State& b) noexcept
        {
            return {a.x + b.x, a.v + b.v, a.theta + b.theta, a.omega + b.omega};
        }

        [[nodiscard]] friend constexpr State operator*(const State& s, double k) noexcept
        {
            return {s.x * k, s.v * k, s.theta * k, s.omega * k};
        }
    };

    struct PendulumParams
    {
        double cart_mass{1.0};
        double pole_mass{0.20};
        double pole_length{0.80};
        double gravity{9.81};
        double cart_damping{0.10};
        double pivot_damping{0.0005};
        double track_half_length{1.8};
        double max_force{15.0};

        [[nodiscard]] constexpr double com_distance() const noexcept
        {
            return 0.5 * pole_length;
        }

        [[nodiscard]] constexpr double com_inertia() const noexcept
        {
            return pole_mass * pole_length * pole_length / 12.0;
        }

        [[nodiscard]] constexpr double pivot_inertia() const noexcept
        {
            return com_inertia() + pole_mass * com_distance() * com_distance();
        }

        [[nodiscard]] constexpr double hanging_energy() const noexcept
        {
            return -2.0 * pole_mass * gravity * com_distance();
        }
    };

    template <typename S>
    concept StateVector = requires(const S& a, const S& b, double k) {
        { a + b } -> std::convertible_to<S>;
        { a * k } -> std::convertible_to<S>;
    };

    template <StateVector S, std::invocable<const S&> Derivative>
    [[nodiscard]] constexpr S integrate_rk4(const S& y, double dt, Derivative&& f)
    {
        const S k1 = f(y);
        const S k2 = f(y + k1 * (0.5 * dt));
        const S k3 = f(y + k2 * (0.5 * dt));
        const S k4 = f(y + k3 * dt);
        return y + (k1 + (k2 + k3) * 2.0 + k4) * (dt / 6.0);
    }

    [[nodiscard]] State derivative(const State& s, const PendulumParams& p, double force) noexcept;

    [[nodiscard]] State step(const State& s, const PendulumParams& p, double actuator_force, double dt,
        double disturbance_force = 0.0) noexcept;

    [[nodiscard]] double pole_energy(const State& s, const PendulumParams& p) noexcept;

    struct Point
    {
        double x{0.0};
        double y{0.0};
    };

    [[nodiscard]] Point tip_position(const State& s, const PendulumParams& p) noexcept;
} // namespace ip
