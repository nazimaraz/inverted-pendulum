#include "control/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ip
{
    namespace
    {
        constexpr auto deg = std::numbers::pi / 180.0;

        [[nodiscard]] constexpr double sq(double v) noexcept
        {
            return v * v;
        }

        [[nodiscard]] constexpr State to_state(const Estimator::Vector& v) noexcept
        {
            return {.x = v[0], .v = v[1], .theta = v[2], .omega = v[3]};
        }

        [[nodiscard]] constexpr double component(const State& s, std::size_t i) noexcept
        {
            switch (i)
            {
                case 0:
                    return s.x;
                case 1:
                    return s.v;
                case 2:
                    return s.theta;
                default:
                    return s.omega;
            }
        }

        [[nodiscard]] constexpr State bumped(State s, std::size_t i, double delta) noexcept
        {
            switch (i)
            {
                case 0:
                    s.x += delta;
                    break;
                case 1:
                    s.v += delta;
                    break;
                case 2:
                    s.theta += delta;
                    break;
                default:
                    s.omega += delta;
                    break;
            }
            return s;
        }

        // The step size for a central difference: relative where the state is
        // large, absolute where it is near zero.
        [[nodiscard]] double difference_step(double value) noexcept
        {
            return 1e-6 * std::max(1.0, std::abs(value));
        }

        // The plant's own step, minus the end-stop clamp. The clamp is a
        // discontinuity, and differencing across it yields a Jacobian that is
        // either zero or enormous; the estimate gets clamped after the fact
        // instead.
        [[nodiscard]] State propagate(const State& s, const PendulumParams& p, double force, double dt) noexcept
        {
            return integrate_rk4(s, dt, [&](const State& y) {
                return derivative(y, p, force);
            });
        }
    } // namespace

    void Estimator::configure(const EstimatorConfig& config, const PendulumParams& params) noexcept
    {
        config_ = config;
        params_ = params;
    }

    void Estimator::reset(const State& guess, double bias_guess) noexcept
    {
        mean_ = {guess.x, guess.v, guess.theta, guess.omega, bias_guess};
        covariance_ = {};

        // Deliberately not tiny. A filter that starts certain of a wrong state
        // takes far longer to recover than one that starts humble, because the
        // gain it computes from that certainty ignores the measurements telling
        // it otherwise.
        const auto initial = Vector{sq(0.05), sq(0.20), sq(10.0 * deg), sq(0.50), sq(5.0 * deg)};
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            covariance_[i][i] = initial[i];
        }

        telemetry_ = {};
    }

    State Estimator::state() const noexcept
    {
        return to_state(mean_);
    }

    void Estimator::predict(double force, double dt) noexcept
    {
        const auto base = to_state(mean_);
        const auto predicted = propagate(base, params_, force, dt);

        // F, column by column. Column 4 stays zero above the diagonal: the gyro
        // bias is a property of the sensor, not a force on the plant, so it
        // cannot move the state.
        Matrix f{};
        f[4][4] = 1.0;

        for (auto j = std::size_t{0}; j < 4; ++j)
        {
            const auto h = difference_step(component(base, j));
            const auto up = propagate(bumped(base, j, h), params_, force, dt);
            const auto down = propagate(bumped(base, j, -h), params_, force, dt);
            for (auto i = std::size_t{0}; i < 4; ++i)
            {
                f[i][j] = (component(up, i) - component(down, i)) / (2.0 * h);
            }
        }

        // Q, as unmodelled acceleration integrated across the step. Treating it
        // this way rather than as a diagonal guess is what keeps the position and
        // rate uncertainties correlated, which is most of why the filter can tell
        // a real lean from a noisy one.
        const auto dt2 = dt * dt;
        const auto dt3 = dt2 * dt;
        const auto dt4 = dt2 * dt2;

        Matrix q{};
        const auto accel_var = sq(config_.process_accel_std);
        q[0][0] = accel_var * dt4 / 4.0;
        q[0][1] = q[1][0] = accel_var * dt3 / 2.0;
        q[1][1] = accel_var * dt2;

        const auto alpha_var = sq(config_.process_alpha_std);
        q[2][2] = alpha_var * dt4 / 4.0;
        q[2][3] = q[3][2] = alpha_var * dt3 / 2.0;
        q[3][3] = alpha_var * dt2;

        q[4][4] = config_.estimate_bias ? sq(config_.bias_walk_std_dps * deg) * dt : 0.0;

        // P <- F P F' + Q
        Matrix fp{};
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            for (auto k = std::size_t{0}; k < n; ++k)
            {
                auto sum = 0.0;
                for (auto j = std::size_t{0}; j < n; ++j)
                {
                    sum += f[i][j] * covariance_[j][k];
                }
                fp[i][k] = sum;
            }
        }
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            for (auto k = std::size_t{0}; k < n; ++k)
            {
                auto sum = q[i][k];
                for (auto j = std::size_t{0}; j < n; ++j)
                {
                    sum += fp[i][j] * f[k][j];
                }
                covariance_[i][k] = sum;
            }
        }

        mean_ = {predicted.x, predicted.v, predicted.theta, predicted.omega, mean_[4]};
    }

    void Estimator::correct(const Vector& h, double residual, double variance) noexcept
    {
        Vector ph{};
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            auto sum = 0.0;
            for (auto j = std::size_t{0}; j < n; ++j)
            {
                sum += covariance_[i][j] * h[j];
            }
            ph[i] = sum;
        }

        auto innovation_variance = variance;
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            innovation_variance += h[i] * ph[i];
        }
        if (!(innovation_variance > 0.0))
        {
            return;
        }

        // K = P h' / S, then the rank-one downdate P <- P - K (h P).
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            const auto gain = ph[i] / innovation_variance;
            mean_[i] += gain * residual;
            for (auto j = std::size_t{0}; j < n; ++j)
            {
                covariance_[i][j] -= gain * ph[j];
            }
        }

        // The downdate is symmetric in exact arithmetic and not in floating
        // point. Left alone the asymmetry compounds across a few hundred thousand
        // updates until the filter diverges for no visible reason.
        for (auto i = std::size_t{0}; i < n; ++i)
        {
            for (auto j = i + 1; j < n; ++j)
            {
                const auto mean = 0.5 * (covariance_[i][j] + covariance_[j][i]);
                covariance_[i][j] = mean;
                covariance_[j][i] = mean;
            }
        }
    }

    void Estimator::update(const Measurement& z, double commanded_force, double dt) noexcept
    {
        if (dt <= 0.0)
        {
            return;
        }

        // The filter knows what was commanded and knows the actuator saturates.
        // It does not know about wind or a shove -- those arrive through Q.
        const auto force = std::clamp(commanded_force, -params_.max_force, params_.max_force);

        predict(force, dt);

        // Encoder: a direct, quantised look at one state.
        {
            const auto residual = z.encoder_x - mean_[0];
            correct({1.0, 0.0, 0.0, 0.0, 0.0}, residual, sq(std::max(config_.encoder_std_mm, 1e-3) * 1e-3));
            telemetry_.innovation_encoder_mm = residual * 1e3;
        }

        // Gyro: the rate plus the bias being estimated alongside it. The encoder
        // and the accelerometer are what make the pair separable -- on its own the
        // gyro cannot tell a slow rotation from an offset.
        {
            const auto estimating = config_.estimate_bias;
            const auto h = Vector{0.0, 0.0, 0.0, 1.0, estimating ? 1.0 : 0.0};
            const auto residual = z.gyro_rate - (mean_[3] + (estimating ? mean_[4] : 0.0));
            correct(h, residual, sq(std::max(config_.gyro_std_dps, 1e-3) * deg));
            telemetry_.innovation_gyro_dps = residual / deg;
        }

        // Accelerometer tilt: nonlinear, because what it reads depends on how hard
        // the cart is being driven and how fast the pole is turning. The filter
        // knows both, so it can predict the corruption instead of being fooled by
        // it -- which is the only reason the reading is usable while the cart is
        // accelerating to catch a fall.
        {
            const auto base = to_state(mean_);
            const auto predicted = accelerometer_tilt(base, params_, force);

            Vector h{};
            for (auto j = std::size_t{0}; j < 4; ++j)
            {
                const auto step = difference_step(component(base, j));
                const auto up = accelerometer_tilt(bumped(base, j, step), params_, force);
                const auto down = accelerometer_tilt(bumped(base, j, -step), params_, force);
                h[j] = wrap_pi(up - down) / (2.0 * step);
            }

            // theta is carried unwrapped so swing-up can count revolutions; the
            // sensor is wrapped. Only the residual has to agree.
            const auto residual = wrap_pi(z.accel_tilt - predicted);
            correct(h, residual, sq(std::max(config_.accel_std_deg, 1e-3) * deg));
            telemetry_.innovation_tilt_deg = residual / deg;
        }

        mean_[0] = std::clamp(mean_[0], -params_.track_half_length, params_.track_half_length);

        telemetry_.sigma_theta_deg = std::sqrt(std::max(covariance_[2][2], 0.0)) / deg;
        telemetry_.sigma_omega_dps = std::sqrt(std::max(covariance_[3][3], 0.0)) / deg;
        telemetry_.sigma_bias_dps = std::sqrt(std::max(covariance_[4][4], 0.0)) / deg;
    }
} // namespace ip
