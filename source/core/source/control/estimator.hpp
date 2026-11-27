#pragma once

#include <array>
#include <cstddef>

#include "physics/pendulum.hpp"
#include "physics/sensors.hpp"

namespace ip
{
    struct EstimatorConfig
    {
        bool estimate_bias{true};

        // The one-sigmas the filter is told to expect. These are what it believes
        // about the sensors, not what the sensors are -- getting them deliberately
        // wrong is a useful thing to be able to do from the panel.
        double encoder_std_mm{1.0};
        double accel_std_deg{1.5};
        double gyro_std_dps{2.5};

        // How wrong the model is allowed to be. Everything the plant model does
        // not contain -- wind, a nudge, friction that is not quite viscous --
        // has to arrive through these.
        double process_accel_std{2.0}; // m/s^2
        double process_alpha_std{3.0}; // rad/s^2
        double bias_walk_std_dps{0.5}; // dps per sqrt-second
    };

    struct EstimatorTelemetry
    {
        double innovation_encoder_mm{0.0};
        double innovation_tilt_deg{0.0};
        double innovation_gyro_dps{0.0};

        double sigma_theta_deg{0.0};
        double sigma_omega_dps{0.0};
        double sigma_bias_dps{0.0};
    };

    // Extended Kalman filter over [x, v, theta, omega, gyro bias].
    //
    // Three decisions worth defending:
    //
    // *Prediction runs the plant's own RK4 step*, not a linearisation about the
    // upright, so the filter stays valid through a full swing-up instead of only
    // near the top. The Jacobian is taken by central difference on that same
    // step, which costs eight extra integrations per cycle -- nothing at 200 Hz --
    // and means the filter cannot silently drift out of sync with the model the
    // way a hand-derived linearisation does when the plant changes.
    //
    // *Corrections are applied one scalar sensor at a time.* The innovation
    // covariance is then a scalar, so there is no matrix inverse anywhere, and
    // sensors arriving at different rates need no special case -- you call the
    // ones you have.
    //
    // *The gyro bias is a state.* It is the difference between a robot that holds
    // still and one that creeps, and it is not constant, so there is nothing to
    // calibrate away at boot.
    class Estimator
    {
    public:
        static constexpr auto n = std::size_t{5};

        using Vector = std::array<double, n>;
        using Matrix = std::array<Vector, n>;

        void configure(const EstimatorConfig& config, const PendulumParams& params) noexcept;

        void reset(const State& guess, double bias_guess = 0.0) noexcept;

        void update(const Measurement& z, double commanded_force, double dt) noexcept;

        [[nodiscard]] State state() const noexcept;

        [[nodiscard]] double gyro_bias() const noexcept
        {
            return mean_[4];
        }

        [[nodiscard]] const Matrix& covariance() const noexcept
        {
            return covariance_;
        }

        [[nodiscard]] const EstimatorTelemetry& telemetry() const noexcept
        {
            return telemetry_;
        }

    private:
        void predict(double force, double dt) noexcept;

        void correct(const Vector& h, double residual, double variance) noexcept;

        EstimatorConfig config_{};
        PendulumParams params_{};

        Vector mean_{};
        Matrix covariance_{};
        EstimatorTelemetry telemetry_{};
    };
} // namespace ip
