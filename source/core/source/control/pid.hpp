#pragma once

#include <algorithm>
#include <limits>
#include <numbers>

namespace ip
{
    struct PidGains
    {
        double kp{0.0};
        double ki{0.0};
        double kd{0.0};

        double derivative_cutoff_hz{25.0};
    };

    struct PidLimits
    {
        double min{-std::numeric_limits<double>::infinity()};
        double max{std::numeric_limits<double>::infinity()};
    };

    struct PidTelemetry
    {
        double error{0.0};
        double p{0.0};
        double i{0.0};
        double d{0.0};
        double unsaturated{0.0};
        double output{0.0};
        bool saturated{false};
    };

    class Pid
    {
    public:
        Pid() = default;

        explicit Pid(PidGains gains, PidLimits limits = {}) noexcept
            : gains_{gains}
            , limits_{limits}
        {}

        void set_gains(const PidGains& gains) noexcept
        {
            gains_ = gains;
        }

        void set_limits(const PidLimits& limits) noexcept
        {
            limits_ = limits;
        }

        [[nodiscard]] const PidGains& gains() const noexcept
        {
            return gains_;
        }

        [[nodiscard]] const PidTelemetry& telemetry() const noexcept
        {
            return telemetry_;
        }

        [[nodiscard]] double integral() const noexcept
        {
            return integral_;
        }

        void reset() noexcept
        {
            integral_ = 0.0;
            derivative_ = 0.0;
            has_previous_ = false;
            previous_measurement_ = 0.0;
            telemetry_ = {};
        }

        double update(double setpoint, double measurement, double dt) noexcept
        {
            if (dt <= 0.0)
            {
                return telemetry_.output;
            }

            const auto error = setpoint - measurement;
            const auto p_term = gains_.kp * error;

            if (has_previous_)
            {
                const auto raw_rate = (measurement - previous_measurement_) / dt;
                const auto tau = 1.0 / (2.0 * std::numbers::pi * std::max(gains_.derivative_cutoff_hz, 1e-3));
                const auto alpha = dt / (tau + dt);
                derivative_ += alpha * (raw_rate - derivative_);
            }
            previous_measurement_ = measurement;
            has_previous_ = true;

            const auto d_term = -gains_.kd * derivative_;

            const auto candidate = std::clamp(integral_ + gains_.ki * error * dt, limits_.min, limits_.max);
            const auto unsaturated = p_term + candidate + d_term;
            const auto pushing_into_stop = (unsaturated > limits_.max && error > 0.0) || (unsaturated < limits_.min && error < 0.0);
            if (!pushing_into_stop)
            {
                integral_ = candidate;
            }

            const auto committed = p_term + integral_ + d_term;
            const auto output = std::clamp(committed, limits_.min, limits_.max);

            telemetry_ = {
                .error = error,
                .p = p_term,
                .i = integral_,
                .d = d_term,
                .unsaturated = committed,
                .output = output,
                .saturated = committed != output
            };
            return output;
        }

    private:
        PidGains gains_{};
        PidLimits limits_{};

        double integral_{0.0};
        double derivative_{0.0};
        double previous_measurement_{0.0};
        bool has_previous_{false};

        PidTelemetry telemetry_{};
    };
} // namespace ip
