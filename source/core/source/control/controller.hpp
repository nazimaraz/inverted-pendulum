#pragma once

#include <cstdint>

#include "physics/pendulum.hpp"
#include "control/pid.hpp"

namespace ip
{
    enum class Mode : std::uint8_t
    {
        Off,
        Balance,
        SwingUp,
        SwingDown,
    };

    [[nodiscard]] constexpr const char* to_string(Mode mode) noexcept
    {
        switch (mode)
        {
            case Mode::Off:
                return "Off";
            case Mode::Balance:
                return "PID balance";
            case Mode::SwingUp:
                return "Swing-up + PID";
            case Mode::SwingDown:
                return "Swing-down";
        }
        return "?";
    }

    enum class Phase : std::uint8_t
    {
        Idle,
        Pumping,
        Balancing,
        Damping,
        Parked,
    };

    [[nodiscard]] constexpr const char* to_string(Phase phase) noexcept
    {
        switch (phase)
        {
            case Phase::Idle:
                return "IDLE";
            case Phase::Pumping:
                return "SWINGING UP";
            case Phase::Balancing:
                return "BALANCING";
            case Phase::Damping:
                return "SWINGING DOWN";
            case Phase::Parked:
                return "PARKED";
        }
        return "?";
    }

    struct ControllerConfig
    {
        Mode mode{Mode::SwingUp};

        PidGains angle{.kp = 62.0, .ki = 12.0, .kd = 8.5, .derivative_cutoff_hz = 30.0};

        PidGains position{.kp = 0.105, .ki = 0.012, .kd = 0.190, .derivative_cutoff_hz = 6.0};

        bool hold_position{true};
        double max_lean_deg{7.0};

        double swingup_gain{6.0};
        double swingup_centering{1.6};
        double capture_angle_deg{18.0};
        double capture_rate{2.6};

        double swingdown_gain{3.5};
        double topple_push{4.0};
        double topple_cone_deg{35.0};
        double damp_angle_deg{20.0};

        double damp_ratio{0.65};

        double cart_bandwidth{1.1};

        double end_stop_avoidance{16.0};
        double parked_angle_deg{2.0};
        double parked_rate{0.10};
    };

    class Controller
    {
    public:
        struct Output
        {
            double force{0.0};
            double theta_ref{0.0};
            Phase phase{Phase::Idle};
        };

        void configure(const ControllerConfig& config, const PendulumParams& params) noexcept;
        void reset() noexcept;

        [[nodiscard]] Output update(const State& measured, double x_ref, double dt) noexcept;

        [[nodiscard]] const Pid& angle_pid() const noexcept
        {
            return angle_pid_;
        }

        [[nodiscard]] const Pid& position_pid() const noexcept
        {
            return position_pid_;
        }

        [[nodiscard]] Phase phase() const noexcept
        {
            return phase_;
        }

        [[nodiscard]] bool balancing() const noexcept
        {
            return phase_ == Phase::Balancing;
        }

    private:
        [[nodiscard]] double energy_acceleration(const State& measured, double target_energy, double gain) const noexcept;

        [[nodiscard]] double acceleration_to_force(const State& measured, double acceleration) const noexcept;

        [[nodiscard]] double damping_acceleration(const State& measured) const noexcept;

        [[nodiscard]] double swing_up_force(const State& measured) const noexcept;
        [[nodiscard]] double swing_down_force(const State& measured, double x_ref) noexcept;

        ControllerConfig config_{};
        PendulumParams params_{};
        Pid angle_pid_{};
        Pid position_pid_{};

        bool balancing_{false};
        Phase phase_{Phase::Idle};

        double topple_dir_{0.0};
    };
} // namespace ip
