#pragma once

#include <cstdint>
#include <random>

#include "control/controller.hpp"
#include "control/estimator.hpp"
#include "physics/pendulum.hpp"
#include "physics/sensors.hpp"
#include "simulation/scope.hpp"
#include "simulation/sensor_suite.hpp"

namespace ip
{
    enum class Preset : std::uint8_t
    {
        Hanging,
        Nudged,
        Toppling,
        Balanced,
    };

    [[nodiscard]] constexpr const char* to_string(Preset preset) noexcept
    {
        switch (preset)
        {
            case Preset::Hanging:
                return "Hanging";
            case Preset::Nudged:
                return "Nudged upright";
            case Preset::Toppling:
                return "Toppling";
            case Preset::Balanced:
                return "Balanced";
        }
        return "?";
    }

    // What the controller is allowed to see. The whole point of the estimator is
    // that only one of these three is available on hardware.
    enum class Feedback : std::uint8_t
    {
        Truth, // every state, exactly: the thing simulators hand you for free
        Raw, // the sensors wired straight through
        Estimated, // the sensors through the filter
    };

    [[nodiscard]] constexpr const char* to_string(Feedback feedback) noexcept
    {
        switch (feedback)
        {
            case Feedback::Truth:
                return "True state";
            case Feedback::Raw:
                return "Raw sensors";
            case Feedback::Estimated:
                return "EKF estimate";
        }
        return "?";
    }

    struct Environment
    {
        double physics_rate{2000.0};
        double control_rate{200.0};
        double time_scale{1.0};

        double wind_force{0.0};
    };

    class Simulation
    {
    public:
        Simulation()
        {
            reset(Preset::Hanging);
        }

        void advance(double real_dt);

        void reset(Preset preset);

        void reset()
        {
            reset(preset_);
        }

        void apply_impulse(double delta_omega) noexcept
        {
            state_.omega += delta_omega;
        }

        [[nodiscard]] const State& state() const noexcept
        {
            return state_;
        }

        // What the controller was handed on the last control tick.
        [[nodiscard]] const State& measured() const noexcept
        {
            return measured_;
        }

        [[nodiscard]] const Measurement& measurement() const noexcept
        {
            return measurement_;
        }

        [[nodiscard]] const State& estimate() const noexcept
        {
            return estimate_;
        }

        [[nodiscard]] const Estimator& estimator() const noexcept
        {
            return estimator_;
        }

        // The gyro bias the rig actually has, for comparison with the estimate.
        [[nodiscard]] double true_gyro_bias() const noexcept
        {
            return sensor_rig_.gyro_bias();
        }

        [[nodiscard]] const Controller& controller() const noexcept
        {
            return controller_;
        }

        [[nodiscard]] double force() const noexcept
        {
            return force_;
        }

        [[nodiscard]] double theta_ref() const noexcept
        {
            return theta_ref_;
        }

        [[nodiscard]] double time() const noexcept
        {
            return time_;
        }

        [[nodiscard]] Preset preset() const noexcept
        {
            return preset_;
        }

        [[nodiscard]] bool balancing() const noexcept
        {
            return controller_.balancing();
        }

        [[nodiscard]] Phase phase() const noexcept
        {
            return controller_.phase();
        }

        [[nodiscard]] const Recorder& recorder() const noexcept
        {
            return recorder_;
        }

        PendulumParams params{};
        ControllerConfig control{};
        Environment env{};
        SensorConfig sensors{};
        EstimatorConfig estimation{};
        Feedback feedback{Feedback::Estimated};
        double x_ref{0.0};

    private:
        [[nodiscard]] State raw_feedback(const Measurement& z, double dt) noexcept;

        State state_{};
        State measured_{};
        State estimate_{};
        Measurement measurement_{};

        Controller controller_{};
        SensorSuite sensor_rig_{};
        Estimator estimator_{};

        Recorder recorder_{};

        double force_{0.0};
        double theta_ref_{0.0};
        double time_{0.0};
        double sim_accumulator_{0.0};
        double control_accumulator_{0.0};
        double record_accumulator_{0.0};

        double recorded_angle_{0.0};

        // State of the differencing filter behind Feedback::Raw.
        double raw_velocity_{0.0};
        double raw_previous_x_{0.0};
        bool raw_primed_{false};

        Preset preset_{Preset::Hanging};
    };
} // namespace ip
