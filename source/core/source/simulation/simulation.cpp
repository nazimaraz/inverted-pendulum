#include "simulation/simulation.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ip
{
    namespace
    {
        constexpr auto max_frame_time = 0.10;
        constexpr auto rad_to_deg = 180.0 / std::numbers::pi;

        // The cut-off on the differencing filter behind Feedback::Raw. Fixed on
        // purpose: this path is the baseline, not something to tune.
        constexpr auto raw_velocity_cutoff_hz = 20.0;

        constexpr auto sensor_seed = std::uint32_t{0xC0FFEEu};
    } // namespace

    void Simulation::reset(Preset preset)
    {
        preset_ = preset;
        switch (preset)
        {
            case Preset::Hanging:
                state_ = {.x = 0.0, .v = 0.0, .theta = std::numbers::pi, .omega = 0.0};
                break;
            case Preset::Nudged:
                state_ = {.x = 0.0, .v = 0.0, .theta = 0.12, .omega = 0.0};
                break;
            case Preset::Toppling:
                state_ = {.x = 0.0, .v = 0.0, .theta = 0.02, .omega = 1.5};
                break;
            case Preset::Balanced:

                state_ = {.x = 0.0, .v = 0.0, .theta = 0.0, .omega = 0.0};
                break;
        }

        controller_.reset();
        recorder_.clear();
        force_ = 0.0;
        theta_ref_ = 0.0;
        time_ = 0.0;
        sim_accumulator_ = 0.0;
        control_accumulator_ = 0.0;
        record_accumulator_ = 0.0;
        recorded_angle_ = wrap_pi(state_.theta);

        sensor_rig_.reset(sensors, sensor_seed);
        estimator_.configure(estimation, params);

        // Start the filter the way a robot starts: from one accelerometer reading,
        // assuming it is standing still and that the gyro bias is zero. It is
        // wrong about the bias and it has to work that out on its own.
        measurement_ = sensor_rig_.sample(state_, params, 0.0, 1.0 / std::max(env.control_rate, 1.0));
        estimator_.reset({.x = measurement_.encoder_x, .v = 0.0, .theta = measurement_.accel_tilt, .omega = 0.0}, 0.0);
        estimate_ = estimator_.state();

        raw_velocity_ = 0.0;
        raw_previous_x_ = measurement_.encoder_x;
        raw_primed_ = false;

        measured_ = state_;
    }

    State Simulation::raw_feedback(const Measurement& z, double dt) noexcept
    {
        // What you get by wiring the sensors straight to the controller: tilt from
        // the accelerometer, rate from the gyro with its bias still in it, and cart
        // velocity from differencing the encoder behind a first-order filter.
        //
        // The filter is there to keep this a fair fight. Differencing a 0.5 mm
        // encoder at 200 Hz without one gives 0.1 m/s steps and the comparison
        // becomes a straw man. With it, this path loses on phase lag and on the
        // uncorrected bias rather than on noise alone -- which is the honest
        // failure, and the one that actually bites on hardware.
        if (!raw_primed_)
        {
            raw_previous_x_ = z.encoder_x;
            raw_primed_ = true;
        }

        const auto difference = (z.encoder_x - raw_previous_x_) / dt;
        raw_previous_x_ = z.encoder_x;

        const auto tau = 1.0 / (2.0 * std::numbers::pi * raw_velocity_cutoff_hz);
        const auto alpha = dt / (tau + dt);
        raw_velocity_ += alpha * (difference - raw_velocity_);

        return {.x = z.encoder_x, .v = raw_velocity_, .theta = z.accel_tilt, .omega = z.gyro_rate};
    }

    void Simulation::advance(double real_dt)
    {
        controller_.configure(control, params);
        estimator_.configure(estimation, params);
        sensor_rig_.configure(sensors);

        const auto physics_dt = 1.0 / std::max(env.physics_rate, 1.0);
        const auto control_dt = 1.0 / std::max(env.control_rate, 1.0);

        sim_accumulator_ += std::clamp(real_dt * env.time_scale, 0.0, max_frame_time);

        while (sim_accumulator_ >= physics_dt)
        {
            control_accumulator_ += physics_dt;
            if (control_accumulator_ >= control_dt)
            {
                control_accumulator_ -= control_dt;

                // The sensors see what the plant sees, wind included. The filter
                // is only told what was commanded, so the wind is exactly the kind
                // of unmodelled disturbance it has to absorb through Q -- and it
                // shows up in the innovations while it does.
                const auto applied = std::clamp(force_, -params.max_force, params.max_force) + env.wind_force;
                measurement_ = sensor_rig_.sample(state_, params, applied, control_dt);

                estimator_.update(measurement_, force_, control_dt);
                estimate_ = estimator_.state();

                const auto raw = raw_feedback(measurement_, control_dt);

                switch (feedback)
                {
                    case Feedback::Truth:
                        measured_ = state_;
                        break;
                    case Feedback::Raw:
                        measured_ = raw;
                        break;
                    case Feedback::Estimated:
                        measured_ = estimate_;
                        break;
                }

                const auto out = controller_.update(measured_, x_ref, control_dt);
                force_ = out.force;
                theta_ref_ = out.theta_ref;
            }

            state_ = step(state_, params, force_, physics_dt, env.wind_force);

            record_accumulator_ += physics_dt;
            if (record_accumulator_ >= 1.0 / Recorder::sample_rate)
            {
                record_accumulator_ -= 1.0 / Recorder::sample_rate;

                constexpr auto two_pi = 2.0 * std::numbers::pi;
                constexpr auto limit = std::numbers::pi + 10.0 * std::numbers::pi / 180.0;
                auto angle = wrap_pi(state_.theta);
                angle += two_pi * std::round((recorded_angle_ - angle) / two_pi);
                if (std::abs(angle) > limit)
                {
                    angle -= two_pi * std::copysign(1.0, angle);
                }
                recorded_angle_ = angle;
                recorder_.angle_deg.push(static_cast<float>(angle * rad_to_deg));
                recorder_.angle_ref_deg.push(static_cast<float>(theta_ref_ * rad_to_deg));
                recorder_.position.push(static_cast<float>(state_.x));
                recorder_.position_ref.push(static_cast<float>(x_ref));
                recorder_.force.push(static_cast<float>(force_));

                const auto estimate_error = wrap_pi(estimate_.theta - state_.theta);
                const auto tilt_error = wrap_pi(measurement_.accel_tilt - state_.theta);
                recorder_.estimate_error_deg.push(static_cast<float>(estimate_error * rad_to_deg));
                recorder_.tilt_error_deg.push(static_cast<float>(tilt_error * rad_to_deg));
                recorder_.bias_true_dps.push(static_cast<float>(sensor_rig_.gyro_bias() * rad_to_deg));
                recorder_.bias_estimate_dps.push(static_cast<float>(estimator_.gyro_bias() * rad_to_deg));
            }

            sim_accumulator_ -= physics_dt;
            time_ += physics_dt;
        }
    }
} // namespace ip
