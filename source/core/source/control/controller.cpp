#include "control/controller.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ip
{
    namespace
    {
        constexpr double deg_to_rad(const double deg) noexcept
        {
            return deg * std::numbers::pi / 180.;
        }

        constexpr double sign_nonzero(const double v) noexcept
        {
            return v < 0. ? -1. : 1.;
        }
    } // namespace

    void Controller::configure(const ControllerConfig& config, const PendulumParams& params) noexcept
    {
        const auto mode_changed = config.mode != config_.mode;

        config_ = config;
        params_ = params;

        if (mode_changed)
        {
            reset();
        }

        angle_pid_.set_gains(config_.angle);
        angle_pid_.set_limits({.min = -params_.max_force, .max = params_.max_force});

        const auto lean_limit = deg_to_rad(config_.max_lean_deg);
        position_pid_.set_gains(config_.position);
        position_pid_.set_limits({.min = -lean_limit, .max = lean_limit});
    }

    void Controller::reset() noexcept
    {
        angle_pid_.reset();
        position_pid_.reset();
        balancing_ = false;
        phase_ = Phase::Idle;
        topple_dir_ = 0.0;
    }

    double Controller::energy_acceleration(const State& measured, const double target_energy, const double gain) const noexcept
    {
        const auto error = pole_energy(measured, params_) - target_energy;
        return gain * error * sign_nonzero(measured.omega * std::cos(measured.theta));
    }

    double Controller::acceleration_to_force(const State& measured, const double acceleration) const noexcept
    {
        const auto m = params_.pole_mass;
        const auto l = params_.com_distance();
        const auto ml = m * l;
        const auto sin_t = std::sin(measured.theta);
        const auto cos_t = std::cos(measured.theta);
        const auto pivot_inertia = params_.pivot_inertia();
        const auto det = (params_.cart_mass + m) * pivot_inertia - ml * cos_t * ml * cos_t;
        const auto force =
            (det / pivot_inertia) * acceleration +
            (ml * cos_t / pivot_inertia) * (m * params_.gravity * l * sin_t - params_.pivot_damping * measured.omega) -
            ml * sin_t * measured.omega * measured.omega + params_.cart_damping * measured.v;
        return std::clamp(force, -params_.max_force, params_.max_force);
    }

    double Controller::swing_up_force(const State& measured) const noexcept
    {
        const auto pump = energy_acceleration(measured, 0.0, config_.swingup_gain);

        const auto approach_gate = 0.5 * (1.0 - std::cos(measured.theta));
        const auto centering = -config_.swingup_centering * approach_gate * (2.0 * measured.x + 1.2 * measured.v);

        return acceleration_to_force(measured, pump + centering);
    }

    double Controller::damping_acceleration(const State& measured) const noexcept
    {
        const auto m = params_.pole_mass;
        const auto l = params_.com_distance();
        const auto pivot_inertia = params_.pivot_inertia();
        const auto natural = std::sqrt(m * params_.gravity * l / pivot_inertia);

        const auto k = (2.0 * config_.damp_ratio * natural * pivot_inertia - params_.pivot_damping) / (m * l);
        return -k * measured.omega;
    }

    double Controller::swing_down_force(const State& measured, const double x_ref) noexcept
    {
        const auto from_bottom = std::numbers::pi - std::abs(wrap_pi(measured.theta));
        const auto near_upright = from_bottom > std::numbers::pi - deg_to_rad(config_.topple_cone_deg);
        auto brake = 0.;
        if (near_upright)
        {
            if (topple_dir_ == 0.)
            {
                topple_dir_ = sign_nonzero(x_ref - measured.x);
            }

            brake = config_.topple_push * topple_dir_;
        }
        else if (from_bottom < deg_to_rad(config_.damp_angle_deg))
        {
            topple_dir_ = 0.;
            brake = damping_acceleration(measured);
        }
        else
        {
            topple_dir_ = 0.;
            brake = energy_acceleration(measured, params_.hanging_energy(), config_.swingdown_gain);
        }

        const auto w = config_.cart_bandwidth;
        const auto centering = -(w * w * (measured.x - x_ref) + 2.0 * w * measured.v);
        constexpr auto onset = 0.6;
        const auto reach = std::abs(measured.x) / params_.track_half_length;
        auto barrier = 0.;
        if (reach > onset)
        {
            const auto side = sign_nonzero(measured.x);
            const auto depth = (reach - onset) / (1.0 - onset);
            const auto outward = std::max(measured.v * side, 0.0);
            barrier = -side * config_.end_stop_avoidance * depth * (depth + outward);
        }

        return acceleration_to_force(measured, brake + centering + barrier);
    }

    Controller::Output Controller::update(const State& measured, double x_ref, double dt) noexcept
    {
        if (config_.mode == Mode::Off)
        {
            reset();
            return {};
        }

        const auto theta = wrap_pi(measured.theta);

        if (config_.mode == Mode::SwingDown)
        {
            const auto hanging = std::numbers::pi - std::abs(theta) < deg_to_rad(config_.parked_angle_deg);
            const auto still = std::abs(measured.omega) < config_.parked_rate;

            balancing_ = false;
            phase_ = (hanging && still) ? Phase::Parked : Phase::Damping;
            return {.force = swing_down_force(measured, x_ref), .theta_ref = 0.0, .phase = phase_};
        }

        const auto capture = deg_to_rad(config_.capture_angle_deg);

        if (config_.mode == Mode::SwingUp)
        {
            if (!balancing_)
            {
                const auto inside_cone = std::abs(theta) < capture;
                const auto slow_enough = std::abs(measured.omega) < config_.capture_rate;
                if (inside_cone && slow_enough)
                {
                    angle_pid_.reset();
                    position_pid_.reset();
                    balancing_ = true;
                }
                else
                {
                    phase_ = Phase::Pumping;
                    return {.force = swing_up_force(measured), .theta_ref = 0.0, .phase = phase_};
                }
            }
            else if (std::abs(theta) > 2.5 * capture)
            {
                balancing_ = false;
                phase_ = Phase::Pumping;
                return {.force = swing_up_force(measured), .theta_ref = 0.0, .phase = phase_};
            }
        }
        else
        {
            balancing_ = true;
        }

        auto theta_ref = 0.0;
        if (config_.hold_position)
        {
            theta_ref = position_pid_.update(x_ref, measured.x, dt);
        }

        const auto force = -angle_pid_.update(theta_ref, theta, dt);

        phase_ = Phase::Balancing;
        return {.force = std::clamp(force, -params_.max_force, params_.max_force), .theta_ref = theta_ref, .phase = phase_};
    }
} // namespace ip
