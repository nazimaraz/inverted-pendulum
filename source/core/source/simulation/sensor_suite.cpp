#include "simulation/sensor_suite.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ip
{
    namespace
    {
        constexpr auto deg = std::numbers::pi / 180.0;
    }

    void SensorSuite::reset(const SensorConfig& config, std::uint32_t seed) noexcept
    {
        config_ = config;
        bias_ = config.gyro_bias_dps * deg;
        rng_.seed(seed);
        gaussian_.reset();
    }

    void SensorSuite::configure(const SensorConfig& config) noexcept
    {
        if (config.gyro_bias_dps != config_.gyro_bias_dps)
        {
            bias_ = config.gyro_bias_dps * deg;
        }
        config_ = config;
    }

    Measurement SensorSuite::sample(const State& truth, const PendulumParams& params, double applied_force, double dt)
    {
        // The bias is not a constant. Calibrating it once at boot and subtracting
        // the number for ever is the standard mistake; it wanders, and a wandering
        // rate error integrates into an angle error that nothing else corrects.
        if (config_.gyro_bias_walk_dps > 0.0)
        {
            bias_ += gaussian_(rng_) * config_.gyro_bias_walk_dps * deg * std::sqrt(std::max(dt, 0.0));
        }

        auto encoder = truth.x;
        if (config_.encoder_noise_mm > 0.0)
        {
            encoder += gaussian_(rng_) * config_.encoder_noise_mm * 1e-3;
        }
        if (config_.encoder_resolution_mm > 0.0)
        {
            const auto quantum = config_.encoder_resolution_mm * 1e-3;
            encoder = std::round(encoder / quantum) * quantum;
        }

        auto tilt = accelerometer_tilt(truth, params, applied_force);
        if (config_.accel_noise_deg > 0.0)
        {
            tilt += gaussian_(rng_) * config_.accel_noise_deg * deg;
        }

        auto rate = truth.omega + bias_;
        if (config_.gyro_noise_dps > 0.0)
        {
            rate += gaussian_(rng_) * config_.gyro_noise_dps * deg;
        }

        return {.encoder_x = encoder, .accel_tilt = wrap_pi(tilt), .gyro_rate = rate};
    }
} // namespace ip
