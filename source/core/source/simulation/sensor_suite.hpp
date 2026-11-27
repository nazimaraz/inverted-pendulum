#pragma once

#include <cstdint>
#include <random>

#include "physics/pendulum.hpp"
#include "physics/sensors.hpp"

namespace ip
{
    // Defaults are deliberately in the range of cheap parts rather than good
    // ones: a 0.5 mm encoder step, an MPU-6050-class gyro with a couple of
    // degrees per second of bias that will not sit still.
    struct SensorConfig
    {
        double encoder_resolution_mm{0.5};
        double encoder_noise_mm{0.3};

        double accel_noise_deg{0.8};

        double gyro_noise_dps{2.0};
        double gyro_bias_dps{2.5};
        double gyro_bias_walk_dps{0.3}; // dps per sqrt-second of random walk
    };

    class SensorSuite
    {
    public:
        void reset(const SensorConfig& config, std::uint32_t seed) noexcept;

        // Retune the rig mid-run without disturbing the bias it has walked to or
        // the noise sequence. Moving the nominal bias is taken as a request to
        // re-seat it, which is what the slider is for.
        void configure(const SensorConfig& config) noexcept;

        [[nodiscard]] Measurement sample(const State& truth, const PendulumParams& params, double applied_force, double dt);

        // The bias the gyro actually has right now, for comparison against what
        // the estimator believes. Not available to any controller.
        [[nodiscard]] double gyro_bias() const noexcept
        {
            return bias_;
        }

    private:
        SensorConfig config_{};
        double bias_{0.0};

        std::mt19937 rng_{0xC0FFEEu};
        std::normal_distribution<double> gaussian_{0.0, 1.0};
    };
} // namespace ip
