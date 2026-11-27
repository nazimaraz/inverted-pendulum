// Headless checks for the state estimator.
//
// Three questions, each of which has a number for an answer rather than a
// screenshot: does the filter beat the raw sensor it is built on, does the loop
// survive on sensors a real rig would have, and does the gyro bias converge.
//
// Exits non-zero if any of them regresses, so it doubles as the test suite.

#include <cmath>
#include <cstdio>
#include <numbers>
#include <string_view>
#include <vector>

#include "simulation/simulation.hpp"

namespace
{
    constexpr auto rad_to_deg = 180.0 / std::numbers::pi;
    constexpr auto control_rate = 200.0;
    constexpr auto control_dt = 1.0 / control_rate;

    struct Accumulator
    {
        double sum_squares{0.0};
        double peak{0.0};
        std::size_t count{0};

        void add(double value) noexcept
        {
            sum_squares += value * value;
            peak = std::max(peak, std::abs(value));
            ++count;
        }

        [[nodiscard]] double rms() const noexcept
        {
            return count == 0 ? 0.0 : std::sqrt(sum_squares / static_cast<double>(count));
        }
    };

    struct Run
    {
        bool survived{true};
        Accumulator angle_deg; // truth angle away from upright
        Accumulator force; // actuator effort
        Accumulator estimate_error; // filter minus truth, degrees
        Accumulator tilt_error; // raw accelerometer minus truth, degrees
        double final_bias_error_dps{0.0};
        double drift_m{0.0};
    };

    // One scenario, run to completion. `tip_limit_deg` is what counts as lost.
    Run run(ip::Feedback feedback, ip::Mode mode, ip::Preset preset, double seconds, double tip_limit_deg,
        const ip::SensorConfig& sensors, const ip::EstimatorConfig& filter = {})
    {
        ip::Simulation sim;
        sim.env.control_rate = control_rate;
        sim.sensors = sensors;
        sim.estimation = filter;
        sim.feedback = feedback;
        sim.control.mode = mode;
        sim.reset(preset);

        Run result;
        const auto ticks = static_cast<std::size_t>(seconds * control_rate);
        for (auto i = std::size_t{0}; i < ticks; ++i)
        {
            sim.advance(control_dt);

            const auto theta = ip::wrap_pi(sim.state().theta);
            const auto estimate_error = ip::wrap_pi(sim.estimate().theta - sim.state().theta);
            const auto tilt_error = ip::wrap_pi(sim.measurement().accel_tilt - sim.state().theta);

            result.estimate_error.add(estimate_error * rad_to_deg);
            result.tilt_error.add(tilt_error * rad_to_deg);
            result.force.add(sim.force());

            // Only judge balance once the pole is meant to be up.
            if (mode == ip::Mode::Balance)
            {
                result.angle_deg.add(theta * rad_to_deg);
                if (std::abs(theta) * rad_to_deg > tip_limit_deg)
                {
                    result.survived = false;
                }
            }
        }

        result.final_bias_error_dps = (sim.estimator().gyro_bias() - sim.true_gyro_bias()) * rad_to_deg;
        result.drift_m = sim.state().x;
        return result;
    }

    int failures = 0;

    void check(bool condition, std::string_view what)
    {
        std::printf("  [%s] %.*s\n", condition ? "pass" : "FAIL", static_cast<int>(what.size()), what.data());
        if (!condition)
        {
            ++failures;
        }
    }
} // namespace

int main()
{
    const ip::SensorConfig rig{}; // the shipped defaults: cheap encoder, MPU-6050-class IMU
    ip::SensorConfig quiet = rig; // same rig with the IMU bias removed
    quiet.gyro_bias_dps = 0.0;
    quiet.gyro_bias_walk_dps = 0.0;

    std::printf("Sensor rig: encoder %.1f mm step / %.1f mm noise, accel %.1f deg, gyro %.1f dps + %.1f dps bias\n\n",
        rig.encoder_resolution_mm, rig.encoder_noise_mm, rig.accel_noise_deg, rig.gyro_noise_dps, rig.gyro_bias_dps);

    // ---- 1. Closed loop, 30 s of balancing from a 7 degree lean -------------
    std::printf("Balance from a nudge, 30 s, same rig for all three\n");
    std::printf("  %-14s %-9s %10s %10s %10s\n", "feedback", "upright", "RMS angle", "RMS force", "cart drift");

    const auto truth = run(ip::Feedback::Truth, ip::Mode::Balance, ip::Preset::Nudged, 30.0, 30.0, rig);
    const auto raw = run(ip::Feedback::Raw, ip::Mode::Balance, ip::Preset::Nudged, 30.0, 30.0, rig);
    const auto filtered = run(ip::Feedback::Estimated, ip::Mode::Balance, ip::Preset::Nudged, 30.0, 30.0, rig);

    const auto row = [](std::string_view name, const Run& r) {
        std::printf("  %-14.*s %-9s %7.3f deg %8.3f N %8.3f m\n", static_cast<int>(name.size()), name.data(),
            r.survived ? "yes" : "FELL", r.angle_deg.rms(), r.force.rms(), r.drift_m);
    };
    // Which half of the raw path is fatal: the uncorrected bias, or the fact
    // that accelerometer tilt is wrong whenever the cart is accelerating?
    const auto raw_unbiased = run(ip::Feedback::Raw, ip::Mode::Balance, ip::Preset::Nudged, 30.0, 30.0, quiet);

    row("true state", truth);
    row("raw sensors", raw);
    row("raw, no bias", raw_unbiased);
    row("EKF estimate", filtered);
    std::printf("\n");

    // ---- 2. How well the filter tracks, through a full swing-up ------------
    const auto swing = run(ip::Feedback::Estimated, ip::Mode::SwingUp, ip::Preset::Hanging, 25.0, 0.0, rig);
    std::printf("Swing-up and catch, 25 s, estimate tracking the truth\n");
    std::printf("  raw accelerometer tilt error   RMS %6.3f deg   peak %7.3f deg\n", swing.tilt_error.rms(), swing.tilt_error.peak);
    std::printf("  EKF angle error                RMS %6.3f deg   peak %7.3f deg\n", swing.estimate_error.rms(),
        swing.estimate_error.peak);
    std::printf("\n");

    // ---- 3. Gyro bias observability ---------------------------------------
    const auto biased = run(ip::Feedback::Estimated, ip::Mode::Balance, ip::Preset::Balanced, 20.0, 30.0, rig);
    const auto unbiased = run(ip::Feedback::Estimated, ip::Mode::Balance, ip::Preset::Balanced, 20.0, 30.0, quiet);
    std::printf("Gyro bias, started at zero against a rig that has %.1f dps\n", rig.gyro_bias_dps);
    std::printf("  bias error after 20 s          %6.3f dps\n", biased.final_bias_error_dps);
    std::printf("  angle error with bias          RMS %6.3f deg\n", biased.estimate_error.rms());
    std::printf("  angle error without bias       RMS %6.3f deg\n", unbiased.estimate_error.rms());
    std::printf("\n");

    // ---- 4. What the bias state is actually worth --------------------------
    ip::EstimatorConfig no_bias_state{};
    no_bias_state.estimate_bias = false;
    const auto unaware = run(ip::Feedback::Estimated, ip::Mode::Balance, ip::Preset::Balanced, 20.0, 30.0, rig, no_bias_state);
    std::printf("Same filter with the bias state removed\n");
    std::printf("  angle error                    RMS %6.3f deg  (with the state: %.3f deg)\n", unaware.estimate_error.rms(),
        biased.estimate_error.rms());
    std::printf("  cart drift after 20 s          %6.3f m        (with the state: %.3f m)\n", unaware.drift_m, biased.drift_m);
    std::printf("\n");

    std::printf("Checks\n");
    check(filtered.survived, "EKF feedback keeps the pole up");
    check(truth.survived, "true-state feedback keeps the pole up");
    check(filtered.estimate_error.rms() < swing.tilt_error.rms(), "EKF angle error beats the raw accelerometer it is built on");
    check(swing.estimate_error.rms() < swing.tilt_error.rms(), "same holds through a swing-up");
    check(std::abs(biased.final_bias_error_dps) < 0.5, "gyro bias converges to under 0.5 dps");
    check(std::abs(filtered.drift_m) < 0.25, "EKF feedback holds station to under 25 cm");
    check(filtered.angle_deg.rms() < raw.angle_deg.rms() || !raw.survived, "EKF feedback balances no worse than raw sensors");
    check(unaware.estimate_error.rms() > biased.estimate_error.rms() * 5.0,
        "the bias state is what makes the angle estimate accurate");

    std::printf("\n%s\n", failures == 0 ? "all checks passed" : "FAILURES PRESENT");
    return failures == 0 ? 0 : 1;
}
