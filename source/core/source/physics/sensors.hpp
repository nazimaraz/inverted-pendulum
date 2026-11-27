#pragma once

#include "physics/pendulum.hpp"

namespace ip
{
    // What a balancing robot actually gets to read. The cart-pole analogues are a
    // wheel encoder for the base and an IMU bolted to the body -- the pole -- for
    // tilt and rate. Nothing here reports cart velocity, and nothing reports a
    // clean angle, which is the entire reason an estimator exists.
    struct Measurement
    {
        double encoder_x{0.0}; // m, quantised to the encoder's resolution
        double accel_tilt{0.0}; // rad, wrapped to (-pi, pi]
        double gyro_rate{0.0}; // rad/s, bias included
    };

    // Tilt as an accelerometer at the pole's centre of mass would infer it: the
    // arctangent of the specific force it feels, resolved in the body frame.
    //
    // With the pole still and the cart coasting this is exactly theta. The moment
    // the cart accelerates -- which is to say, every moment the controller is
    // doing its job -- the same arctangent is wrong, and it is wrong by a term
    // proportional to that acceleration. A balance loop fed raw accelerometer tilt
    // is therefore lied to hardest exactly while it is catching a fall.
    //
    // The truth-side sensor model and the estimator's measurement model both call
    // this, so the two can never drift apart on what the sensor means.
    [[nodiscard]] double accelerometer_tilt(const State& s, const PendulumParams& p, double applied_force) noexcept;
} // namespace ip
