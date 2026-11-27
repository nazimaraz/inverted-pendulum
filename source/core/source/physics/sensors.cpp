#include "physics/sensors.hpp"

#include <cmath>

namespace ip
{
    double accelerometer_tilt(const State& s, const PendulumParams& p, double applied_force) noexcept
    {
        const auto l = p.com_distance();
        const auto sin_t = std::sin(s.theta);
        const auto cos_t = std::cos(s.theta);

        // The IMU sits at the centre of mass, so its acceleration is the cart's
        // plus the rotation of the arm carrying it: a tangential term from the
        // angular acceleration and a centripetal term from the rate.
        const auto d = derivative(s, p, applied_force);
        const auto cart_accel = d.v;
        const auto angular_accel = d.omega;
        const auto centripetal = s.omega * s.omega;

        const auto imu_ax = cart_accel + l * (angular_accel * cos_t - centripetal * sin_t);
        const auto imu_ay = l * (-angular_accel * sin_t - centripetal * cos_t);

        // An accelerometer measures specific force: acceleration minus gravity,
        // with gravity pointing down.
        const auto fx = imu_ax;
        const auto fy = imu_ay + p.gravity;

        // Resolve into the body frame. "Up" runs along the pole, "right" is
        // perpendicular to it.
        const auto along = fx * sin_t + fy * cos_t;
        const auto across = fx * cos_t - fy * sin_t;

        return std::atan2(-across, along);
    }
} // namespace ip
