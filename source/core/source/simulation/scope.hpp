#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace ip
{
    template <std::size_t Capacity>
    class Scope
    {
    public:
        static constexpr auto capacity_v = Capacity;

        void push(float value) noexcept
        {
            samples_[head_] = value;
            head_ = (head_ + 1) % Capacity;
            filled_ = std::min(filled_ + 1, Capacity);
        }

        void clear() noexcept
        {
            samples_.fill(0.0f);
            head_ = 0;
            filled_ = 0;
        }

        template <typename Self>
        [[nodiscard]] auto* data(this Self&& self) noexcept
        {
            return std::forward<Self>(self).samples_.data();
        }

        [[nodiscard]] static constexpr int capacity() noexcept
        {
            return static_cast<int>(Capacity);
        }

        [[nodiscard]] int offset() const noexcept
        {
            return static_cast<int>(head_);
        }

        [[nodiscard]] bool empty() const noexcept
        {
            return filled_ == 0;
        }

        [[nodiscard]] float latest() const noexcept
        {
            return filled_ == 0 ? 0.0f : samples_[(head_ + Capacity - 1) % Capacity];
        }

        [[nodiscard]] float symmetric_range(float floor) const noexcept
        {
            auto peak = floor;
            for (auto i = std::size_t{0}; i < filled_; ++i)
            {
                peak = std::max(peak, std::abs(samples_[i]));
            }
            return peak * 1.15f;
        }

    private:
        std::array<float, Capacity> samples_{};
        std::size_t head_{0};
        std::size_t filled_{0};
    };

    struct Recorder
    {
        static constexpr auto depth = std::size_t{2048};
        static constexpr auto sample_rate = 200.0;

        Scope<depth> angle_deg;
        Scope<depth> angle_ref_deg;
        Scope<depth> position;
        Scope<depth> position_ref;
        Scope<depth> force;

        // Estimation error rather than the estimate itself: the estimate sits on
        // top of the truth at this scale, and the interesting quantity is the gap.
        // Both are wrapped differences, so neither needs the unwrapping the plotted
        // angle does.
        Scope<depth> estimate_error_deg;
        Scope<depth> tilt_error_deg;
        Scope<depth> bias_true_dps;
        Scope<depth> bias_estimate_dps;

        void clear() noexcept
        {
            angle_deg.clear();
            angle_ref_deg.clear();
            position.clear();
            position_ref.clear();
            force.clear();
            estimate_error_deg.clear();
            tilt_error_deg.clear();
            bias_true_dps.clear();
            bias_estimate_dps.clear();
        }

        [[nodiscard]] static constexpr double window_seconds() noexcept
        {
            return static_cast<double>(depth) / sample_rate;
        }
    };
} // namespace ip
