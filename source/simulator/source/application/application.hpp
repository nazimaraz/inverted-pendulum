#pragma once

#include <array>
#include <cstddef>

#include "simulation/simulation.hpp"

namespace ip
{
    class Application
    {
    public:
        Application();
        ~Application();

        Application(const Application&) = delete;
        Application& operator=(const Application&) = delete;

        void run();

    private:
        void handle_input();
        void draw_scene() const;
        void draw_panel();
        void draw_scope_strip() const;

        void push_trail();
        void restore_defaults();

        Simulation sim_{};

        const PendulumParams default_params_{};
        const ControllerConfig default_control_{};
        const Environment default_env_{};
        const SensorConfig default_sensors_{};
        const EstimatorConfig default_estimation_{};

        bool paused_{false};
        bool step_once_{false};
        bool show_trail_{true};
        bool show_force_{true};
        bool show_angle_gauge_{true};

        static constexpr auto trail_depth = std::size_t{140};
        std::array<Point, trail_depth> trail_{};
        std::size_t trail_head_{0};
        std::size_t trail_count_{0};

        float ui_scale_{1.0f};
    };
} // namespace ip
