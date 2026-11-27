#include "application/application.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include <string_view>
#include <utility>

#include "imgui.h"
#include "raylib.h"
#include "rlImGui.h"

namespace ip
{
    namespace
    {
        constexpr auto bg_top = Color{13, 16, 22, 255};
        constexpr auto bg_bottom = Color{25, 30, 40, 255};
        constexpr auto rail_col = Color{47, 55, 71, 255};
        constexpr auto grid_col = Color{38, 45, 58, 255};
        constexpr auto tick_col = Color{92, 104, 126, 255};
        constexpr auto text_dim = Color{132, 145, 168, 255};
        constexpr auto text_bright = Color{226, 232, 240, 255};
        constexpr auto cart_body = Color{62, 92, 214, 255};
        constexpr auto cart_top = Color{104, 138, 255, 255};
        constexpr auto wheel_col = Color{28, 33, 44, 255};
        constexpr auto pole_col = Color{226, 232, 240, 255};
        constexpr auto pole_edge = Color{148, 163, 184, 255};
        constexpr auto bob_balanced = Color{74, 222, 128, 255};
        constexpr auto bob_swinging = Color{251, 176, 64, 255};
        constexpr auto bob_idle = Color{148, 163, 184, 255};
        constexpr auto bob_damping = Color{96, 165, 250, 255};
        constexpr auto bob_parked = Color{129, 140, 248, 255};
        constexpr auto target_col = Color{74, 222, 128, 255};
        constexpr auto force_col = Color{250, 204, 21, 255};
        constexpr auto force_sat = Color{248, 113, 113, 255};

        constexpr auto cart_width = 0.36;
        constexpr auto cart_height = 0.17;
        constexpr auto wheel_radius = 0.035;
        constexpr auto rail_y = -(cart_height + wheel_radius);

        constexpr double rad_to_deg(const double r)
        {
            return r * 180.0 / std::numbers::pi;
        }

        constexpr auto hud_font = 20.0f;
        constexpr auto tick_font = 20.0f;

        Color phase_colour(const Phase phase)
        {
            switch (phase)
            {
                using enum Phase;
                case Idle:
                    return bob_idle;
                case Pumping:
                    return bob_swinging;
                case Balancing:
                    return bob_balanced;
                case Damping:
                    return bob_damping;
                case Parked:
                    return bob_parked;
            }
            return bob_idle;
        }

        Color with_alpha(Color c, const float alpha)
        {
            c.a = static_cast<unsigned char>(std::clamp(alpha, 0.0f, 1.0f) * 255.0f);
            return c;
        }

        constexpr auto panel_width = 430.0f;
        constexpr auto strip_height = 196.0f;

        Rectangle scene_rect(const float ui_scale)
        {
            return {
                0.0f, 0.0f, static_cast<float>(GetScreenWidth()) - panel_width * ui_scale,
                static_cast<float>(GetScreenHeight()) - strip_height * ui_scale
            };
        }

        struct View
        {
            Rectangle area{};
            float ppm{160.0f};
            Vector2 origin{};

            [[nodiscard]] Vector2 to_screen(const double x, const double y) const
            {
                return {origin.x + static_cast<float>(x) * ppm, origin.y - static_cast<float>(y) * ppm};
            }

            [[nodiscard]] float px(const double metres) const
            {
                return static_cast<float>(metres * ppm);
            }
        };

        View make_view(const Rectangle area, const PendulumParams& p)
        {
            auto v = View{.area = area};
            const auto world_width = 2.0 * p.track_half_length + cart_width + 0.4;
            const auto world_height = 2.0 * p.pole_length + 0.5;
            v.ppm = static_cast<float>(std::min(area.width / world_width, area.height / world_height));
            v.origin = {area.x + area.width * 0.5f, area.y + area.height * 0.54f};
            return v;
        }

        void draw_arc(const Vector2 centre, const float radius, const double from, const double to, const float thickness,
            const Color color)
        {
            constexpr auto segments = 48;
            auto previous = Vector2{};
            for (auto i = 0; i <= segments; ++i)
            {
                const auto t = from + (to - from) * (static_cast<double>(i) / segments);
                const auto point = Vector2{
                    centre.x + radius * static_cast<float>(std::sin(t)), centre.y - radius * static_cast<float>(std::cos(t))
                };
                if (i > 0)
                {
                    DrawLineEx(previous, point, thickness, color);
                }

                previous = point;
            }
        }

        void draw_dashed_vertical(const float x, const float y0, const float y1, const float dash, const float thickness,
            const Color color)
        {
            for (auto y = y0; y < y1; y += dash * 2.f)
            {
                DrawLineEx({x, y}, {x, std::min(y + dash, y1)}, thickness, color);
            }
        }

        void draw_text(const std::string_view text, const Vector2 pos, const float size, const Color color)
        {
            const auto owned = std::string{text};
            DrawTextEx(GetFontDefault(), owned.c_str(), pos, size, size * 0.1f, color);
        }

        float text_width(const std::string_view text, const float size)
        {
            const auto owned = std::string{text};
            return MeasureTextEx(GetFontDefault(), owned.c_str(), size, size * 0.1f).x;
        }

        bool slider(const char* const label, double* const value, const double lo, const double hi, const char* const fmt = "%.3f",
            const ImGuiSliderFlags flags = 0)
        {
            return ImGui::SliderScalar(label, ImGuiDataType_Double, value, &lo, &hi, fmt, flags | ImGuiSliderFlags_AlwaysClamp);
        }

        void help(const char* text)
        {
            ImGui::SameLine();
            ImGui::TextDisabled("(?)");
            if (ImGui::BeginItemTooltip())
            {
                ImGui::PushTextWrapPos(ImGui::GetFontSize() * 26.0f);
                ImGui::TextUnformatted(text);
                ImGui::PopTextWrapPos();
                ImGui::EndTooltip();
            }
        }

        void gain_block(const char* const id, PidGains& gains, const double kp_max, const double ki_max, const double kd_max)
        {
            ImGui::PushID(id);
            slider("Kp", &gains.kp, 0.0, kp_max, "%.4g");
            slider("Ki", &gains.ki, 0.0, ki_max, "%.4g");
            slider("Kd", &gains.kd, 0.0, kd_max, "%.4g");
            slider("D filter", &gains.derivative_cutoff_hz, 1.0, 100.0, "%.1f Hz");
            help("Cut-off of the low-pass on the derivative term. Lower it when the "
                 "angle sensor is noisy; too low and the derivative lags enough to "
                 "destabilise the loop.");
            ImGui::PopID();
        }

        void plot(const char* const label, const Scope<Recorder::depth>& scope, const float floor, const char* const unit,
            const ImVec2 size)
        {
            const auto range = scope.symmetric_range(floor);
            const auto overlay = std::format("{}  {:+.3f} {}", label, scope.latest(), unit);
            ImGui::PlotLines(std::format("##{}", label).c_str(), scope.data(), Scope<Recorder::depth>::capacity(), scope.offset(),
                overlay.c_str(), -range, range, size);
        }
    } // namespace

    Application::Application()
    {
        SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT | FLAG_WINDOW_HIGHDPI | FLAG_VSYNC_HINT);
        InitWindow(1500, 920, "Inverted Pendulum -- cascaded PID");
        SetTargetFPS(120);
        SetExitKey(KEY_NULL);

#ifdef __APPLE__
        ui_scale_ = 1.0f;
#else
        ui_scale_ = std::max(1.0f, GetWindowScaleDPI().x);
#endif

        rlImGuiSetup(true);

        ImGui::GetIO().IniFilename = nullptr;

        auto& style = ImGui::GetStyle();
        style.WindowRounding = 8.0f;
        style.FrameRounding = 5.0f;
        style.GrabRounding = 5.0f;
        style.ScrollbarRounding = 6.0f;
        style.WindowPadding = ImVec2(14.0f, 12.0f);
        style.FramePadding = ImVec2(8.0f, 4.0f);
        style.ItemSpacing = ImVec2(8.0f, 7.0f);
        style.SeparatorTextBorderSize = 1.0f;
        style.Colors[ImGuiCol_WindowBg] = ImVec4(0.07f, 0.08f, 0.11f, 0.97f);
        style.Colors[ImGuiCol_FrameBg] = ImVec4(0.15f, 0.17f, 0.22f, 1.0f);
        style.Colors[ImGuiCol_Header] = ImVec4(0.18f, 0.22f, 0.32f, 1.0f);
        style.Colors[ImGuiCol_SliderGrab] = ImVec4(0.35f, 0.50f, 0.92f, 1.0f);
        style.Colors[ImGuiCol_CheckMark] = ImVec4(0.45f, 0.78f, 0.55f, 1.0f);
        style.ScaleAllSizes(ui_scale_);
        ImGui::GetStyle().FontScaleMain = ui_scale_;

        sim_.reset(Preset::Hanging);
    }

    Application::~Application()
    {
        rlImGuiShutdown();
        CloseWindow();
    }

    void Application::run()
    {
        while (!WindowShouldClose())
        {
            handle_input();

            if (!paused_ || step_once_)
            {
                sim_.advance(step_once_ ? 1.0 / 60.0 : GetFrameTime());
                push_trail();
                step_once_ = false;
            }

            BeginDrawing();
            draw_scene();
            rlImGuiBegin();
            draw_panel();
            draw_scope_strip();
            rlImGuiEnd();
            EndDrawing();
        }
    }

    void Application::push_trail()
    {
        trail_[trail_head_] = tip_position(sim_.state(), sim_.params);
        trail_head_ = (trail_head_ + 1) % trail_depth;
        trail_count_ = std::min(trail_count_ + 1, trail_depth);
    }

    void Application::restore_defaults()
    {
        sim_.params = default_params_;
        sim_.control = default_control_;
        sim_.env = default_env_;
        sim_.sensors = default_sensors_;
        sim_.estimation = default_estimation_;
        sim_.feedback = Feedback::Estimated;
    }

    void Application::handle_input()
    {
        const auto& io = ImGui::GetIO();

        if (!io.WantCaptureKeyboard)
        {
            if (IsKeyPressed(KEY_SPACE))
                paused_ = !paused_;
            if (IsKeyPressed(KEY_PERIOD))
                step_once_ = true;
            if (IsKeyPressed(KEY_R))
            {
                sim_.reset();
                trail_count_ = 0;
                trail_head_ = 0;
            }
            if (IsKeyPressed(KEY_ONE))
                sim_.control.mode = Mode::Off;
            if (IsKeyPressed(KEY_TWO))
                sim_.control.mode = Mode::Balance;
            if (IsKeyPressed(KEY_THREE))
                sim_.control.mode = Mode::SwingUp;
            if (IsKeyPressed(KEY_FOUR))
                sim_.control.mode = Mode::SwingDown;
            if (IsKeyPressed(KEY_F))
            {
                // Cycle what the controller is fed. Worth doing while it is
                // balancing: raw sensors drop it within a second or two.
                sim_.feedback = static_cast<Feedback>((std::to_underlying(sim_.feedback) + 1) % 3);
            }
            if (IsKeyPressed(KEY_LEFT))
                sim_.apply_impulse(-1.5);
            if (IsKeyPressed(KEY_RIGHT))
                sim_.apply_impulse(1.5);
        }

        if (!io.WantCaptureMouse && IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
        {
            const auto area = scene_rect(ui_scale_);
            const auto mouse = GetMousePosition();
            if (CheckCollisionPointRec(mouse, area))
            {
                const auto view = make_view(area, sim_.params);
                const auto world_x = static_cast<double>((mouse.x - view.origin.x) / view.ppm);
                sim_.x_ref = std::clamp(world_x, -sim_.params.track_half_length + 0.3, sim_.params.track_half_length - 0.3);
            }
        }
    }

    void Application::draw_scene() const
    {
        const auto area = scene_rect(ui_scale_);

        DrawRectangleGradientV(0, 0, GetScreenWidth(), GetScreenHeight(), bg_top, bg_bottom);

        const auto& p = sim_.params;
        const auto& s = sim_.state();
        const auto view = make_view(area, p);

        const auto rail_screen_y = view.to_screen(0.0, rail_y).y;

        DrawLineEx({area.x, rail_screen_y}, {area.x + area.width, rail_screen_y}, 1.0f, grid_col);

        const auto rail_left = view.to_screen(-p.track_half_length, rail_y);
        const auto rail_right = view.to_screen(p.track_half_length, rail_y);
        DrawLineEx(rail_left, rail_right, std::max(4.0f, view.px(0.025)), rail_col);

        for (const auto side : {-1.0, 1.0})
        {
            const auto top = view.to_screen(side * p.track_half_length, rail_y + 0.14);
            const auto bottom = view.to_screen(side * p.track_half_length, rail_y - 0.05);
            DrawLineEx(top, bottom, std::max(3.0f, view.px(0.02)), tick_col);
        }

        const auto ticks = static_cast<int>(p.track_half_length / 0.5);
        for (auto i = -ticks; i <= ticks; ++i)
        {
            const auto wx = i * 0.5;
            const auto major = (i % 2 == 0);
            const auto top = view.to_screen(wx, rail_y - 0.02);
            const auto bottom = view.to_screen(wx, rail_y - (major ? 0.09 : 0.05));
            DrawLineEx(top, bottom, major ? 2.0f : 1.0f, major ? tick_col : grid_col);
            if (major && i != 0)
            {
                const auto label = std::format("{:g} m", wx);
                draw_text(label, {bottom.x - text_width(label, tick_font) * 0.5f, bottom.y + 6.0f}, tick_font, text_dim);
            }
        }

        const auto shows_cart_target =
            sim_.control.mode == Mode::SwingDown || (sim_.control.hold_position && sim_.control.mode != Mode::Off);
        if (shows_cart_target)
        {
            const auto marker = view.to_screen(sim_.x_ref, rail_y);
            draw_dashed_vertical(marker.x, area.y + area.height * 0.12f, marker.y - 6.0f, 6.0f, 1.5f,
                with_alpha(target_col, 0.35f));
            DrawPoly({marker.x, marker.y - 14.0f}, 3, 9.0f, 270.0f, target_col);
        }

        if (show_trail_ && trail_count_ > 1)
        {
            for (auto i = std::size_t{1}; i < trail_count_; ++i)
            {
                const auto newest = (trail_head_ + trail_depth - 1) % trail_depth;
                const auto a = (newest + trail_depth - i) % trail_depth;
                const auto b = (a + 1) % trail_depth;
                const auto fade = 1.0f - static_cast<float>(i) / static_cast<float>(trail_count_);
                DrawLineEx(view.to_screen(trail_[a].x, trail_[a].y), view.to_screen(trail_[b].x, trail_[b].y), 2.0f,
                    with_alpha(pole_edge, fade * 0.45f));
            }
        }

        const auto pivot = view.to_screen(s.x, 0.0);
        const auto theta = wrap_pi(s.theta);

        if (show_angle_gauge_ && sim_.control.mode != Mode::Off)
        {
            const auto radius = view.px(p.pole_length * 0.55);
            DrawLineEx(pivot, {pivot.x, pivot.y - radius - view.px(0.05)}, 1.0f, with_alpha(tick_col, 0.7f));
            draw_arc(pivot, radius, 0.0, theta, 2.5f, with_alpha(force_col, 0.55f));

            if (sim_.control.hold_position && sim_.balancing())
            {
                const auto ref = sim_.theta_ref();
                const auto tip = Vector2{
                    pivot.x + radius * static_cast<float>(std::sin(ref)), pivot.y - radius * static_cast<float>(std::cos(ref))
                };
                DrawLineEx(pivot, tip, 1.5f, with_alpha(target_col, 0.8f));
            }
        }

        const auto body =
            Rectangle{pivot.x - view.px(cart_width * 0.5), static_cast<float>(pivot.y), view.px(cart_width), view.px(cart_height)};
        DrawRectangleRounded(body, 0.22f, 8, cart_body);
        DrawRectangleRoundedLines(body, 0.22f, 8, cart_top);

        for (const auto side : {-0.115, 0.115})
        {
            const auto hub = view.to_screen(s.x + side, -cart_height);
            DrawCircleV(hub, view.px(wheel_radius), wheel_col);
            DrawCircleLinesV(hub, view.px(wheel_radius), tick_col);
        }

        if (show_force_ && std::abs(sim_.force()) > 0.05)
        {
            const auto fraction = std::clamp(sim_.force() / p.max_force, -1.0, 1.0);
            const auto saturated = std::abs(sim_.force()) >= p.max_force * 0.999;
            const auto color = saturated ? force_sat : force_col;
            const auto edge = (fraction > 0.0 ? 1.0 : -1.0) * cart_width * 0.5;
            const auto from = view.to_screen(s.x + edge, -cart_height * 0.5);
            const auto length = view.px(fraction * 0.6) + (fraction > 0.0 ? 10.0f : -10.0f);
            const auto to = Vector2{from.x + length, from.y};
            DrawLineEx(from, to, 4.0f, color);
            DrawPoly(to, 3, 10.0f, fraction > 0.0 ? 0.0f : 180.0f, color);
            const auto label = std::format("{:+.1f} N", sim_.force());
            const auto label_w = text_width(label, hud_font);
            draw_text(label, {to.x + (fraction > 0.0 ? 16.0f : -16.0f - label_w), to.y - hud_font * 0.5f}, hud_font, color);
        }

        const auto tip_world = tip_position(s, p);
        const auto tip = view.to_screen(tip_world.x, tip_world.y);
        const auto pole_thickness = std::max(5.0f, view.px(0.028));
        DrawLineEx(pivot, tip, pole_thickness + 3.0f, with_alpha(pole_edge, 0.35f));
        DrawLineEx(pivot, tip, pole_thickness, pole_col);
        DrawCircleV(pivot, pole_thickness * 0.5f, pole_col);
        const auto bob = phase_colour(sim_.phase());
        DrawCircleV(tip, view.px(0.05), bob);
        DrawCircleLinesV(tip, view.px(0.05), with_alpha(WHITE, 0.5f));
        DrawCircleV(pivot, std::max(3.0f, view.px(0.018)), wheel_col);
        const char* status = to_string(sim_.phase());
        const auto status_colour = phase_colour(sim_.phase());
        const auto pill_w = text_width(status, hud_font) + 28.f;
        DrawRectangleRounded({22.f, 22.f, pill_w, 34.f}, 0.5f, 8, with_alpha(status_colour, 0.16f));
        draw_text(status, {36.0f, 29.0f}, hud_font, status_colour);
        draw_text(std::format("t {:6.2f} s{}", sim_.time(), paused_ ? "    PAUSED" : ""), {22.0f, 70.0f}, hud_font, text_dim);
        draw_text(std::format("angle {:+7.2f} deg", rad_to_deg(theta)), {22.0f, 96.0f}, hud_font, text_bright);
        draw_text(std::format("cart  {:+7.3f} m  -> {:+.3f} m", s.x, sim_.x_ref), {22.0f, 122.0f}, hud_font, text_bright);
        draw_text(std::format("feedback  {}", to_string(sim_.feedback)), {22.0f, 148.0f}, hud_font,
            sim_.feedback == Feedback::Estimated ? text_dim : text_bright);
        draw_text("space pause    . step    R reset    F feedback source    left/right nudge    click to set target",
            {22.0f, area.height - 34.0f}, hud_font, with_alpha(text_dim, 0.7f));
    }

    void Application::draw_scope_strip() const
    {
        const auto area = scene_rect(ui_scale_);
        ImGui::SetNextWindowPos(ImVec2(0.0f, area.height));
        ImGui::SetNextWindowSize(ImVec2(area.width, strip_height * ui_scale_));
        ImGui::Begin("scopes", nullptr,
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoBringToFrontOnFocus);
        const auto& rec = sim_.recorder();
        const auto& style = ImGui::GetStyle();
        const auto column = (ImGui::GetContentRegionAvail().x - 2.f * style.ItemSpacing.x) / 3.f;
        const auto tall = ImGui::GetContentRegionAvail().y - ImGui::GetTextLineHeightWithSpacing();
        plot("angle", rec.angle_deg, 2.0f, "deg", ImVec2{column, tall});
        ImGui::SameLine();
        plot("cart", rec.position, 0.2f, "m", ImVec2{column, tall});
        ImGui::SameLine();
        plot("force", rec.force, 1.0f, "N", ImVec2{column, tall});
        ImGui::TextDisabled("last %.1f s of simulated time", Recorder::window_seconds());
        ImGui::End();
    }

    void Application::draw_panel()
    {
        const auto panel = panel_width * ui_scale_;
        const auto height = static_cast<float>(GetScreenHeight());

        ImGui::SetNextWindowPos(ImVec2(static_cast<float>(GetScreenWidth()) - panel, 0.0f));
        ImGui::SetNextWindowSize(ImVec2(panel, height));
        ImGui::Begin("Controls", nullptr,
            ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                ImGuiWindowFlags_NoBringToFrontOnFocus);

        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.52f);

        ImGui::TextColored(ImVec4(0.55f, 0.65f, 0.85f, 1.0f), "INVERTED PENDULUM");
        ImGui::TextDisabled("cascaded PID  .  %s", to_string(sim_.feedback));
        ImGui::Spacing();

        const auto& s = sim_.state();
        const auto theta_deg = rad_to_deg(wrap_pi(s.theta));
        const auto saturated = std::abs(sim_.force()) >= sim_.params.max_force * 0.999;

        constexpr ImVec4 plain{0.88f, 0.91f, 0.96f, 1.0f};
        constexpr ImVec4 alarm{0.97f, 0.44f, 0.44f, 1.0f};

        if (ImGui::BeginTable("readout", 4, ImGuiTableFlags_SizingStretchSame))
        {
            const auto cell = [](const char* name, const std::string& value, const ImVec4 color) {
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", name);
                ImGui::TextColored(color, "%s", value.c_str());
            };
            ImGui::TableNextRow();
            cell("angle", std::format("{:+.2f}d", theta_deg), plain);
            cell("rate", std::format("{:+.2f}", s.omega), plain);
            cell("cart", std::format("{:+.3f}", s.x), plain);
            cell("force", std::format("{:+.1f}N", sim_.force()), saturated ? alarm : plain);
            ImGui::EndTable();
        }
        ImGui::ProgressBar(static_cast<float>(std::abs(sim_.force()) / sim_.params.max_force), ImVec2(-1.0f, 5.0f), "");
        ImGui::Spacing();

        if (ImGui::BeginTabBar("tabs"))
        {
            if (ImGui::BeginTabItem("Control"))
            {
                ImGui::SeparatorText("Scenario");
                if (ImGui::BeginCombo("Start from", to_string(sim_.preset())))
                {
                    for (const Preset preset : {Preset::Hanging, Preset::Nudged, Preset::Toppling, Preset::Balanced})
                    {
                        if (ImGui::Selectable(to_string(preset), preset == sim_.preset()))
                        {
                            sim_.reset(preset);
                            trail_count_ = 0;
                            trail_head_ = 0;
                        }
                    }
                    ImGui::EndCombo();
                }

                const auto& style = ImGui::GetStyle();
                const auto third = (ImGui::GetContentRegionAvail().x - 2.0f * style.ItemSpacing.x) / 3.0f;
                if (ImGui::Button("Reset", ImVec2(third, 0.0f)))
                {
                    sim_.reset();
                    trail_count_ = 0;
                    trail_head_ = 0;
                }
                ImGui::SameLine();
                if (ImGui::Button(paused_ ? "Resume" : "Pause", ImVec2(third, 0.0f)))
                {
                    paused_ = !paused_;
                }
                ImGui::SameLine();
                if (ImGui::Button("Step", ImVec2(third, 0.0f)))
                {
                    step_once_ = true;
                    paused_ = true;
                }

                ImGui::TextDisabled("Flick the pole");
                help("An impulsive change in the pole's angular rate, as if you flicked "
                     "the tip. The double arrows need most of the force budget to recover.");
                const auto quarter = (ImGui::GetContentRegionAvail().x - 3.0f * style.ItemSpacing.x) / 4.0f;
                if (ImGui::Button("<<", ImVec2(quarter, 0.0f)))
                    sim_.apply_impulse(-3.0);
                ImGui::SameLine();
                if (ImGui::Button("<", ImVec2(quarter, 0.0f)))
                    sim_.apply_impulse(-1.0);
                ImGui::SameLine();
                if (ImGui::Button(">", ImVec2(quarter, 0.0f)))
                    sim_.apply_impulse(1.0);
                ImGui::SameLine();
                if (ImGui::Button(">>", ImVec2(quarter, 0.0f)))
                    sim_.apply_impulse(3.0);

                slider("Cart target", &sim_.x_ref, -sim_.params.track_half_length + 0.3, sim_.params.track_half_length - 0.3,
                    "%.2f m");

                ImGui::SeparatorText("Mode");
                auto mode = static_cast<int>(std::to_underlying(sim_.control.mode));
                auto changed = ImGui::RadioButton("Off", &mode, 0);
                ImGui::SameLine();
                changed |= ImGui::RadioButton("Balance", &mode, 1);
                ImGui::SameLine();
                changed |= ImGui::RadioButton("Swing-up", &mode, 2);
                ImGui::SameLine();
                changed |= ImGui::RadioButton("Swing-down", &mode, 3);
                if (changed)
                    sim_.control.mode = static_cast<Mode>(mode);

                ImGui::SeparatorText("Angle loop (inner)");
                ImGui::TextDisabled("pole angle -> cart force");
                gain_block("angle", sim_.control.angle, 300.0, 200.0, 60.0);

                ImGui::SeparatorText("Position loop (outer)");
                ImGui::TextDisabled("cart position -> commanded lean");
                ImGui::Checkbox("Enabled", &sim_.control.hold_position);
                help("With this off, only the angle loop runs. The pole stays upright but "
                     "the cart is free to drift -- balancing and parking are two different "
                     "jobs.");
                ImGui::BeginDisabled(!sim_.control.hold_position);
                gain_block("position", sim_.control.position, 0.6, 0.2, 1.0);
                slider("Max lean", &sim_.control.max_lean_deg, 1.0, 20.0, "%.1f deg");
                help("Ceiling on the angle the outer loop may command. It doubles as that "
                     "loop's saturation limit, so its anti-windup is defined against it.");
                ImGui::EndDisabled();

                ImGui::SeparatorText("Swing-up");
                slider("Pump gain", &sim_.control.swingup_gain, 0.5, 40.0, "%.2f");
                help("Energy error to cart acceleration. Too low and the swing stalls short "
                     "of the top; high enough and the pole goes up in a single sweep instead "
                     "of pumping.");
                slider("Centering", &sim_.control.swingup_centering, 0.0, 6.0, "%.2f");
                help("Keeps the cart near the middle while pumping. Faded out as the pole "
                     "nears the top so it cannot smother the final approach.");
                slider("Capture cone", &sim_.control.capture_angle_deg, 2.0, 60.0, "%.1f deg");
                slider("Capture rate", &sim_.control.capture_rate, 0.2, 8.0, "%.2f rad/s");
                help("The PID takes over inside the cone, but only if the pole is not flying "
                     "through it faster than this.");

                ImGui::SeparatorText("Swing-down");
                ImGui::TextDisabled("same energy law, aimed at the bottom");
                slider("Brake gain", &sim_.control.swingdown_gain, 0.5, 20.0, "%.2f");
                help("Energy error to cart acceleration, exactly as for swing-up -- only the "
                     "target energy differs, so this term can only ever remove energy.");
                slider("Topple push", &sim_.control.topple_push, 0.0, 15.0, "%.1f m/s2");
                help("At rest on the upright the energy law has no purchase at all: energy "
                     "leaves only through -m l w cos(theta) x'', which is zero when w is. This "
                     "is the shove that gets it falling, held in one direction until committed.");
                slider("Damper handoff", &sim_.control.damp_angle_deg, 5.0, 70.0, "%.1f deg");
                help("Where energy braking gives way to a linear rate damper. The energy error "
                     "shrinks as the square of the swing amplitude, so on its own it leaves the "
                     "pole rocking gently for ever.");
                slider("Damping ratio", &sim_.control.damp_ratio, 0.2, 2.0, "%.2f");
                slider("Cart bandwidth", &sim_.control.cart_bandwidth, 0.2, 3.0, "%.2f rad/s");
                help("How briskly the cart returns to target while braking. Keep it well under "
                     "the pole's hanging frequency (~4.3 rad/s by default): too close and the "
                     "two resonate into a limit cycle that never settles.");
                slider("End-stop push", &sim_.control.end_stop_avoidance, 0.0, 40.0, "%.1f m/s2");
                help("A soft barrier over the last 40% of the track. Energy braking does not "
                     "care where the cart is, so without this the gains have to be detuned "
                     "until the worst-case excursion fits.");

                ImGui::Spacing();
                if (ImGui::Button("Restore default gains", ImVec2(-1.0f, 0.0f)))
                {
                    const Mode keep = sim_.control.mode;
                    sim_.control = default_control_;
                    sim_.control.mode = keep;
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Plant"))
            {
                ImGui::TextDisabled("The shipped gains are tuned for these values.\n"
                                    "Change them and you will need to retune.");
                ImGui::SeparatorText("Mechanics");
                slider("Cart mass", &sim_.params.cart_mass, 0.2, 5.0, "%.2f kg");
                slider("Pole mass", &sim_.params.pole_mass, 0.05, 2.0, "%.2f kg");
                slider("Pole length", &sim_.params.pole_length, 0.2, 1.6, "%.2f m");
                slider("Gravity", &sim_.params.gravity, 1.0, 25.0, "%.2f m/s2");
                slider("Rail friction", &sim_.params.cart_damping, 0.0, 2.0, "%.3f");
                slider("Pivot friction", &sim_.params.pivot_damping, 0.0, 0.02, "%.4f");
                help("Bearing drag. It is what limits how close energy pumping can get to "
                     "the top before the losses balance the pumping.");
                slider("Track half-length", &sim_.params.track_half_length, 0.6, 5.0, "%.2f m");
                slider("Force limit", &sim_.params.max_force, 1.0, 60.0, "%.1f N");

                ImGui::SeparatorText("Timing");
                slider("Control rate", &sim_.env.control_rate, 5.0, 1000.0, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
                help("How often the PID runs, with a zero-order hold on the force in between. "
                     "Drag it below about 10 Hz and the default gains lose their phase margin "
                     "and let go.");
                slider("Physics rate", &sim_.env.physics_rate, 200.0, 5000.0, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
                slider("Time scale", &sim_.env.time_scale, 0.05, 3.0, "%.2fx");

                ImGui::SeparatorText("Disturbances");
                slider("Wind", &sim_.env.wind_force, -8.0, 8.0, "%.2f N");
                help("A steady side force applied past the actuator limit, so the controller "
                     "has to spend real force budget rejecting it. The integrators absorb it. "
                     "The filter is never told about it, so it is also the cleanest way to see "
                     "an unmodelled disturbance show up in the innovations.");
                ImGui::TextDisabled("Sensor noise moved to the Sensing tab.");

                ImGui::Spacing();
                if (ImGui::Button("Restore plant and conditions", ImVec2(-1.0f, 0.0f)))
                {
                    sim_.params = default_params_;
                    sim_.env = default_env_;
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Sensing"))
            {
                ImGui::SeparatorText("What the controller sees");
                auto source = static_cast<int>(std::to_underlying(sim_.feedback));
                auto picked = ImGui::RadioButton("True state", &source, 0);
                help("Every state exactly, for free. No rig can do this -- it is here as the "
                     "ceiling to measure the other two against.");
                picked |= ImGui::RadioButton("Raw sensors", &source, 1);
                help("The sensors wired straight through: accelerometer tilt as the angle, gyro "
                     "as the rate with its bias still in it, and cart velocity differenced off "
                     "the encoder behind a 20 Hz filter.");
                picked |= ImGui::RadioButton("EKF estimate", &source, 2);
                help("The same sensors through the filter. This is the only one of the three "
                     "that exists on hardware.");
                if (picked)
                {
                    sim_.feedback = static_cast<Feedback>(source);
                }

                if (sim_.feedback == Feedback::Truth)
                {
                    ImGui::TextDisabled("Measuring against the ceiling.");
                }
                else if (sim_.feedback == Feedback::Raw)
                {
                    ImGui::TextColored(alarm, "Expect it to fall.");
                    ImGui::TextDisabled("Accelerometer tilt is wrong by about a/g whenever the\n"
                                        "cart accelerates -- which is exactly while it is\n"
                                        "catching a fall. The loop drives itself over.");
                }

                ImGui::SeparatorText("Sensor rig");
                ImGui::TextDisabled("Defaults are cheap parts, not good ones.");
                slider("Encoder step", &sim_.sensors.encoder_resolution_mm, 0.0, 5.0, "%.2f mm");
                help("Quantisation, not noise. Differencing a quantised signal is what makes "
                     "the naive velocity estimate unusable.");
                slider("Encoder noise", &sim_.sensors.encoder_noise_mm, 0.0, 20.0, "%.2f mm");
                slider("Accel noise", &sim_.sensors.accel_noise_deg, 0.0, 5.0, "%.2f deg");
                slider("Gyro noise", &sim_.sensors.gyro_noise_dps, 0.0, 20.0, "%.2f dps");
                slider("Gyro bias", &sim_.sensors.gyro_bias_dps, -10.0, 10.0, "%.2f dps");
                help("A constant rate offset. Integrate it and the angle walks away; this is "
                     "the single most important thing the filter estimates.");
                slider("Bias walk", &sim_.sensors.gyro_bias_walk_dps, 0.0, 2.0, "%.2f dps/sqrt(s)");
                help("How fast the bias wanders. Non-zero is why calibrating once at boot and "
                     "subtracting the number for ever does not work.");

                ImGui::SeparatorText("Filter");
                ImGui::Checkbox("Estimate gyro bias", &sim_.estimation.estimate_bias);
                help("Turn it off and the same filter's angle error gets roughly twenty-five "
                     "times worse. The offset has nowhere to go, so the gyro spends every cycle "
                     "arguing with the accelerometer instead of being believed.");
                ImGui::TextDisabled("What the filter is told to expect:");
                slider("Accel sigma", &sim_.estimation.accel_std_deg, 0.05, 10.0, "%.2f deg");
                help("Deliberately larger than the real accelerometer noise, because this term "
                     "also has to cover the tilt corruption the model does not capture exactly.");
                slider("Gyro sigma", &sim_.estimation.gyro_std_dps, 0.05, 20.0, "%.2f dps");
                slider("Encoder sigma", &sim_.estimation.encoder_std_mm, 0.05, 20.0, "%.2f mm");
                ImGui::TextDisabled("How wrong the model may be:");
                slider("Model accel", &sim_.estimation.process_accel_std, 0.05, 20.0, "%.2f m/s2");
                help("Everything the plant model leaves out -- wind, a shove, friction that is "
                     "not quite viscous -- has to arrive through here. Too small and the filter "
                     "trusts a model that is wrong; too large and it just follows the noise.");
                slider("Model alpha", &sim_.estimation.process_alpha_std, 0.05, 30.0, "%.2f rad/s2");
                slider("Bias walk sigma", &sim_.estimation.bias_walk_std_dps, 0.0, 5.0, "%.2f dps/sqrt(s)");

                ImGui::SeparatorText("How it is doing");
                const auto estimate_error = rad_to_deg(wrap_pi(sim_.estimate().theta - s.theta));
                const auto tilt_error = rad_to_deg(wrap_pi(sim_.measurement().accel_tilt - s.theta));
                const auto bias_error = rad_to_deg(sim_.estimator().gyro_bias() - sim_.true_gyro_bias());
                const auto& filter = sim_.estimator().telemetry();

                if (ImGui::BeginTable("estimation", 3, ImGuiTableFlags_SizingStretchSame))
                {
                    const auto cell = [](const char* const name, const std::string& value, const ImVec4 color) {
                        ImGui::TableNextColumn();
                        ImGui::TextDisabled("%s", name);
                        ImGui::TextColored(color, "%s", value.c_str());
                    };
                    ImGui::TableNextRow();
                    cell("EKF error", std::format("{:+.3f}d", estimate_error), plain);
                    cell("raw tilt err", std::format("{:+.2f}d", tilt_error), alarm);
                    cell("bias error", std::format("{:+.3f}", bias_error), plain);
                    ImGui::EndTable();
                }
                ImGui::TextDisabled("gyro bias  true %+.3f dps   estimated %+.3f dps", rad_to_deg(sim_.true_gyro_bias()),
                    rad_to_deg(sim_.estimator().gyro_bias()));
                ImGui::TextDisabled("1-sigma    angle %.3f deg   rate %.2f dps   bias %.3f dps", filter.sigma_theta_deg,
                    filter.sigma_omega_dps, filter.sigma_bias_dps);
                ImGui::TextDisabled("innovation tilt %+.3f deg  gyro %+.2f dps  enc %+.2f mm", filter.innovation_tilt_deg,
                    filter.innovation_gyro_dps, filter.innovation_encoder_mm);
                help("What each sensor read minus what the filter expected. These should look "
                     "like noise around zero. A sustained offset means the model is wrong about "
                     "something -- try the wind slider and watch them lean.");

                ImGui::Spacing();
                if (ImGui::Button("Restore sensing defaults", ImVec2(-1.0f, 0.0f)))
                {
                    sim_.sensors = default_sensors_;
                    sim_.estimation = default_estimation_;
                }
                ImGui::EndTabItem();
            }

            if (ImGui::BeginTabItem("Signals"))
            {
                const auto& rec = sim_.recorder();
                const ImVec2 plot_size(-1.0f, 80.0f * ui_scale_);

                plot("commanded lean", rec.angle_ref_deg, 1.0f, "deg", plot_size);
                ImGui::TextDisabled("What the outer loop asks of the inner one. Small and\n"
                                    "slow is healthy; pinned at the lean limit means the\n"
                                    "position loop is too hot for the angle loop below it.");
                plot("cart target", rec.position_ref, 0.2f, "m", plot_size);

                ImGui::SeparatorText("Estimation");
                plot("EKF angle error", rec.estimate_error_deg, 0.5f, "deg", plot_size);
                ImGui::TextDisabled("The filter's angle minus the truth. Note the scale against\n"
                                    "the trace below it -- same accelerometer, both of them.");
                plot("raw tilt error", rec.tilt_error_deg, 0.5f, "deg", plot_size);
                ImGui::TextDisabled("What the accelerometer alone was off by. It spikes whenever\n"
                                    "the cart accelerates, because that is what it measures.");
                plot("bias estimate", rec.bias_estimate_dps, 1.0f, "dps", plot_size);
                plot("bias truth", rec.bias_true_dps, 1.0f, "dps", plot_size);

                ImGui::SeparatorText("Angle loop terms");
                const auto& t = sim_.controller().angle_pid().telemetry();
                if (ImGui::BeginTable("terms", 3, ImGuiTableFlags_SizingStretchSame))
                {
                    const auto cell = [](const char* const name, const double value) {
                        ImGui::TableNextColumn();
                        ImGui::TextDisabled("%s", name);
                        ImGui::Text("%+8.3f", value);
                    };
                    ImGui::TableNextRow();
                    cell("P", t.p);
                    cell("I", t.i);
                    cell("D", t.d);
                    ImGui::EndTable();
                }

                if (t.saturated)
                {
                    ImGui::TextColored(alarm, "saturated: wanted %+.2f N", t.unsaturated);
                }
                else
                {
                    ImGui::TextDisabled("within the force limit");
                }

                ImGui::SeparatorText("Energy");
                ImGui::Text("%+.4f J", pole_energy(s, sim_.params));
                ImGui::SameLine();
                ImGui::TextDisabled("(0 J = balanced)");
                ImGui::SeparatorText("View");
                ImGui::Checkbox("Tip trail", &show_trail_);
                ImGui::SameLine();
                ImGui::Checkbox("Force arrow", &show_force_);
                ImGui::Checkbox("Angle gauge", &show_angle_gauge_);
                ImGui::TextDisabled("%d FPS", GetFPS());
                ImGui::Spacing();
                if (ImGui::Button("Restore everything", ImVec2(-1.0f, 0.0f)))
                {
                    restore_defaults();
                    sim_.reset();
                    trail_count_ = 0;
                    trail_head_ = 0;
                }

                ImGui::EndTabItem();
            }

            ImGui::EndTabBar();
        }

        ImGui::PopItemWidth();
        ImGui::End();
    }
} // namespace ip
