#pragma once

#include <string_view>

#include <entt/entity/registry.hpp>

namespace ip
{
    class World
    {
    public:
        [[nodiscard]] entt::entity create(std::string_view name);

        void destroy(entt::entity entity);

        [[nodiscard]] std::size_t size() const noexcept;

        [[nodiscard]] entt::registry& registry() noexcept
        {
            return registry_;
        }

        [[nodiscard]] const entt::registry& registry() const noexcept
        {
            return registry_;
        }

    private:
        entt::registry registry_;
    };
} // namespace ip
