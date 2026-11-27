#include "entity/world.hpp"

#include <string>

#include "entity/components.hpp"

namespace ip
{
    entt::entity World::create(std::string_view name)
    {
        const auto entity = registry_.create();

        registry_.emplace<Name>(entity, std::string{name});
        registry_.emplace<Transform>(entity);

        return entity;
    }

    void World::destroy(entt::entity entity)
    {
        if (registry_.valid(entity))
        {
            registry_.destroy(entity);
        }
    }

    std::size_t World::size() const noexcept
    {
        return registry_.view<const Name>().size();
    }
} // namespace ip
