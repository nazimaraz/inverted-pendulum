#pragma once

#include <string>

namespace ip
{
    struct Name
    {
        std::string value;
    };

    struct Transform
    {
        double x{0.0};
        double y{0.0};
        double rotation{0.0};
    };
} // namespace ip
