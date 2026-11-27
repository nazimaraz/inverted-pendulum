add_library(core STATIC
        source/control/controller.cpp
        source/control/estimator.cpp
        source/entity/world.cpp
        source/physics/pendulum.cpp
        source/physics/sensors.cpp
        source/simulation/sensor_suite.cpp
        source/simulation/simulation.cpp
)

add_library(ip::core ALIAS core)

target_link_libraries(core
    PRIVATE
        ip::options
    PUBLIC
        EnTT::EnTT
)

target_include_directories(core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/source"
)

set_target_properties(core PROPERTIES
    OUTPUT_NAME "pendulum_core"
)
