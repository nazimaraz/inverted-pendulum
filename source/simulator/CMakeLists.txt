add_executable(simulator
        source/main.cpp
        source/application/application.cpp
)

add_executable(ip::simulator ALIAS simulator)

target_link_libraries(simulator PRIVATE
    ip::options
    ip::core
    rlimgui::rlimgui
)

target_include_directories(simulator PRIVATE
    "source"
)

set_target_properties(simulator PROPERTIES
    OUTPUT_NAME "inverted_pendulum"
)
