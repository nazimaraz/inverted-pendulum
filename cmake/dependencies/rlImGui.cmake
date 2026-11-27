set(RLIMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/rlImGui")

add_library(rlimgui STATIC
        "${RLIMGUI_DIR}/rlImGui.cpp"
)

add_library(rlimgui::rlimgui ALIAS rlimgui)

target_include_directories(rlimgui SYSTEM PUBLIC
    "${RLIMGUI_DIR}"
)

target_compile_features(rlimgui PUBLIC cxx_std_17)

target_link_libraries(rlimgui PUBLIC imgui::imgui raylib)
