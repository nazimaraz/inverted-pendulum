set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/imgui")

add_library(imgui STATIC
        "${IMGUI_DIR}/imgui.cpp"
        "${IMGUI_DIR}/imgui_draw.cpp"
        "${IMGUI_DIR}/imgui_tables.cpp"
        "${IMGUI_DIR}/imgui_widgets.cpp"
)

add_library(imgui::imgui ALIAS imgui)

target_include_directories(imgui SYSTEM PUBLIC
    "${IMGUI_DIR}"
)

target_compile_features(imgui PUBLIC cxx_std_17)
