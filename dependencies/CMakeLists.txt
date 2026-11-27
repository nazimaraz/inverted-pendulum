ip_require_submodule(entt)

include("${CMAKE_SOURCE_DIR}/cmake/dependencies/entt.cmake")

if(IP_BUILD_GUI)
    ip_require_submodule(raylib)
    ip_require_submodule(imgui)
    ip_require_submodule(rlImGui)

    include("${CMAKE_SOURCE_DIR}/cmake/dependencies/raylib.cmake")
    include("${CMAKE_SOURCE_DIR}/cmake/dependencies/imgui.cmake")
    include("${CMAKE_SOURCE_DIR}/cmake/dependencies/rlImGui.cmake")
endif()
