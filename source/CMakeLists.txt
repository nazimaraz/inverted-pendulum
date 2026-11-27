add_subdirectory(core)
add_subdirectory(validate)

if(IP_BUILD_GUI)
    add_subdirectory(simulator)
endif()
