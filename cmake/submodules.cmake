function(ip_require_submodule relative_path)
    set(full_path "${CMAKE_CURRENT_SOURCE_DIR}/${relative_path}")

    file(GLOB entries "${full_path}/*")
    if(entries)
        return()
    endif()

    message(FATAL_ERROR
        "Dependency '${relative_path}' is missing.\n"
        "It is a git submodule and this checkout does not have it. Run:\n"
        "    git submodule update --init --recursive")
endfunction()
