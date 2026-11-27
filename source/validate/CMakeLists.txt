add_executable(estimator_check
        source/main.cpp
)

target_link_libraries(estimator_check
    PRIVATE
        ip::options
        ip::core
)
