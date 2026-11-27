option(IP_WARNINGS_AS_ERRORS "Treat compiler warnings as errors" OFF)

add_library(ip_options INTERFACE)
add_library(ip::options ALIAS ip_options)

target_compile_features(ip_options INTERFACE cxx_std_23)

target_compile_options(ip_options INTERFACE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall;-Wextra;-Wpedantic>
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<AND:$<BOOL:${IP_WARNINGS_AS_ERRORS}>,$<CXX_COMPILER_ID:GNU,Clang,AppleClang>>:-Werror>
    $<$<AND:$<BOOL:${IP_WARNINGS_AS_ERRORS}>,$<CXX_COMPILER_ID:MSVC>>:/WX>
)
