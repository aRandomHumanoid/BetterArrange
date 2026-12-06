# FORK: M3 engine benchmark (docs/fork/footprint-arrange-design.md, section 6.4). Built only with
# BETTERARRANGE_BUILD_BENCHMARK.
add_executable(arrange_benchmark
    arrange_benchmark.cpp
    nanosvg.cpp
    RasterCandidate.cpp
    RasterCandidate.hpp
    ${CMAKE_SOURCE_DIR}/tests/libnest2d/printer_parts.cpp
    ${CMAKE_SOURCE_DIR}/tests/libnest2d/printer_parts.hpp
)
target_include_directories(arrange_benchmark PRIVATE ${CMAKE_SOURCE_DIR}/tests/libnest2d)
target_link_libraries(arrange_benchmark libslic3r libnest2d)

if (WIN32)
    set(_configs ${CMAKE_CONFIGURATION_TYPES})
    if (NOT _configs)
        set(_configs "${CMAKE_BUILD_TYPE}")
    endif()
    foreach(_cfg IN LISTS _configs)
        if (_cfg STREQUAL "Debug")
            orcaslicer_copy_dlls(arrange_benchmark "Debug" "d" _unused_dlls)
        else()
            orcaslicer_copy_dlls(arrange_benchmark "${_cfg}" "" _unused_dlls)
        endif()
    endforeach()
endif()
