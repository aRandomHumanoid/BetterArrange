# FORK: packing study (sandboxes/packing_study/README.md). Built only with
# BETTERARRANGE_BUILD_BENCHMARK.
add_executable(packing_study
    nanosvg.cpp
    packing_study.cpp
)
target_link_libraries(packing_study libslic3r libnest2d)

if (WIN32)
    set(_configs ${CMAKE_CONFIGURATION_TYPES})
    if (NOT _configs)
        set(_configs "${CMAKE_BUILD_TYPE}")
    endif()
    foreach(_cfg IN LISTS _configs)
        if (_cfg STREQUAL "Debug")
            orcaslicer_copy_dlls(packing_study "Debug" "d" _unused_dlls)
        else()
            orcaslicer_copy_dlls(packing_study "${_cfg}" "" _unused_dlls)
        endif()
    endforeach()
endif()
