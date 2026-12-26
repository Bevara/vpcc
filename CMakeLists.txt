cmake_minimum_required(VERSION 3.7)
project(Filters)

include(filters.cmake)

add_definitions(-fpic)

SET(VPCC_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/dec_vpcc.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_guard.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_decode.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_syntax.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_video.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_points.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_smooth.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_tree.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_stubs.c
)

# The HEVC decoder of the videos, and the C++ runtime the module brings with it:
# the decoder may throw, and the solvers export nothing for exceptions. With
# WebAssembly exceptions and these archives, they stay inside the module.
#
# That C++ library must not mix with the solver's: -Bsymbolic keeps the module's
# data to itself, and the archives and include/__config_site name the library
# std::_BV instead of std::__2, so that no function of the solver's answers for
# one of them.
SET(VPCC_LIBS
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libde265.a
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libc++-legacyexcept.a
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libc++abi-legacyexcept.a
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libunwind-legacyexcept.a
        ${CMAKE_CURRENT_SOURCE_DIR}/lib/libruntime.a
)

SET(VPCC_INC ${CMAKE_CURRENT_SOURCE_DIR}/include)

set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/vpcc_guard.cpp
        PROPERTIES COMPILE_FLAGS "-std=c++14 -O2 -fwasm-exceptions")
# no function is written in terms of itself
set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/vpcc_stubs.c PROPERTIES COMPILE_FLAGS "-fno-builtin")

add_filter(vpcc
        "${VPCC_SRC}"
        "${VPCC_LIBS}"
        []
        ""
        "${VPCC_INC}"
        "-fwasm-exceptions -s SUPPORT_LONGJMP=wasm -Wl,-Bsymbolic"
        "1")
