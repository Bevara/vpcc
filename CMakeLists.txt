cmake_minimum_required(VERSION 3.7)
project(Filters)

include(filters.cmake)

add_definitions(-fpic)

SET(VPCC_SRC
        ${CMAKE_CURRENT_SOURCE_DIR}/dec_vpcc.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_decode.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_syntax.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_video.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_points.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_smooth.c
        ${CMAKE_CURRENT_SOURCE_DIR}/vpcc_tree.c
)

SET(VPCC_INC ${CMAKE_CURRENT_SOURCE_DIR}/include)

# The videos of the clouds are decoded by another filter.
add_filter(vpcc
        "${VPCC_SRC}"
        ""
        []
        ""
        "${VPCC_INC}"
        ""
        "1")
