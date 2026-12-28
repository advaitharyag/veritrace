add_library(vt_kernel STATIC
    matrix.c
    mna.c
)

target_include_directories(vt_kernel PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})