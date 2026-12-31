add_library(vt_core STATIC
    lexer.cpp
    parser.cpp
    source_sync.cpp
    parts_db.cpp
    netlist.cpp
    erc.cpp
    cosim.cpp
    fw_gen.cpp
    bench_gen.cpp
    pcb_model.cpp
    router.cpp
    si_xray.cpp
    export.cpp
)
target_include_directories(vt_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(vt_core PUBLIC vt_kernel)
target_compile_features(vt_core PUBLIC cxx_std_17)