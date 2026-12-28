add_library(vt_core STATIC
    lexer.cpp
    parser.cpp
    source_sync.cpp
    parts_db.cpp
    netlist.cpp
    erc.cpp
)
target_include_directories(vt_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_features(vt_core PUBLIC cxx_std_17)