add_executable(test_mna_math test_mna_math.cpp)
target_link_libraries(test_mna_math PRIVATE vt_kernel)

add_test(NAME test_mna_math COMMAND test_mna_math)

add_executable(test_lexer test_lexer.cpp)
target_link_libraries(test_lexer PRIVATE vt_core)

add_test(NAME test_lexer COMMAND test_lexer)

add_executable(test_parser_sync test_parser_sync.cpp)
target_link_libraries(test_parser_sync PRIVATE vt_core)

add_test(NAME test_parser_sync COMMAND test_parser_sync)

add_executable(test_erc_rules test_erc_rules.cpp)
target_link_libraries(test_erc_rules PRIVATE vt_core)

add_test(NAME test_erc_rules COMMAND test_erc_rules)

add_executable(test_cosim_fwgen test_cosim_fwgen.cpp)
target_link_libraries(test_cosim_fwgen PRIVATE vt_core)
target_compile_definitions(test_cosim_fwgen PRIVATE
    VT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    VT_C_COMPILER="${CMAKE_C_COMPILER}")

add_test(NAME test_cosim_fwgen COMMAND test_cosim_fwgen)

add_executable(test_cli_examples test_cli_examples.cpp)
target_compile_definitions(test_cli_examples PRIVATE
    VT_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
    VT_CLI_EXE="$<TARGET_FILE:vtrace>")
add_dependencies(test_cli_examples vtrace)

add_test(NAME test_cli_examples COMMAND test_cli_examples)

add_executable(test_pcb_si_export test_pcb_si_export.cpp)
target_link_libraries(test_pcb_si_export PRIVATE vt_core)
target_compile_definitions(test_pcb_si_export PRIVATE
    VT_SOURCE_DIR="${CMAKE_SOURCE_DIR}")

add_test(NAME test_pcb_si_export COMMAND test_pcb_si_export)