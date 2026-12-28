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