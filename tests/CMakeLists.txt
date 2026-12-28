add_executable(test_mna_math test_mna_math.cpp)
target_link_libraries(test_mna_math PRIVATE vt_kernel)

add_test(NAME test_mna_math COMMAND test_mna_math)