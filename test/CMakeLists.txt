# The host tests, a CMake project of their own: python test/run_tests.py builds
# and runs them. The CMakeLists.txt at the top of the repository is the one for
# your application, and has nothing of the tests.
cmake_minimum_required(VERSION 3.16)
project(atc_tests LANGUAGES C)
enable_testing()

# Unity is vendored in test/unity. It is third party code, so it is built as its
# own target and is deliberately left out of this project's -Werror.
add_library(unity STATIC unity/unity.c)
target_include_directories(unity PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/unity)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(ATC_WARNINGS -Wall -Wextra -Wpedantic -Werror -Wundef -Wformat -Wformat-security)
endif()

# The stub main.h stands in for your project's, and the osal in fake/ for the real one,
# which has its own tests. The test file has the UART, its DMA, the modem and the clock,
# and runs everything four times, for each kind of DMA with an RTOS or without.
add_executable(test_atc test_atc.c ../src/atc.c)
target_include_directories(test_atc PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../src
    ${CMAKE_CURRENT_SOURCE_DIR}/stub
    ${CMAKE_CURRENT_SOURCE_DIR}/fake)
target_compile_features(test_atc PRIVATE c_std_11)
target_compile_options(test_atc PRIVATE ${ATC_WARNINGS})
target_link_libraries(test_atc PRIVATE unity)
add_test(NAME atc COMMAND test_atc)

# A fault that never lets a loop end fails here, not hangs.
set_tests_properties(atc PROPERTIES TIMEOUT 60)
