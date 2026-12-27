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
# and runs everything six times, for each way to receive and to send, with an RTOS or
# without. It is built for the HAL of today, and for one that does not name its events.
function(atc_suite name)
    add_executable(test_${name} test_atc.c ../src/atc.c)
    target_include_directories(test_${name} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../src
        ${CMAKE_CURRENT_SOURCE_DIR}/stub
        ${CMAKE_CURRENT_SOURCE_DIR}/fake)
    target_compile_features(test_${name} PRIVATE c_std_11)
    target_compile_definitions(test_${name} PRIVATE ${ARGN})
    target_compile_options(test_${name} PRIVATE ${ATC_WARNINGS})
    target_link_libraries(test_${name} PRIVATE unity)
    add_test(NAME ${name} COMMAND test_${name})

    # A fault that never lets a loop end fails here, not hangs.
    set_tests_properties(${name} PROPERTIES TIMEOUT 60)
endfunction()

atc_suite(atc)
atc_suite(atc_old_hal OLD_HAL)
