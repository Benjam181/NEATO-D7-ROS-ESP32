cmake_minimum_required(VERSION 3.22)
project(esp32_host_unit_tests LANGUAGES CXX)

include(CTest)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(pid_tests
    test_pid.cpp
    ../../main/PID.cpp
)
target_include_directories(pid_tests PRIVATE ../../main)
add_test(NAME pid_tests COMMAND pid_tests)

add_executable(motor_command_parser_tests
    test_motor_command_parser.cpp
    ../../main/network/MotorCommandParser.cpp
)
target_include_directories(motor_command_parser_tests PRIVATE ../../main/network)
add_test(NAME motor_command_parser_tests COMMAND motor_command_parser_tests)

add_executable(battery_telemetry_formatter_tests
    test_battery_telemetry_formatter.cpp
    ../../main/robot/BatteryTelemetryFormatter.cpp
)
target_include_directories(battery_telemetry_formatter_tests PRIVATE ../../main/robot)
add_test(NAME battery_telemetry_formatter_tests COMMAND battery_telemetry_formatter_tests)

add_executable(rescue_navigation_logic_tests
    test_rescue_navigation_logic.cpp
    ../../main/robot/RescueNavigationLogic.cpp
)
target_include_directories(rescue_navigation_logic_tests PRIVATE ../../main/robot)
add_test(NAME rescue_navigation_logic_tests COMMAND rescue_navigation_logic_tests)

foreach(test_target IN ITEMS
        pid_tests
        motor_command_parser_tests
        battery_telemetry_formatter_tests
        rescue_navigation_logic_tests)
    target_compile_options(${test_target} PRIVATE -Wall -Wextra -Wpedantic)
endforeach()
