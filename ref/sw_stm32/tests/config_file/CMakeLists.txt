# Host test: reading larus_sensor_config.ini
# (Communication/read_configuration_file.cpp).
#
#   cmake -S sw_stm32/tests/config_file -B build/config_file_test
#   cmake --build build/config_file_test
#   ctest --test-dir build/config_file_test --output-on-failure
cmake_minimum_required(VERSION 3.16)
project(config_file_test CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_EXTENSIONS ON) # gnu++14, as in the firmware build

get_filename_component(SW_STM32 "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(LIB "${SW_STM32}/lib")

# A copy, so that its includes find the stubs first and not the real
# headers next to the original.
configure_file("${SW_STM32}/Communication/read_configuration_file.cpp"
  "${CMAKE_CURRENT_BINARY_DIR}/read_configuration_file_host.cpp" COPYONLY)
configure_file("${SW_STM32}/Communication/read_configuration_file.h"
  "${CMAKE_CURRENT_BINARY_DIR}/include/read_configuration_file.h" COPYONLY)

add_executable(config_file_test
  config_file_test.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/read_configuration_file_host.cpp"
  "${LIB}/Persistent_Data/persistent_data.cpp"
  "${LIB}/Output_Formatter/ascii_support.cpp")

target_include_directories(config_file_test PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}/stubs"
  "${CMAKE_CURRENT_BINARY_DIR}/include"
  "${LIB}/tests/stubs"
  "${LIB}/Persistent_Data"
  "${LIB}/Output_Formatter")
target_compile_options(config_file_test PRIVATE -Wall)
target_link_libraries(config_file_test PRIVATE m)

enable_testing()
foreach(scenario consecutive_lines long_file long_line horizon_in_one_line crlf byte_order_mark read_error longer_name full_eeprom)
  add_test(NAME ${scenario} COMMAND config_file_test ${scenario})
endforeach()
