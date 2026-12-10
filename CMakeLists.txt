cmake_minimum_required(VERSION 3.5)
#set(EXTRA_COMPONENT_DIRS test_data)
set(IDF_MONITOR_BAUD 921600)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(magic_wand)

# Core dump set-up prints two Info lines before app_main on every wake, through
# its own logging that ignores the default level (sdkconfig.defaults keeps
# start-up quiet for wake time). Warnings and errors still print.
idf_component_get_property(coredump_lib espcoredump COMPONENT_LIB)
target_compile_definitions(${coredump_lib} PRIVATE LOG_LOCAL_LEVEL=ESP_LOG_WARN)
