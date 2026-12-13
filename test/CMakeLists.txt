# Host (PC) unit tests for the wand's platform-independent logic.
#
# What: builds each test suite as a normal PC program and registers it with
# CTest. Why a separate CMake project: the repository root is an ESP-IDF
# project that only the ESP32-S3 cross-compiler can build; these tests compile
# the pure C/C++ modules with the PC's own compiler (MSVC on Windows, gcc or
# clang on Linux/macOS) so they run in seconds without hardware.
#
# VS Code: CMake Tools uses this folder (.vscode/settings.json
# "cmake.sourceDirectory"); pick a kit, Build, then run the Testing panel.
# Command line: see docs/build_and_test.md section 1.
cmake_minimum_required(VERSION 3.16)
project(magic_wand_host_tests LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(MAIN_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../main)

enable_testing()

# Warnings are errors on every compiler, matching the firmware's strictness.
function(wand_host_test name)
    cmake_parse_arguments(T "" "" "SOURCES" ${ARGN})
    add_executable(${name} ${T_SOURCES})
    target_include_directories(${name} PRIVATE ${MAIN_DIR})
    if(MSVC)
        # /utf-8: sources contain UTF-8 comments. _USE_MATH_DEFINES: M_PI.
        # _CRT_SECURE_NO_WARNINGS: the code uses portable snprintf/strncpy.
        target_compile_options(${name} PRIVATE /W4 /WX /utf-8)
        target_compile_definitions(${name} PRIVATE _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(${name} PRIVATE -Wall -Wextra -Werror)
        target_link_libraries(${name} PRIVATE m)
    endif()
    add_test(NAME ${name} COMMAND ${name})
endfunction()

wand_host_test(wifi_policy
    SOURCES ${MAIN_DIR}/wifi_policy.c test_wifi_policy_host.c)

wand_host_test(imu_cal_guide
    SOURCES ${MAIN_DIR}/imu_cal_guide.c test_imu_cal_guide_host.c)

wand_host_test(settings_rules
    SOURCES ${MAIN_DIR}/settings_rules.c test_settings_rules_host.c)

wand_host_test(gesture_normalize
    SOURCES ${MAIN_DIR}/gesture_normalize.cpp test_gesture_normalize_host.cpp)

wand_host_test(ota_image
    SOURCES ${MAIN_DIR}/ota_image.c test_ota_image_host.c)

wand_host_test(crash_summary
    SOURCES ${MAIN_DIR}/crash_summary.c test_crash_summary_host.c)

wand_host_test(battery_state
    SOURCES ${MAIN_DIR}/battery_state.c test_battery_state_host.c)

wand_host_test(spell_list
    SOURCES test_spell_list_host.cpp)
target_compile_definitions(spell_list PRIVATE
    SPELLS_JSON="${CMAKE_CURRENT_SOURCE_DIR}/../collector/static/spells.json")

# Not a test: the spell normalizer as a shared library for the training tools
# (training/wand_capture.py loads it), so features on the PC come from the
# same code as on the wand.
add_library(wand_normalize SHARED ${MAIN_DIR}/gesture_normalize.cpp wand_normalize_lib.cpp)
target_include_directories(wand_normalize PRIVATE ${MAIN_DIR})
if(MSVC)
    target_compile_options(wand_normalize PRIVATE /W4 /WX /utf-8 /fp:precise)
    target_compile_definitions(wand_normalize PRIVATE _USE_MATH_DEFINES _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(wand_normalize PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(wand_normalize PRIVATE m)
endif()

# Python check (needs numpy; skipped without it): the positioning-move rules in
# tools/detector.py, the Python copy of the wand's detector.
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME detector_rules
        COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_detector_rules.py)
    set_tests_properties(detector_rules PROPERTIES SKIP_RETURN_CODE 77)
else()
    message(STATUS "Python 3 not found: skipping the detector rules test")
endif()

# PowerShell checks (need pwsh 7): the firmware-upload tool against a mock
# wand, and the partition/rollback/signing configuration updates depend on.
find_program(PWSH_EXE pwsh)
if(PWSH_EXE)
    add_test(NAME build_config
        COMMAND ${PWSH_EXE} -NoProfile -NonInteractive -File ${CMAKE_CURRENT_SOURCE_DIR}/test_build_config.ps1)
    add_test(NAME upload_firmware_tool
        COMMAND ${PWSH_EXE} -NoProfile -NonInteractive -File ${CMAKE_CURRENT_SOURCE_DIR}/test_upload_firmware.ps1)
    set_tests_properties(upload_firmware_tool PROPERTIES TIMEOUT 180)
else()
    message(STATUS "pwsh not found: skipping the PowerShell tests")
endif()
