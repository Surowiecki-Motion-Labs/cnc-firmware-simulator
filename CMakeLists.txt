cmake_minimum_required(VERSION 3.16)

project(cnc_firmware_simulator VERSION 0.4.5 LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

# --- Locate the firmware sources ---------------------------------------------
set(FIRMWARE_DIR "" CACHE PATH "Path to stm32h755-cnc-firmware checkout (v1.6.4 recommended)")

if(NOT FIRMWARE_DIR)
    get_filename_component(_sibling "${CMAKE_CURRENT_SOURCE_DIR}/../stm32h755-cnc-firmware" ABSOLUTE)
    if(EXISTS "${_sibling}/CM7/app/Src/app.c")
        set(FIRMWARE_DIR "${_sibling}")
    else()
        include(FetchContent)
        FetchContent_Declare(firmware
            GIT_REPOSITORY https://github.com/Surowiecki-Motion-Labs/stm32h755-cnc-firmware.git
            GIT_TAG develop
            GIT_SHALLOW TRUE)
        FetchContent_MakeAvailable(firmware)
        set(FIRMWARE_DIR "${firmware_SOURCE_DIR}")
    endif()
endif()

if(NOT EXISTS "${FIRMWARE_DIR}/CM7/app/Src/app.c")
    message(FATAL_ERROR "FIRMWARE_DIR does not point to stm32h755-cnc-firmware: ${FIRMWARE_DIR}")
endif()

message(STATUS "Firmware sources: ${FIRMWARE_DIR}")
set(FW "${FIRMWARE_DIR}")

set(SIM_STUBS "${CMAKE_CURRENT_SOURCE_DIR}/stubs")
set(SIM_COMMON_INCS
    "${SIM_STUBS}"
    "${FW}"
    "${FW}/CM4/Core/Inc"
    "${FW}/CM7/gcode/Inc"
    "${FW}/CM7/ipc/Inc"
    "${FW}/CM7/logger/Inc"
    "${FW}/CM7/machine_state/Inc"
    "${FW}/CM7/motion_cmd/Inc"
    "${FW}/CM7/program_manager/Inc"
    "${FW}/CM7/USB_DEVICE/App"
    "${FW}/CM4/ipc/Inc"
    "${FW}/CM4/axis/Inc"
    "${FW}/CM4/motion/Inc"
    "${FW}/CM4/rt_status/Inc"
    "${FW}/CM4/safety/Inc"
    "${FW}/CM4/spindle/Inc"
    "${FW}/CM4/homing/Inc"
)

# --- Real firmware CM7 logic (app_init/app_run renamed per core) --------------
add_library(fw_cm7 STATIC
    "${FW}/CM7/app/Src/app.c"
    "${FW}/CM7/gcode/Src/gcode_parser.c"
    "${FW}/CM7/motion_cmd/Src/motion_cmd_builder.c"
    "${FW}/CM7/motion_cmd/Src/gcode_arc.c"
    "${FW}/CM7/machine_state/Src/machine_state.c"
    "${FW}/CM7/program_manager/Src/program_manager.c"
    "${FW}/CM7/ipc/Src/ipc_cm7.c"
    "${FW}/CM7/logger/Src/logger.c"
    "${FW}/CM7/USB_DEVICE/App/usb_rx.c"
    "${FW}/CM7/USB_DEVICE/App/usb_tx.c"
    "${FW}/CM7/USB_DEVICE/App/usbd_cdc_if.c"
)
target_include_directories(fw_cm7 PUBLIC ${SIM_COMMON_INCS} "${FW}/CM7/app/Inc")
target_compile_definitions(fw_cm7 PUBLIC IPC_MAILBOX_HOST_TEST)
target_compile_definitions(fw_cm7 PRIVATE app_init=cm7_app_init app_run=cm7_app_run)
if(UNIX)
    target_link_libraries(fw_cm7 PUBLIC m)
endif()

# --- Real firmware CM4 logic ---------------------------------------------------
add_library(fw_cm4 STATIC
    "${FW}/CM4/app/Src/app.c"
    "${FW}/CM4/motion/Src/stepgen.c"
    "${FW}/CM4/motion/Src/motion_exec.c"
    "${FW}/CM4/motion/Src/motion_planner.c"
    "${FW}/CM4/axis/Src/axis.c"
    "${FW}/CM4/homing/Src/homing.c"
    "${FW}/CM4/safety/Src/safety.c"
    "${FW}/CM4/spindle/Src/spindle.c"
    "${FW}/CM4/rt_status/Src/rt_status.c"
    "${FW}/CM4/ipc/Src/ipc_cm4.c"
)
target_include_directories(fw_cm4 PUBLIC ${SIM_COMMON_INCS} "${FW}/CM4/app/Inc")
target_compile_definitions(fw_cm4 PUBLIC IPC_MAILBOX_HOST_TEST)
target_compile_definitions(fw_cm4 PRIVATE app_init=cm4_app_init app_run=cm4_app_run)

# --- Simulator core ------------------------------------------------------------
add_library(cnc_sim STATIC
    src/sim_hal.c
    src/sim_firmware.c
    src/usbd_stub.c
)
target_include_directories(cnc_sim PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src" ${SIM_COMMON_INCS})
target_link_libraries(cnc_sim PUBLIC fw_cm7 fw_cm4)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(cnc_sim PRIVATE -Wall -Wextra)
endif()

# --- CLI -----------------------------------------------------------------------
add_executable(cnc-sim cli/main.c)
target_link_libraries(cnc-sim PRIVATE cnc_sim)
target_compile_definitions(cnc-sim PRIVATE CNC_SIM_VERSION="${PROJECT_VERSION}")
if(WIN32)
    target_link_libraries(cnc-sim PRIVATE ws2_32)
endif()

# --- Integration tests -----------------------------------------------------------
foreach(test_name test_sim_protocol test_sim_motion test_sim_control test_sim_throughput test_sim_planner test_sim_inputs test_sim_safety test_sim_arcs test_sim_scurve test_sim_stress)
    add_executable(${test_name} "tests/${test_name}.c")
    target_link_libraries(${test_name} PRIVATE cnc_sim)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        target_compile_options(${test_name} PRIVATE -Wall -Wextra)
    endif()
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()

add_test(NAME test_cli_version COMMAND cnc-sim --version)
set_tests_properties(test_cli_version PROPERTIES
    PASS_REGULAR_EXPRESSION "cnc-sim ${PROJECT_VERSION}")
add_test(NAME test_cli_help COMMAND cnc-sim --help)
set_tests_properties(test_cli_help PROPERTIES
    PASS_REGULAR_EXPRESSION "cnc-sim ${PROJECT_VERSION}")
