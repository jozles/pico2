# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(PICO_PLATFORM rp2350)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Build type" FORCE)

project(test_cpld C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

add_executable(test_cpld
	test_cpld.cpp					# CPLD clock / clear test
	)

pico_set_program_name(test_cpld "test_cpld")
pico_set_program_version(test_cpld "0.1")

# USB enabled only so that picotool can load a new program
pico_enable_stdio_uart(test_cpld 0)
pico_enable_stdio_usb(test_cpld 1)

target_link_libraries(test_cpld
        pico_stdlib
)

target_include_directories(test_cpld PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(test_cpld)

#--- Flash via J-Link ---
add_custom_target(flash-jlink
    COMMAND JLink.exe -device RP2350 -if SWD -speed 4000 -autoconnect 1 -CommanderScript ${CMAKE_CURRENT_BINARY_DIR}/flash.jlink
    DEPENDS test_cpld.elf
)

file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/flash.jlink
"r
loadfile ${CMAKE_CURRENT_BINARY_DIR}/test_cpld.elf
r
g
q
")
