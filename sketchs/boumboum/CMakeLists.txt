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
# We also need PICO EXTRAS
set(PICO_EXTRAS_FETCH_FROM_GIT ON CACHE BOOL "Set to ON to fetch copy of PICO EXTRAS from git if not otherwise locatable")
include(pico_extras_import.cmake)

set(CMAKE_BUILD_TYPE "RelWithDebInfo" CACHE STRING "Build type" FORCE)

project(boumboum C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# protection SysTick
if (DEFINED PICO_USE_RAM_VECTOR_TABLE AND PICO_USE_RAM_VECTOR_TABLE)
    message(FATAL_ERROR "RAM vector table detected — aborting build")
endif()

#add_subdirectory(pico_audio_i2s_32b/src/pico_audio_32b pico_audio_32b)
#add_subdirectory(pico_audio_i2s_32b pico_audio_i2s_32b)

# Add executable. Default name is the project name, version 0.1

add_executable(boumboum 
	boumboum.cpp 					# main : inits hard et lancement du programme de démo et du menu
	coder.cpp 						# encodeurs rotatifs
	util.cpp						# interface des interruptions, dma et setup
	std_utils.cpp 
	frequences.cpp					# producer + ses utilitaires ; les lfos
	sound_level_management.cpp 		# niveaux de son 
	bb_i2s.cpp						# i2s
	leds.cpp						# ws 2812
	st7789.cpp						# afficheur
	font12x12.c
	font11x12.c
	menus.cpp						# interface encodeurs, switchs, touches, afficheur
	def/menu.def
	def/adsr_inputs_names.def
	def/lfos_inputs_names.def
	def/vces_inputs_names.def
	def/rev_inputs_names.def
	def/echo_inputs_names.def
	def/adsr_outputs_names.def
	def/lfos_outputs_names.def
	def/vces_outputs_names.def
	def/tbut_outputs_names.def
	def/update_types.def
	def/lfm_inputs_names.def
	def/lfm_outputs_names.def
	def/objects.def
	def/coders_cpld.def
	def/coders_4051.def
	blank_.S
	miscControls.cpp				# lf mixers, touch buttons, echo, reverb
	adsr.cpp				# adsr
	adsr_shape_tables.cpp		# adsr: tables of the shapes, generated on PC (adsr_shape_gen.cpp)
	sequencer.cpp
	input_tables_management.cpp			
	rc_33tables.cpp
	tests.cpp
	screen.cpp
	display_esp.cpp
	pictos.cpp
	)

# le rp2350.ld permet de placer des variables en ram DTCM (voir filterDTable)
#target_link_options(boumboum PRIVATE -T ${CMAKE_SOURCE_DIR}/rp2350.ld)

# tout le code en ram
#pico_set_binary_type(boumboum copy_to_ram)

target_compile_definitions(boumboum PRIVATE PICO_STACK_SIZE=0x1000)

pico_generate_pio_header(${PROJECT_NAME} ${CMAKE_CURRENT_LIST_DIR}/ws2812.pio)
pico_generate_pio_header(${PROJECT_NAME} ${CMAKE_CURRENT_LIST_DIR}/i2s.pio)

pico_set_program_name(boumboum "boumboum")
pico_set_program_version(boumboum "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(boumboum 0)
pico_enable_stdio_usb(boumboum 1)
#pico_set_binary_type(boumboum no_flash)

# Add the standard library to the build
target_link_libraries(boumboum
        pico_stdlib
		pico_time
		hardware_clocks
		hardware_uart
		hardware_dma
		hardware_pio
		hardware_spi
		hardware_pwm
)

# Add the standard include files to the build
target_include_directories(boumboum PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/def
		"D:/data/esp32/sketchs/esp_lcd_synthe/main"
)

target_compile_options(boumboum PRIVATE -fstack-usage)

# Lien avec les bibliothèques nécessaires
#target_link_libraries(boumboum pico_stdlib hardware_pio hardware_clocks audio)

pico_add_extra_outputs(boumboum)

# add_executable(coder coder.cpp)
# target_link_libraries(coder pico_stdlib hardware_timer)

# pico_add_extra_outputs(coder)

#--- Flash via J-Link ---
add_custom_target(flash-jlink
    COMMAND JLink.exe -device RP2350 -if SWD -speed 4000 -autoconnect 1 -CommanderScript ${CMAKE_CURRENT_BINARY_DIR}/flash.jlink
    DEPENDS boumboum.elf
)

file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/flash.jlink
"r
loadfile ${CMAKE_CURRENT_BINARY_DIR}/boumboum.elf
r
g
q
")




