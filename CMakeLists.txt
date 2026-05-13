cmake_minimum_required(VERSION 3.28)
include(cmake/ArmToolchain.cmake)

project(stm32-template C)

set(CMAKE_C_STANDARD                11)
set(CMAKE_C_STANDARD_REQUIRED       ON)
set(CMAKE_C_EXTENSIONS              ON)
enable_language(ASM)

set(PROJECT_PATH                         ${CMAKE_CURRENT_SOURCE_DIR})
include(cmake/Device.cmake)
include(cmake/SourceList.cmake)
include(cmake/IncludeList.cmake)

set(LINKER_SCRIPTS_BASE_DIR              ${PROJECT_PATH}/STM32-base/linker/)
set(STARTUP_BASE_DIR                     ${PROJECT_PATH}/STM32-base/startup/)
set(STARTUP_FILE                         ${STARTUP_BASE_DIR}/${SERIES_FOLDER}/${MAPPED_DEVICE}.s)

function(add_dual_elevator_firmware TARGET_NAME BOARD_ROLE_VALUE)
        add_executable(${TARGET_NAME} ${SOURCE_LIST} ${STARTUP_FILE})

        target_include_directories(${TARGET_NAME} PUBLIC ${INCLUDE_LIST})

        target_compile_definitions(${TARGET_NAME} PUBLIC
                ${COMPILER_DEFINE}
                BOARD_IS_MASTER=${BOARD_ROLE_VALUE}
        )

        target_compile_options(${TARGET_NAME} PUBLIC
                ${CPU_PARAMETERS}
                -Wall
                -Wpedantic
                -Wno-unused-parameter
        )

        target_link_options(${TARGET_NAME} PRIVATE
                ${CPU_PARAMETERS}
                -L${LINKER_SCRIPTS_BASE_DIR}
                -T${LINKER_SCRIPTS_BASE_DIR}/${SERIES_FOLDER}/${DEVICE}.ld
                -Xlinker --gc-sections
                -Wl,-Map=${TARGET_NAME}.map
                --specs=nano.specs
        )

        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}>
        )

        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${TARGET_NAME}> ${TARGET_NAME}.hex
        )

        add_custom_command(TARGET ${TARGET_NAME} POST_BUILD
                COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}> ${TARGET_NAME}.bin
        )
endfunction()

# Build both firmwares from the same source code.
# Output files in the build folder:
#   master.hex / master.bin
#   slave.hex  / slave.bin
add_dual_elevator_firmware(master 1U)
add_dual_elevator_firmware(slave 0U)
