cmake_minimum_required(VERSION 3.21)

if(NOT CMAKE_TOOLCHAIN_FILE)
    message(FATAL_ERROR "Use cmake --preset gcc or set CMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake.")
endif()

project(CtrlBoard-H7_WS1812 LANGUAGES C ASM)
if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_C_COMPILER_ID STREQUAL "GNU")
    message(FATAL_ERROR "This firmware requires the Arm GNU Toolchain (arm-none-eabi-gcc).")
endif()

find_package(Python3 3.8 REQUIRED COMPONENTS Interpreter)

# 从原有 MDK 目标读取源码、头文件目录和宏，避免 CubeMX 重新生成后重复维护清单。
set(mdk_project "${CMAKE_CURRENT_SOURCE_DIR}/MDK-ARM/${PROJECT_NAME}.uvprojx")
set(mdk_reader "${CMAKE_CURRENT_SOURCE_DIR}/cmake/read_mdk_project.py")
set(mdk_manifest "${CMAKE_CURRENT_BINARY_DIR}/mdk_manifest.cmake")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${mdk_project}" "${mdk_reader}")
execute_process(
    COMMAND "${Python3_EXECUTABLE}" -X utf8 "${mdk_reader}"
        "${mdk_project}" "${PROJECT_NAME}" "${mdk_manifest}"
    COMMAND_ERROR_IS_FATAL ANY
)
include("${mdk_manifest}")

set(linker_script "${CMAKE_CURRENT_SOURCE_DIR}/cmake/stm32h723xx_flash.ld")
set(architecture -mcpu=cortex-m7 -mthumb -mfpu=fpv5-d16 -mfloat-abi=hard)

add_executable(${PROJECT_NAME}
    ${MDK_SOURCES}
    cmake/startup_stm32h723xx.S
    cmake/freertos/port.c
    cmake/sysmem.c
)
set_target_properties(${PROJECT_NAME} PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS YES
    SUFFIX ".elf"
    LINK_DEPENDS "${linker_script}"
)
target_include_directories(${PROJECT_NAME} PRIVATE
    ${MDK_INCLUDE_DIRS}
    cmake/freertos
)
target_compile_definitions(${PROJECT_NAME} PRIVATE ${MDK_DEFINES})
target_compile_options(${PROJECT_NAME} PRIVATE
    ${architecture}
    $<$<COMPILE_LANGUAGE:C>:--specs=nano.specs;-ffunction-sections;-fdata-sections;-fno-short-enums>
    $<$<AND:$<COMPILE_LANGUAGE:C>,$<CONFIG:Debug>>:-Og>
)
target_link_options(${PROJECT_NAME} PRIVATE
    ${architecture}
    -nostartfiles
    --specs=nano.specs
    --specs=nosys.specs
    "-T${linker_script}"
    # 工程源码统一使用 32 位枚举，工具链的 C 运行库使用可变宽度枚举。
    # 当前调用的运行库接口不传递枚举值。保留其他链接器诊断。
    "LINKER:--no-enum-size-warning"
    "LINKER:--gc-sections,-Map,${PROJECT_NAME}.map,--print-memory-usage"
)
target_link_libraries(${PROJECT_NAME} PRIVATE m)

set(hex_file "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.hex")
set(bin_file "${CMAKE_CURRENT_BINARY_DIR}/${PROJECT_NAME}.bin")
add_custom_command(
    OUTPUT "${hex_file}" "${bin_file}"
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${hex_file}"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>" "${bin_file}"
    COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:${PROJECT_NAME}>"
    DEPENDS ${PROJECT_NAME}
    VERBATIM
)
add_custom_target(firmware_images ALL DEPENDS "${hex_file}" "${bin_file}")
