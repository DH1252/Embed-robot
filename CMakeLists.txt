# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.13)

set(ENV{BTSTACK_ROOT} ${CMAKE_CURRENT_SOURCE_DIR}/external/btstack)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
include($ENV{BTSTACK_ROOT}/port/esp32/components/btstack/cmake/BTstack_project.cmake)

project(bluepad32_arduino_app_template)

# Workaround for xtensa-esp32s3-elf-gcc 14.2.0 -Og IRA segfault in esp_lcd_panel_rgb.c
idf_component_get_property(esp_lcd_lib esp_lcd COMPONENT_LIB)
if(esp_lcd_lib)
    target_compile_options(${esp_lcd_lib} PRIVATE -O2)
endif()
