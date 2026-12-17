# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

set(SDKCONFIG_DEFAULTS
    "${CMAKE_CURRENT_LIST_DIR}/app/sdkconfig.defaults"
)

set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/Clight"
)

set(PROJECT_VER "1.0.0")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(Wireless_Serial_Esp32c5)

if(IDF_TARGET STREQUAL "esp32c5")
    idf_component_get_property(lvgl_lib lvgl__lvgl COMPONENT_LIB)
    target_compile_options(${lvgl_lib} PRIVATE -O2)
    idf_component_get_property(clight_lib Clight COMPONENT_LIB)
    target_compile_definitions(${clight_lib} PRIVATE CLIGHT_ST7735_CHUNK_BYTES=4096)
    target_compile_definitions(${clight_lib} PUBLIC
        BSP_UART_APP_TX_PIN=GPIO_NUM_26 BSP_UART_APP_RX_PIN=GPIO_NUM_25
        BSP_UART_APP2_TX_PIN=GPIO_NUM_11 BSP_UART_APP2_RX_PIN=GPIO_NUM_12
        BSP_RMT_MAIN_GPIO_PIN=GPIO_NUM_NC)
endif()
