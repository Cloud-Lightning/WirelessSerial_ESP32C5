idf_component_register(
    SRCS
        "main.cpp"
        "../app/AppBridge.cpp"
        "../app/AppContext.cpp"
        "../app/AppMain.cpp"
        "../app/AppNetwork.cpp"
        "../app/AppSettings.cpp"
        "../app/AppStorage.cpp"
        "../app/AppTelemetry.cpp"
        "../app/AppUi.cpp"
        "../app/AppWebConfig.cpp"
        "../app/DeviceUpdate.cpp"
    INCLUDE_DIRS
        "."
        "../app"
    REQUIRES
        Clight
        driver
        esp_event
        esp_http_server
        app_update
        esp_netif
        esp_timer
        esp_wifi
        lwip
        nvs_flash
        spiffs
)

if(C5_DIAGNOSTICS)
    target_sources(${COMPONENT_LIB} PRIVATE "../app/Bench.cpp")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE C5_DIAGNOSTICS=1)
endif()

spiffs_create_partition_image(storage ../spiffs FLASH_IN_PROJECT)
