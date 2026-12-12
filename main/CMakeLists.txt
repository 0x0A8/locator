idf_component_register(SRCS "watchdog.c" "main.c"
                            "board_power.c"
                            "battery.c"
                            "bmp581.c"
                            "units.c"
                            "settings.c"
                            "encoder.c"
                            "encoder_gesture.c"
                            "gps.c"
                            "gps_config.c"
                            "nav_state.c"
                            "nav_filter.c"
                            "journey_manager.c"
                            "geo_utm.c"
                            "map_store.c"
                            "sleep_mode.c"
                            "power_off.c"
                            "ili9163.c"
                            "display.c"
                            "app_ui/ui_app.c"
                            "app_ui/ui_charts.c"
                            "app_ui/ui_controls.c"
                            "app_ui/ui_data.c"
                            "app_ui/ui_frame_anim.c"
                            "app_ui/ui_journeys.c"
                            "app_ui/ui_map.c"
                    INCLUDE_DIRS "." "app_ui"
                    REQUIRES bmp5 esp_adc esp_driver_uart esp_driver_gpio littlefs esp_driver_i2c
                             esp_driver_pcnt esp_driver_spi esp_lcd esp_timer nvs_flash esp_pm esp_partition
                             squareline_ui
                    )

# Battery icons: SquareLine only exports the images the project uses. For each
# battery icon present in ui/images, tell app_ui/ui_data.c it can use it;
# missing ones fall back to battery_half. Re-runs when the UI folder changes
# (the squareline_ui component globs ui/*.c with CONFIGURE_DEPENDS).
if(NOT CMAKE_BUILD_EARLY_EXPANSION)
    foreach(icon full empty charging)
        string(TOUPPER "${icon}" ICON_UPPER)
        if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/../ui/images/ui_img_battery_${icon}_png.c")
            target_compile_definitions(${COMPONENT_LIB} PRIVATE UI_HAS_BATTERY_${ICON_UPPER}_ICON=1)
        endif()
    endforeach()
endif()
