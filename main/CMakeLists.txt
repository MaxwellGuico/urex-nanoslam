# Localisation builds embed the map blob named by CONFIG_LOC_MAP_FILE (from
# maps/) under a fixed symbol name: _binary_loc_map_bin_start/_end.
set(LOC_EMBED "")
if(CONFIG_LOC_ENABLED)
    set(LOC_MAP_SRC "${CMAKE_CURRENT_LIST_DIR}/../maps/${CONFIG_LOC_MAP_FILE}")
    if(NOT EXISTS "${LOC_MAP_SRC}")
        message(FATAL_ERROR "Localisation map ${LOC_MAP_SRC} not found: run laptop/localisation/export_map.py")
    endif()
    configure_file("${LOC_MAP_SRC}" "${CMAKE_CURRENT_BINARY_DIR}/loc_map.bin" COPYONLY)
    set(LOC_EMBED "${CMAKE_CURRENT_BINARY_DIR}/loc_map.bin")
endif()

set(TEAM_EMBED "")
if(CONFIG_TEAMMERGE_SELFTEST)
    set(TEAM_EMBED "team_selftest.bin")
endif()

idf_component_register(
    SRCS
        "main.c"
        "clock_sync.c"
        "experiment_task.c"
        "experiment_plan.c"
        "mavlink_task.c"
        "px4_params.c"
        "slam_bridge.c"
        "team_task.c"
        "team_head.c"
        "tof_task.c"
        "vfh.c"
        "nav_task.c"
        "at_detect.c"
        "wifi_task.c"
        "odom.c"
        "scan_source.c"
        "loc_task.c"
        "head_task.c"
    INCLUDE_DIRS "."
    EMBED_FILES ${LOC_EMBED} ${TEAM_EMBED}
    REQUIRES
        mavlink
        vl53l5cx
        driver
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_uart
        freertos
        esp_timer
        esp-apriltag
        esp32-camera
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        lwip
        nanoslam
        localisation
        teammerge
)

# Suppress -Waddress-of-packed-member from MAVLink and VL53L5CX generated headers
target_compile_options(__idf_main PRIVATE -Wno-address-of-packed-member)
