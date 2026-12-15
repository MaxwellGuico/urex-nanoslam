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
        "slam_bridge.c"
        "team_task.c"
        "tof_task.c"
        "vfh.c"
        "nav_task.c"
        "at_detect.c"
        "wifi_task.c"
        "odom.c"
    INCLUDE_DIRS "."
    EMBED_FILES ${TEAM_EMBED}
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
        teammerge
)

# Suppress -Waddress-of-packed-member from MAVLink and VL53L5CX generated headers
target_compile_options(__idf_main PRIVATE -Wno-address-of-packed-member)
