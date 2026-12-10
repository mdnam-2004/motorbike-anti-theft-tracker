# main component: coordination, alarm logic, power management, OTA
idf_component_register(SRCS "main.c" "fsm.c" "alarm_task.c" "power_mgr.c" "ota_mgr.c"
                            "evt_ring.c" "evt_queue.c"
                       INCLUDE_DIRS "."
                       REQUIRES gps_bz251 modem_a7682s lis3dsh rc522 ignition actuator
                                esp_timer esp_driver_gpio esp_adc nvs_flash
                                esp_wifi esp_netif esp_event esp_http_server
                                app_update esp_app_format)
