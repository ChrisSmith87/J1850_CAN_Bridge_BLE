idf_component_register(SRCS "main.cpp" "Commands.cpp" "Channels.cpp" "ChannelGateway.cpp"
                            "UartHost.cpp" "DpidManager.cpp" "vpw_link.c" "vpw_proto.c" "can_out.c"
                            "ble_uart.c" "settings.c" "LogStore.cpp" "log_flash.cpp" "web.cpp"
                    INCLUDE_DIRS "."
                    EMBED_TXTFILES "../web/index.html"
                    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_twai esp_timer vfs bt nvs_flash
                                  esp_partition esp_wifi esp_netif esp_event esp_http_server bootloader_support)
