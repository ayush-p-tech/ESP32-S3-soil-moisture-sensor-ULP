# The MQTT client (espressif/mqtt) is a managed component in ESP-IDF 6.x.
# It is declared in main/idf_component.yml and fetched at first build.
idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver ulp esp_driver_gpio esp_adc
                                esp_wifi esp_event esp_netif nvs_flash)

set(ulp_app_name ulp_${COMPONENT_NAME})
set(ulp_sources "ulp/main.c")
set(ulp_exp_dep_srcs "main.c")

ulp_embed_binary(${ulp_app_name} "${ulp_sources}" "${ulp_exp_dep_srcs}")
