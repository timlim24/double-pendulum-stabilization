idf_component_register(SRCS "main.c" "stoppers.c" "stepper.c" "encoders.c"
                            "${CMAKE_CURRENT_SOURCE_DIR}/../../common_double/dp_controller.c"
                       INCLUDE_DIRS "." "${CMAKE_CURRENT_SOURCE_DIR}/../../common_double"
                       REQUIRES esp_driver_pcnt esp_driver_ledc esp_driver_gpio esp_timer)
