idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES motor car_motion servo driver esp_timer
)
