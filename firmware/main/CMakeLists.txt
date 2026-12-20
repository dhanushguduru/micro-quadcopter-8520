idf_component_register(
    SRCS
        "main.cpp"
        "mpu6050.cpp"
        "motor_mixer.cpp"
        "flight_controller.cpp"
    INCLUDE_DIRS
        "."
    REQUIRES
        driver
        esp_timer
        freertos
)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_20)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror=return-type)
