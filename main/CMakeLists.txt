set(srcs
        "main.c"
        "robot_params.cpp"
        "wifi_gamepad.cpp"
        "sketch.cpp"
        "hw_test.cpp")

set(requires "bluepad32" "bluepad32_arduino" "arduino" "btstack" "esp_http_server" "esp_wifi" "INA226" "BMI160_SensorAPI")

idf_component_register(SRCS "${srcs}"
                    INCLUDE_DIRS "."
                    REQUIRES "${requires}")
