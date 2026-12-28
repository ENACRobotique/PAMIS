idf_component_register(SRCS "stepper.cpp"
                    INCLUDE_DIRS "include"
                    REQUIRES driver esp_driver_gptimer esp_driver_gpio)
