# Replace main/CmakeLists.txt with the content of this file to flash the tool

idf_component_register(
    SRCS "../tools/battery_smbus_test.cpp"
    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c freertos
    INCLUDE_DIRS "."
)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)