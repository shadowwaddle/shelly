file(GLOB_RECURSE SRCS "src/*.cpp")

# Pick ONE entry point (only one app_main per build):
#   idf.py -DBENCH_TEST=imu    build   -> test/test_imu.cpp     (practice / bench tests)
#   idf.py -DBENCH_TEST=turret build   -> modes/mode_turret.cpp (finished modes)
#   idf.py -DBENCH_TEST=OFF    build   -> main.cpp (the real robot)
# test/ is checked first, then modes/, so the same flag works for both.
if(BENCH_TEST)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/test/test_${BENCH_TEST}.cpp")
        set(ENTRY "test/test_${BENCH_TEST}.cpp")
    elseif(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/modes/mode_${BENCH_TEST}.cpp")
        set(ENTRY "modes/mode_${BENCH_TEST}.cpp")
    else()
        message(FATAL_ERROR "No test/test_${BENCH_TEST}.cpp or modes/mode_${BENCH_TEST}.cpp")
    endif()
else()
    set(ENTRY "main.cpp")
endif()

idf_component_register(
    SRCS ${ENTRY} ${SRCS}
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_i2c esp_timer esp_rom esp32-camera
             esp_wifi esp_netif esp_event nvs_flash lwip
)
