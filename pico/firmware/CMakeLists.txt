cmake_minimum_required(VERSION 3.13)

include(pico_sdk_import.cmake)

project(tentacle_firmware C CXX ASM)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()

add_executable(tentacle_firmware
    main.c
    comms.c
    motor_control.c
    sensor_read.c
    sensor_fusion.c
    imu.c
    tentacle_control.c
)
target_link_libraries(tentacle_firmware
    pico_stdlib
    hardware_pwm
    hardware_i2c
    hardware_clocks
    hardware_gpio
    m
)
pico_enable_stdio_usb(tentacle_firmware 1)
pico_enable_stdio_uart(tentacle_firmware 0)
pico_add_extra_outputs(tentacle_firmware)


add_executable(scan_i2c
  scan_i2c.c
)
target_link_libraries(scan_i2c
  pico_stdlib
)
pico_enable_stdio_usb(scan_i2c 1)
pico_enable_stdio_uart(scan_i2c 0)
pico_add_extra_outputs(scan_i2c)


add_executable(test_imu
  test_imu.c
  imu.c
)
target_link_libraries(test_imu
  pico_stdlib
)
pico_enable_stdio_usb(test_imu 1)
pico_enable_stdio_uart(test_imu 0)
pico_add_extra_outputs(test_imu)


add_executable(test_curvature
  test_curvature.c
  sensor_read.c
  sensor_fusion.c
  imu.c
)
target_link_libraries(test_curvature
  pico_stdlib
  m
)
pico_enable_stdio_usb(test_curvature 1)
pico_enable_stdio_uart(test_curvature 0)
pico_add_extra_outputs(test_curvature)
