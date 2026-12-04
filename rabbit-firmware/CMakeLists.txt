# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(rabbit-firmware C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(rabbit-firmware src/rabbit-firmware.cpp src/i2c.cpp src/drivers/imu.cpp src/drivers/servo.cpp src/drivers/winder.cpp src/drivers/sear.cpp src/drivers/switch.cpp
    src/estimator.cpp src/drivers/battery.cpp src/drivers/pca9685.cpp src/drivers/face_servo.cpp)

pico_set_program_name(rabbit-firmware "rabbit-firmware")
pico_set_program_version(rabbit-firmware "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(rabbit-firmware 0)
pico_enable_stdio_usb(rabbit-firmware 1)  # the Pi talks to us over USB serial

# Add the standard library to the build
target_link_libraries(rabbit-firmware
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(rabbit-firmware PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}/include
)

# Add any user requested libraries
target_link_libraries(rabbit-firmware 
        hardware_i2c
        hardware_pwm
        hardware_adc
        )

pico_add_extra_outputs(rabbit-firmware)

# Servo + switch calibration tool: flash build/rabbit-calibrate.uf2 instead of the main firmware.
add_executable(rabbit-calibrate src/calibrate.cpp src/i2c.cpp src/drivers/servo.cpp
    src/drivers/switch.cpp src/drivers/pca9685.cpp)
pico_enable_stdio_uart(rabbit-calibrate 0)
pico_enable_stdio_usb(rabbit-calibrate 1)
target_include_directories(rabbit-calibrate PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(rabbit-calibrate pico_stdlib hardware_i2c hardware_pwm)
pico_add_extra_outputs(rabbit-calibrate)

# Independent USB IMU diagnostic on GP12/GP13; no motor outputs.
add_executable(rabbit-imu-test src/imu_test.cpp)
pico_set_program_name(rabbit-imu-test "rabbit-imu-test")
pico_enable_stdio_uart(rabbit-imu-test 0)
pico_enable_stdio_usb(rabbit-imu-test 1)
target_link_libraries(rabbit-imu-test pico_stdlib hardware_i2c)
target_include_directories(rabbit-imu-test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
pico_add_extra_outputs(rabbit-imu-test)

add_executable(rabbit-imu-servo src/imu_servo.cpp src/drivers/servo.cpp)
pico_set_program_name(rabbit-imu-servo "rabbit-imu-servo")
pico_enable_stdio_uart(rabbit-imu-servo 0)
pico_enable_stdio_usb(rabbit-imu-servo 1)
target_include_directories(rabbit-imu-servo PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(rabbit-imu-servo pico_stdlib hardware_i2c hardware_pwm)
pico_add_extra_outputs(rabbit-imu-servo)

add_executable(rabbit-servo-test src/servo_test.cpp src/drivers/servo.cpp)
pico_set_program_name(rabbit-servo-test "rabbit-servo-test")
pico_enable_stdio_uart(rabbit-servo-test 0)
pico_enable_stdio_usb(rabbit-servo-test 1)
target_include_directories(rabbit-servo-test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(rabbit-servo-test pico_stdlib hardware_pwm)
pico_add_extra_outputs(rabbit-servo-test)

add_executable(rabbit-ear-test src/ear_servo_test.cpp src/drivers/servo.cpp)
pico_set_program_name(rabbit-ear-test "rabbit-ear-test")
pico_enable_stdio_uart(rabbit-ear-test 0)
pico_enable_stdio_usb(rabbit-ear-test 1)
target_include_directories(rabbit-ear-test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(rabbit-ear-test pico_stdlib hardware_pwm)
pico_add_extra_outputs(rabbit-ear-test)

add_executable(rabbit-imu-level-test src/imu_level_test.cpp src/drivers/servo.cpp)
pico_set_binary_type(rabbit-imu-level-test default)
pico_set_program_name(rabbit-imu-level-test "rabbit-imu-level-test")
pico_enable_stdio_uart(rabbit-imu-level-test 0)
pico_enable_stdio_usb(rabbit-imu-level-test 1)
target_include_directories(rabbit-imu-level-test PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include)
target_link_libraries(rabbit-imu-level-test pico_stdlib hardware_i2c hardware_pwm)
pico_add_extra_outputs(rabbit-imu-level-test)

