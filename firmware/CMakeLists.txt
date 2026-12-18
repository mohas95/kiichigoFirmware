# kiichigo board firmware: an application of the kiichigo_motion library.

add_executable(kiichigoFirmware
    main.cpp
)

pico_set_program_name(kiichigoFirmware "kiichigoFirmware")
pico_set_program_version(kiichigoFirmware "${PROJECT_VERSION}")   # from project() in the top CMakeLists.txt
pico_set_program_url(kiichigoFirmware "https://github.com/mohas95/kiichigoMotion")

# USB CDC carries the binary protocol; UART stdio is off (GPIO 0/1 drive the z driver).
pico_enable_stdio_uart(kiichigoFirmware 0)
pico_enable_stdio_usb(kiichigoFirmware 1)

target_link_libraries(kiichigoFirmware
    kiichigo_motion
    hardware_pwm
)

target_compile_options(kiichigoFirmware PRIVATE -Wall -Wextra -Wno-unused-parameter)

pico_add_extra_outputs(kiichigoFirmware)
