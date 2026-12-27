cmake_minimum_required(VERSION 3.16)

if(NOT CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE MinSizeRel)
endif()

project(rover_motor_ctrl C ASM)

set(HAL ${CMAKE_SOURCE_DIR}/drivers/stm32f3xx_hal_driver)

add_executable(${PROJECT_NAME}.elf
  Core/startup_stm32f303xe.s
  Core/Src/system_stm32f3xx.c
  Core/Src/main.c
  Core/Src/clock.c
  Core/Src/motor.c
  Core/Src/encoder.c
  Core/Src/control.c
  Core/Src/link.c
  Core/Src/estop.c
  Core/Src/ultrasonic.c
  Core/Src/stm32f3xx_it.c
  ${HAL}/Src/stm32f3xx_hal.c
  ${HAL}/Src/stm32f3xx_hal_cortex.c
  ${HAL}/Src/stm32f3xx_hal_rcc.c
  ${HAL}/Src/stm32f3xx_hal_rcc_ex.c
  ${HAL}/Src/stm32f3xx_hal_gpio.c
  ${HAL}/Src/stm32f3xx_hal_dma.c
  ${HAL}/Src/stm32f3xx_hal_flash.c
  ${HAL}/Src/stm32f3xx_hal_flash_ex.c
  ${HAL}/Src/stm32f3xx_hal_pwr.c
  ${HAL}/Src/stm32f3xx_hal_pwr_ex.c
  ${HAL}/Src/stm32f3xx_hal_tim.c
  ${HAL}/Src/stm32f3xx_hal_tim_ex.c
  ${HAL}/Src/stm32f3xx_hal_uart.c
  ${HAL}/Src/stm32f3xx_hal_uart_ex.c
  ${HAL}/Src/stm32f3xx_hal_iwdg.c
)

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE STM32F303xE USE_HAL_DRIVER)
# Bench build only: cmake -B build-bench -DBENCH_NO_ESTOP=ON  (ignores the PC10 E-stop input)
option(BENCH_NO_ESTOP "Disable the external E-stop input (bench testing only)" OFF)
if(BENCH_NO_ESTOP)
  target_compile_definitions(${PROJECT_NAME}.elf PRIVATE ESTOP_EXTERNAL_ENABLED=0)
endif()
target_include_directories(${PROJECT_NAME}.elf PRIVATE
  Core/Inc
  ${HAL}/Inc
  ${CMAKE_SOURCE_DIR}/drivers/cmsis_device_f3/Include
  ${CMAKE_SOURCE_DIR}/drivers/CMSIS_5/CMSIS/Core/Include
)
# HAL sources are third-party: don't drown our own warnings in theirs
set_source_files_properties(
  ${HAL}/Src/stm32f3xx_hal_uart.c ${HAL}/Src/stm32f3xx_hal_tim.c
  ${HAL}/Src/stm32f3xx_hal_rcc.c  ${HAL}/Src/stm32f3xx_hal_dma.c
  PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter")

target_link_options(${PROJECT_NAME}.elf PRIVATE
  -T${CMAKE_SOURCE_DIR}/STM32F303RETx_FLASH.ld
  -Wl,-Map=${PROJECT_NAME}.map)
target_link_libraries(${PROJECT_NAME}.elf PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_NAME}.bin
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}.elf>)

add_custom_target(flash
  COMMAND st-flash --reset write ${PROJECT_NAME}.bin 0x08000000
  DEPENDS ${PROJECT_NAME}.elf)
