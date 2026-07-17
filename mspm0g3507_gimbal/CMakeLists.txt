cmake_minimum_required(VERSION 3.20)

project(mspm0g3507_gimbal LANGUAGES C ASM)

set(APP_TARGET ${PROJECT_NAME})
set(CMAKE_EXECUTABLE_SUFFIX ".out")

if(DEFINED ENV{MSPM0_SDK_ROOT} AND NOT "$ENV{MSPM0_SDK_ROOT}" STREQUAL "")
  set(MSPM0_SDK_ROOT "$ENV{MSPM0_SDK_ROOT}" CACHE PATH "MSPM0 SDK root")
else()
  set(MSPM0_SDK_ROOT "" CACHE PATH "MSPM0 SDK root")
endif()

if(NOT MSPM0_SDK_ROOT)
  foreach(candidate IN ITEMS
    "$ENV{HOME}/ti/mspm0_sdk_2_10_00_04"
    "$ENV{HOME}/ti/mspm0_sdk_2_10_00_04/mspm0_sdk_2_10_00_04"
    "$ENV{HOME}/ti/mspm0_sdk_2_07_00_05"
    "$ENV{HOME}/ti/mspm0_sdk_2_07_00_05/mspm0_sdk_2_07_00_05"
    "/opt/ti/mspm0_sdk"
  )
    if(EXISTS "${candidate}/.metadata/product.json")
      set(MSPM0_SDK_ROOT "${candidate}" CACHE PATH "MSPM0 SDK root" FORCE)
      break()
    endif()
  endforeach()
endif()

if(NOT MSPM0_SDK_ROOT OR NOT EXISTS "${MSPM0_SDK_ROOT}/.metadata/product.json")
  message(FATAL_ERROR "MSPM0 SDK not found. Set MSPM0_SDK_ROOT.")
endif()

file(GLOB_RECURSE startup_matches LIST_DIRECTORIES false
  "${MSPM0_SDK_ROOT}/source/ti/devices/msp/m0p/startup_system_files/gcc/startup_mspm0g350x_gcc.c")
list(GET startup_matches 0 MSPM0_STARTUP_FILE)

set(MSPM0_DRIVERLIB_A
  "${MSPM0_SDK_ROOT}/source/ti/driverlib/lib/gcc/m0p/mspm0g1x0x_g3x0x/driverlib.a")
set(MSPM0_LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/device_linker.lds")

set(FREERTOS_SOURCES
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/tasks.c
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/list.c
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/queue.c
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/portable/MemMang/heap_4.c
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/portable/GCC/ARM_CM0/port.c
  ${MSPM0_SDK_ROOT}/kernel/freertos/Source/portable/GCC/ARM_CM0/portasm.c
)

add_executable(${APP_TARGET}
  main.c
  ti_msp_dl_config.c
  ${MSPM0_STARTUP_FILE}
  ${FREERTOS_SOURCES}
  app/gimbal_app.c
  control/corner_stabilizer.c
  control/gimbal_motion.c
  protocol/car_turn_protocol.c
  protocol/k230_protocol.c
  sensors/mpu6050.c
  platform/mspm0g3507/drv_i2c.c
  platform/mspm0g3507/gimbal_board.c
  platform/mspm0g3507/mpu6050_bus.c
)

target_include_directories(${APP_TARGET} PRIVATE
  "${CMAKE_SOURCE_DIR}"
  "${CMAKE_SOURCE_DIR}/app"
  "${CMAKE_SOURCE_DIR}/config"
  "${CMAKE_SOURCE_DIR}/control"
  "${CMAKE_SOURCE_DIR}/protocol"
  "${CMAKE_SOURCE_DIR}/sensors"
  "${CMAKE_SOURCE_DIR}/platform/mspm0g3507"
  "${MSPM0_SDK_ROOT}/source"
  "${MSPM0_SDK_ROOT}/source/third_party/CMSIS/Core/Include"
  "${MSPM0_SDK_ROOT}/kernel/freertos/Source/include"
  "${MSPM0_SDK_ROOT}/kernel/freertos/Source/portable/GCC/ARM_CM0"
)

target_compile_definitions(${APP_TARGET} PRIVATE __MSPM0G3507__)
target_compile_options(${APP_TARGET} PRIVATE
  -mcpu=cortex-m0plus -mthumb
  -ffunction-sections -fdata-sections -fno-common
  -Wall -Wextra -Werror -Og -g2 -gdwarf-4
)
target_link_options(${APP_TARGET} PRIVATE
  -mcpu=cortex-m0plus -mthumb -nostartfiles
  -T${MSPM0_LINKER_SCRIPT}
  -Wl,-e,Reset_Handler -Wl,--gc-sections
  -Wl,-Map=${CMAKE_BINARY_DIR}/${APP_TARGET}.map
  --specs=nano.specs --specs=nosys.specs
)
target_link_libraries(${APP_TARGET} PRIVATE "${MSPM0_DRIVERLIB_A}" m)

find_program(ARM_SIZE arm-none-eabi-size REQUIRED)
find_program(ARM_OBJCOPY arm-none-eabi-objcopy REQUIRED)
add_custom_command(TARGET ${APP_TARGET} POST_BUILD
  COMMAND "${ARM_SIZE}" "$<TARGET_FILE:${APP_TARGET}>"
  COMMAND "${ARM_OBJCOPY}" -O ihex "$<TARGET_FILE:${APP_TARGET}>"
          "${CMAKE_BINARY_DIR}/${APP_TARGET}.hex"
  COMMAND "${ARM_OBJCOPY}" -O binary "$<TARGET_FILE:${APP_TARGET}>"
          "${CMAKE_BINARY_DIR}/${APP_TARGET}.bin"
  VERBATIM
)
