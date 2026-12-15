cmake_minimum_required(VERSION 3.16)
project(stm32_industrial_actuator_fw LANGUAGES C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_library(actuator_fw STATIC
    src/pid_controller.c
    src/actuator_fsm.c
    src/ring_buffer.c
    src/modbus_rtu.c
    src/nvm_store.c
    src/actuator_modbus_map.c
    src/actuator_app.c
    src/hal_stm32_port.c
)

target_include_directories(actuator_fw PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(actuator_fw PRIVATE
    -Wall
    -Wextra
    -Werror
)

target_link_libraries(actuator_fw PUBLIC m)

enable_testing()

add_executable(test_runner
    tests/test_runner.c
)

target_link_libraries(test_runner PRIVATE actuator_fw)
target_compile_options(test_runner PRIVATE
    -Wall
    -Wextra
    -Werror
)

add_test(NAME actuator_unit_tests COMMAND test_runner)

add_executable(sil_runner
    sim/valve_plant.c
    sim/sil_runner.c
)
target_include_directories(sil_runner PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/sim
)
target_link_libraries(sil_runner PRIVATE actuator_fw)
target_compile_options(sil_runner PRIVATE
    -Wall
    -Wextra
    -Werror
)
add_test(NAME actuator_sil_physics COMMAND sil_runner)
