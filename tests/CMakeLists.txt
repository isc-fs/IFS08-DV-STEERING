cmake_minimum_required(VERSION 3.22)

#
# Native (host) unit tests for the pure-software parts of the firmware:
# CAN protocol packing/parsing, LWS frame parsing, the angle-limit /
# divergence safety logic, and the stepper acceleration algorithm.
#
# This is a standalone project (own compiler, not arm-none-eabi-gcc) so it
# builds with whatever C compiler is on the host. It is NOT part of the
# firmware build in the repo root CMakeLists.txt / CMakePresets.json.
#
# Usage:
#   cmake -S tests -B tests/build
#   cmake --build tests/build
#   ctest --test-dir tests/build --output-on-failure
#

project(direccion_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

enable_testing()

set(REPO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# comunicacion_direccion.h and stepper.h live in Core/Inc right next to the
# real CubeMX-generated main.h, and use #include "main.h" (quoted). Quoted
# includes always check the includer's own directory first, before any -I
# path — so pointing -I at Core/Inc directly would pull in the real main.h
# no matter the include order. Instead, stage verbatim copies of just the
# headers tests need into a directory that does NOT contain main.h, so the
# quoted lookup falls through to fakes/main.h via the include path below.
set(STAGE_DIR ${CMAKE_CURRENT_BINARY_DIR}/staged_inc)
file(MAKE_DIRECTORY ${STAGE_DIR})
foreach(hdr comunicacion_direccion.h lws_sensor.h stepper.h direccion_control.h calibracion.h cal_storage.h)
    configure_file(${REPO_ROOT}/Core/Inc/${hdr} ${STAGE_DIR}/${hdr} COPYONLY)
endforeach()

set(FAKE_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/fakes
    ${STAGE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/support
)

add_library(hal_fakes STATIC fakes/hal_fakes.c)
target_include_directories(hal_fakes PUBLIC ${FAKE_INCLUDE_DIRS})

function(add_direccion_test name)
    add_executable(${name} ${ARGN})
    target_include_directories(${name} PRIVATE ${FAKE_INCLUDE_DIRS})
    target_link_libraries(${name} PRIVATE hal_fakes)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

add_direccion_test(test_comunicacion_direccion
    test_comunicacion_direccion.c
    ${REPO_ROOT}/Core/Src/comunicacion_direccion.c
)

add_direccion_test(test_lws_sensor
    test_lws_sensor.c
    ${REPO_ROOT}/Core/Src/lws_sensor.c
)

add_direccion_test(test_stepper
    test_stepper.c
    ${REPO_ROOT}/Core/Src/stepper.c
)

add_executable(test_direccion_control
    test_direccion_control.c
    ${REPO_ROOT}/Core/Src/direccion_control.c
    ${REPO_ROOT}/Core/Src/lws_sensor.c
    fakes/fake_stepper.c
)
target_include_directories(test_direccion_control PRIVATE ${FAKE_INCLUDE_DIRS})
target_link_libraries(test_direccion_control PRIVATE hal_fakes)
add_test(NAME test_direccion_control COMMAND test_direccion_control)

add_executable(test_calibracion
    test_calibracion.c
    ${REPO_ROOT}/Core/Src/calibracion.c
    ${REPO_ROOT}/Core/Src/direccion_control.c
    ${REPO_ROOT}/Core/Src/lws_sensor.c
    fakes/fake_stepper.c
)
target_include_directories(test_calibracion PRIVATE ${FAKE_INCLUDE_DIRS})
target_link_libraries(test_calibracion PRIVATE hal_fakes)
add_test(NAME test_calibracion COMMAND test_calibracion)
