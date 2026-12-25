cmake_minimum_required(VERSION 3.22)
project(foc_quad LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_MESSAGE_LOG_LEVEL WARNING)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register loader)
find_package(gz-physics7 REQUIRED COMPONENTS sdf)
find_package(gz-math7 REQUIRED COMPONENTS eigen3)
find_package(Threads REQUIRED)

set(CORE firmware/Src/foc_core.c)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/${CORE}" hash)
if(NOT hash STREQUAL "dbd8a61257f549019a2bf36894eb862d68ff18e32139e727d3d51450d0543e0c")
  message(FATAL_ERROR "FOC core differs from the tested source")
endif()
# Four different inodes, four independent sets of static variables/registers.
add_library(engine OBJECT ${CORE} firmware/Src/foc_dshot.c
  sil/plant_c.c sil/sim_bridge.c sil/virtual_stm32.c)
target_include_directories(engine PRIVATE firmware/Inc sil)
target_compile_definitions(engine PRIVATE HOST_BUILD)
target_compile_options(engine PRIVATE -O3 -Wall)
foreach(m RANGE 0 3)
  add_library(foc_sim_${m} SHARED $<TARGET_OBJECTS:engine>)
  target_link_libraries(foc_sim_${m} PRIVATE m)
  target_link_options(foc_sim_${m} PRIVATE -Wl,-Bsymbolic)
  set_target_properties(foc_sim_${m} PROPERTIES PREFIX ""
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
  configure_file(tests/reference/stock.so legacy/bin/foc_sim_${m}.so COPYONLY)
endforeach()

add_executable(reference tests/legacy.c tests/reference/drone_body.c)
target_include_directories(reference PRIVATE firmware/Inc tests/reference)
target_compile_options(reference PRIVATE -O3 -Wall -DHOST_BUILD)
target_link_libraries(reference PRIVATE m dl)

add_library(motorbank STATIC sitl/src/propulsion.c sitl/src/io.c
  sitl/src/hardware_rc.c sitl/src/rc_thread.c sitl/src/logger.c)
target_include_directories(motorbank PUBLIC sitl/inc PRIVATE firmware/Inc sil)
target_compile_options(motorbank PRIVATE -Wall -Wextra)
target_link_libraries(motorbank PUBLIC m dl Threads::Threads)
add_library(foc_quad SHARED sitl/src/system.cc)
target_include_directories(foc_quad PRIVATE tests)
target_compile_options(foc_quad PRIVATE -Wall -Wextra)
target_link_libraries(foc_quad PRIVATE gz-sim8::gz-sim8 gz-plugin2::register
  gz-physics7::gz-physics7 gz-physics7::sdf gz-math7::eigen3 gz-plugin2::loader
  motorbank Threads::Threads)

add_library(foc_view SHARED sitl/src/view.cc)
target_include_directories(foc_view PRIVATE sitl/inc)
target_compile_options(foc_view PRIVATE -Wall -Wextra)
target_link_libraries(foc_view PRIVATE gz-sim8::gz-sim8 gz-plugin2::register)

add_executable(reference_flight tests/legacy_flight.c tests/reference/drone_body.c
  sitl/src/io.c sitl/src/rc_thread.c sitl/src/hardware_rc.c)
target_include_directories(reference_flight PRIVATE firmware/Inc tests/reference sitl/inc)
target_compile_options(reference_flight PRIVATE -O3 -Wall -DHOST_BUILD)
target_link_libraries(reference_flight PRIVATE m dl Threads::Threads)

add_executable(test_radio tests/radio.c sitl/src/rc_thread.c)
target_include_directories(test_radio PRIVATE sitl/inc)
target_compile_options(test_radio PRIVATE -Wall -Wextra)
target_link_libraries(test_radio PRIVATE Threads::Threads)

add_executable(test_load tests/test_load.c sil/plant_c.c)
target_include_directories(test_load PRIVATE sil)
target_compile_options(test_load PRIVATE -Wall -Wextra)
target_link_libraries(test_load PRIVATE m)
