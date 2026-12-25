cmake_minimum_required(VERSION 3.16)
project(rh56e2_socketcan LANGUAGES CXX)

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(FATAL_ERROR "RH56E2 SocketCAN requires Linux")
endif()

find_package(Threads REQUIRED)
add_library(rh56e2_driver STATIC src/rh56e2.cpp src/socket_can.cpp)
target_include_directories(rh56e2_driver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(rh56e2_driver PUBLIC cxx_std_17)
target_link_libraries(rh56e2_driver PRIVATE Threads::Threads)

add_executable(rh56e2 src/main.cpp)
target_link_libraries(rh56e2 PRIVATE rh56e2_driver)

include(CTest)
if(BUILD_TESTING)
    add_executable(rh56e2_protocol_test tests/protocol_test.cpp)
    target_link_libraries(rh56e2_protocol_test PRIVATE rh56e2_driver)
    add_test(NAME protocol COMMAND rh56e2_protocol_test)
    add_test(NAME cli COMMAND ${CMAKE_COMMAND}
        -DCLI=$<TARGET_FILE:rh56e2> -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/cli_test.cmake)
endif()
