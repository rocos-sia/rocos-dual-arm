rocos_generate_idl(device_types FILES ../protocols/device/v2/Device.idl)
add_library(device_runtime common/runtime.cpp)
target_include_directories(device_runtime PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/common>)
target_link_libraries(device_runtime PUBLIC rocos_comm::rocos_comm device_types)
target_compile_options(device_runtime PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    add_executable(rocos_mock_hand ../tests/fixtures/mock_hand.cpp)
    target_link_libraries(rocos_mock_hand PRIVATE device_runtime)
endif()
add_executable(rocos_device_client ../examples/devices/client.cpp)
target_link_libraries(rocos_device_client PRIVATE device_runtime)

if(ROCOS_BUILD_DUAL_ARM_NODE)
    find_package(CURL REQUIRED)
    find_package(rocos_dualarm CONFIG REQUIRED)
    add_executable(rocos_dual_arm_node dual_arm/main.cpp)
    target_link_libraries(rocos_dual_arm_node PRIVATE device_runtime rocos::dualarm CURL::libcurl)
endif()

if(BUILD_TESTING)
    add_executable(device_unit ../tests/device_unit.cpp)
    target_link_libraries(device_unit PRIVATE device_runtime)
    add_test(NAME device_unit COMMAND device_unit)
    add_test(NAME device_process COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tests/device_process.py
        $<TARGET_FILE:rocos_mock_hand> $<TARGET_FILE:rocos_device_client>)
    set_tests_properties(device_unit device_process PROPERTIES TIMEOUT 75)
endif()

if(ROCOS_BUILD_DEVICES)
    find_package(yaml-cpp REQUIRED)
    set(RH_DIR ${PROJECT_SOURCE_DIR}/drivers/hands/rh56e2/src)
    add_library(hand_backend hand/config.cpp hand/backend.cpp hand/bus.cpp hand/simulation.cpp
        ${RH_DIR}/socket_can.cpp ${RH_DIR}/rh56e2.cpp)
    target_include_directories(hand_backend PUBLIC hand PRIVATE ${RH_DIR})
    target_link_libraries(hand_backend PUBLIC device_runtime PRIVATE yaml-cpp)
    target_compile_options(hand_backend PRIVATE -Wall -Wextra -Wpedantic)
    add_executable(rocos_hand_node hand/node.cpp)
    target_link_libraries(rocos_hand_node PRIVATE hand_backend)
endif()
add_library(rocos_hands_sdk ../sdk/hands.cpp)
add_library(rocos::hands ALIAS rocos_hands_sdk)
target_include_directories(rocos_hands_sdk PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/sdk/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(rocos_hands_sdk PUBLIC device_runtime)
target_compile_options(rocos_hands_sdk PRIVATE -Wall -Wextra -Wpedantic)
add_executable(rocos_hands ../examples/devices/hands.cpp)
target_link_libraries(rocos_hands PRIVATE rocos::hands)
if(ROCOS_BUILD_DEVICES AND BUILD_TESTING)
    add_executable(hand_backend_test ../tests/hand_backend.cpp)
    target_include_directories(hand_backend_test PRIVATE ${RH_DIR})
    target_link_libraries(hand_backend_test PRIVATE hand_backend rocos::hands)
    add_test(NAME hand_backend COMMAND hand_backend_test
        ${PROJECT_SOURCE_DIR}/config/devices/l20_left.yaml
        ${PROJECT_SOURCE_DIR}/config/devices/rh56e2_right.yaml)
    add_test(NAME hand_process COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tests/hand_process.py $<TARGET_FILE_DIR:rocos_hand_node>)
    add_test(NAME hand_slow_trace COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tests/slow_trace.py $<TARGET_FILE_DIR:rocos_hand_node>)
    set_tests_properties(hand_process hand_slow_trace hand_backend PROPERTIES TIMEOUT 65)

    add_executable(hand_vcan_test ../tests/hand_vcan.cpp)
    target_include_directories(hand_vcan_test PRIVATE ${RH_DIR})
    target_link_libraries(hand_vcan_test PRIVATE hand_backend)
    add_test(NAME hand_vcan COMMAND ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tests/hand_vcan.py $<TARGET_FILE:hand_vcan_test>)
    set_tests_properties(hand_vcan PROPERTIES TIMEOUT 15 SKIP_RETURN_CODE 77)
endif()

if(ROCOS_BUILD_DEVICES)
    add_subdirectory(coordinator)
endif()
