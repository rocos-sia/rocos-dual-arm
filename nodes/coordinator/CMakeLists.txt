rocos_generate_idl(robot_types FILES ../../protocols/robot/v2/WholeBody.idl)
add_library(robot_core scheduler.cpp link.cpp settings.cpp)
target_link_libraries(robot_core PRIVATE hand_backend yaml-cpp)
file(GLOB_RECURSE profiles CONFIGURE_DEPENDS RELATIVE ${PROJECT_SOURCE_DIR}/config ${PROJECT_SOURCE_DIR}/config/*.yaml)
foreach(profile IN LISTS profiles)
    configure_file(${PROJECT_SOURCE_DIR}/config/${profile} ${CMAKE_BINARY_DIR}/share/rocos_robot/${profile} COPYONLY)
endforeach()
target_link_libraries(robot_core PUBLIC robot_types device_runtime)
target_include_directories(robot_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic)
add_executable(rocos_coordinator main.cpp)
target_link_libraries(rocos_coordinator PRIVATE robot_core)
set_target_properties(rocos_coordinator PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/nodes)

add_library(robot_sdk ../../sdk/robot.cpp)
add_library(rocos::robot ALIAS robot_sdk)
target_include_directories(robot_sdk PUBLIC $<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/sdk/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}> PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(robot_sdk PUBLIC robot_types PRIVATE device_runtime)
target_compile_options(robot_sdk PRIVATE -Wall -Wextra -Wpedantic)

option(ROCOS_BUILD_ROBOT_PYTHON "Build the RobotClient Python extension" ON)
if(ROCOS_BUILD_ROBOT_PYTHON)
    find_package(Python3 COMPONENTS Interpreter Development.Module REQUIRED)
    find_package(pybind11 CONFIG REQUIRED)
    set_target_properties(robot_sdk device_runtime rocos_comm PROPERTIES POSITION_INDEPENDENT_CODE ON)
    pybind11_add_module(_rocos_robot NO_EXTRAS ../../sdk/python/bindings.cpp)
    target_link_libraries(_rocos_robot PRIVATE robot_sdk)
    set_target_properties(_rocos_robot PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/python)
    configure_file(../../sdk/python/rocos_robot.py ${CMAKE_BINARY_DIR}/python/rocos_robot.py COPYONLY)
endif()
add_executable(rocos_robot_stream ../../examples/robot_control/stream.cpp)
target_link_libraries(rocos_robot_stream PRIVATE rocos::robot)
set_target_properties(rocos_robot_stream PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/nodes)

if(BUILD_TESTING)
    add_executable(robot_wakeup_test ../../tests/robot_wakeup.cpp)
    target_link_libraries(robot_wakeup_test PRIVATE rocos::robot device_runtime)
    add_test(NAME robot_wakeup COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/robot_wakeup.py
        $<TARGET_FILE:rocos_coordinator> $<TARGET_FILE:rocos_hand_node> $<TARGET_FILE:robot_wakeup_test>)
    set_tests_properties(robot_wakeup PROPERTIES TIMEOUT 25)
    add_executable(robot_scheduler_test ../../tests/robot_scheduler.cpp)
    target_link_libraries(robot_scheduler_test PRIVATE robot_core)
    add_test(NAME robot_scheduler COMMAND robot_scheduler_test
        ${CMAKE_BINARY_DIR}/share/rocos_robot/coordinator.yaml)
endif()

if(BUILD_TESTING AND ROCOS_BUILD_ROBOT_PYTHON)
    add_test(NAME robot_process COMMAND ${CMAKE_COMMAND} -E env
        PYTHONPATH=${CMAKE_BINARY_DIR}/python ${Python3_EXECUTABLE}
        ${PROJECT_SOURCE_DIR}/tests/robot_process.py $<TARGET_FILE_DIR:rocos_hand_node>)
    set_tests_properties(robot_process PROPERTIES TIMEOUT 65)
endif()

set_target_properties(robot_sdk PROPERTIES EXPORT_NAME robot)
set_target_properties(rocos_hands_sdk PROPERTIES EXPORT_NAME hands)
set(robot_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/rocos_robot)
install(TARGETS robot_sdk rocos_hands_sdk device_runtime robot_types device_types
        EXPORT rocos_robotTargets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(EXPORT rocos_robotTargets NAMESPACE rocos:: DESTINATION ${robot_cmake_dir})
install(DIRECTORY ${PROJECT_SOURCE_DIR}/sdk/include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
foreach(t IN ITEMS robot_types device_types)
    install(DIRECTORY ${${t}_GENERATED_DIR}/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/${t}
            FILES_MATCHING PATTERN "*.hpp" PATTERN "*.ipp")
endforeach()
configure_package_config_file(${PROJECT_SOURCE_DIR}/cmake/rocos_robotConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfig.cmake INSTALL_DESTINATION ${robot_cmake_dir})
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfigVersion.cmake
    VERSION 2.0.0 COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/rocos_robotConfigVersion.cmake DESTINATION ${robot_cmake_dir})
install(TARGETS rocos_coordinator rocos_hand_node RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
if(TARGET rocos_dual_arm_node)
    install(TARGETS rocos_dual_arm_node RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
install(DIRECTORY ${PROJECT_SOURCE_DIR}/config/ DESTINATION share/rocos_robot FILES_MATCHING PATTERN "*.yaml")
if(ROCOS_BUILD_ROBOT_PYTHON)
    set(python_dir ${CMAKE_INSTALL_LIBDIR}/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages)
    install(TARGETS _rocos_robot LIBRARY DESTINATION ${python_dir})
    install(FILES ${PROJECT_SOURCE_DIR}/sdk/python/rocos_robot.py DESTINATION ${python_dir})
endif()

if(BUILD_TESTING AND ROCOS_BUILD_ROBOT_PYTHON)
    foreach(scenario IN ITEMS profiles network)
        add_test(NAME robot_${scenario} COMMAND ${CMAKE_COMMAND} -E env
            PYTHONPATH=${CMAKE_BINARY_DIR}/python ${Python3_EXECUTABLE}
            ${PROJECT_SOURCE_DIR}/tests/robot_${scenario}.py $<TARGET_FILE_DIR:rocos_hand_node>)
        set_tests_properties(robot_${scenario} PROPERTIES TIMEOUT 65)
    endforeach()
    set_tests_properties(robot_network PROPERTIES SKIP_RETURN_CODE 77)
    add_test(NAME robot_install COMMAND ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tests/robot_install.py
            ${CMAKE_BINARY_DIR} ${ROCOS_DEPENDENCY_PREFIX})
    set_tests_properties(robot_install PROPERTIES TIMEOUT 100)
endif()
