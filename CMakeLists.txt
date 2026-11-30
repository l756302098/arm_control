cmake_minimum_required(VERSION 3.16)
project(aubo_sdk)
set(CMAKE_CXX_STANDARD 17)

include(aubo_sdk/lib/cmake/aubo_sdk/aubo_sdkConfig.cmake)

find_package(Eigen3 REQUIRED)

# aubo_sdk::aubo_sdk
set(AUBO_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/aubo_sdk")

# custom dep libraries
set(COMMON_LIBS
    Eigen3::Eigen
    ${AUBO_SDK_DIR}/lib/libaubo_sdk.so
)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include
    ${AUBO_SDK_DIR}/include
)

add_executable(aubo_math src/aubo_math.cpp)
target_link_libraries(aubo_math ${COMMON_LIBS})

add_executable(aubo_replay
    src/aubo_replay.cpp
    src/replay_config.cpp
    src/waypoint_csv.cpp
    src/aubo_plugin.cpp
    src/aubo_plugin_motion.cpp
    src/log.c
)
target_include_directories(aubo_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(aubo_replay ${COMMON_LIBS} pthread)
set_target_properties(aubo_replay PROPERTIES BUILD_RPATH "${AUBO_SDK_DIR}/lib")

include(CTest)
if(BUILD_TESTING)
    add_executable(replay_input_test
        tests/replay_input_test.cpp
        src/replay_config.cpp
        src/waypoint_csv.cpp
    )
    target_link_libraries(replay_input_test pthread)
    add_test(NAME replay_input COMMAND replay_input_test
        ${CMAKE_CURRENT_SOURCE_DIR}/config/waypoints-is25.csv)
endif()

# Install configuration
# Set installation prefix
if(CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    set(CMAKE_INSTALL_PREFIX "${CMAKE_CURRENT_BINARY_DIR}/install" CACHE PATH "Installation directory" FORCE)
endif()

# Install executable
install(TARGETS aubo_math aubo_replay
    RUNTIME DESTINATION bin
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
)

# Install project configuration files, including the waypoint CSV.
install(DIRECTORY config/
    DESTINATION config
)

# Ship operator instructions at the root of the install tree.
install(FILES INSTALL_README.md DESTINATION . RENAME README.md)

# Install header files
install(DIRECTORY include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

# Install aubo_sdk headers
install(DIRECTORY ${AUBO_SDK_DIR}/include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

# Install aubo_sdk libraries
install(DIRECTORY ${AUBO_SDK_DIR}/lib/
    DESTINATION lib
    FILES_MATCHING PATTERN "*.so" PATTERN "*.so.*"
)

# Install cmake config files if they exist
install(DIRECTORY ${AUBO_SDK_DIR}/lib/cmake/
    DESTINATION lib/cmake
)
