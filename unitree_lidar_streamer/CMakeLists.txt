cmake_minimum_required(VERSION 3.0)

project(unitree_lidar_streamer)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Build the Livox SDK
add_subdirectory(Livox-SDK2)

# Define your executable
set(PROJECT_NAME unitree_lidar_streamer)
add_executable(${PROJECT_NAME}
    main.cpp
    LidarStreamer.h
)

# Include directories
target_include_directories(${PROJECT_NAME}
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/Livox-SDK2/include
)

# Link against the Livox SDK static library
target_link_libraries(${PROJECT_NAME}
    PUBLIC
    livox_lidar_sdk_static
)

# If on Unix/Linux, ensure pthread is linked
if(UNIX)
    target_link_libraries(${PROJECT_NAME}
        PUBLIC
        pthread
    )
endif(UNIX)