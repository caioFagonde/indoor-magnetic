cmake_minimum_required(VERSION 3.20)
project(MAINS_ANDROID LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Auto-detect modern ARM64 SIMD
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    add_compile_definitions(MAINS_NEON=1)
    set(ARM_ARCH_FLAGS "-march=armv8-a+simd")
endif()

# Set aggressive optimization flags
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -ffast-math -fno-exceptions -fno-rtti")

# Include paths
include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

# Compile standard MAINS core system
add_library(mains STATIC
    src/ekf.cpp
    src/mag_gradient.cpp
    src/particle_filter.cpp
    src/gpr_map.cpp
    src/mains_system.cpp
)

# Generate Shared library for Android integration
add_library(mains_native SHARED
    mains_jni.cpp
)

# Link against Android System Log
find_library(log-lib log)

target_link_libraries(mains_native
    mains
    ${log-lib}
)
