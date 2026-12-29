cmake_minimum_required(VERSION 3.25)

project(Vectors VERSION 1.0.0 LANGUAGES C CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(VectorsHelpers)

set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

option(VECTORS_BUILD_TESTS "Build Catch2 tests and register CTest tests" ON)
option(VECTORS_BUILD_EXAMPLES "Build per-phase example/check executables" ON)
option(VECTORS_BUILD_BENCHMARKS "Build the vectors_bench benchmark executable" ON)
option(VECTORS_BUILD_TOOLS "Build the tools snapshot file helper library" ON)
option(VECTORS_BUILD_SANDBOX "Build the OpenGL sandbox demo (Phase 3+)" ON)
option(VECTORS_ENABLE_SANITIZERS "Enable ASan/UBSan on project targets" OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

add_subdirectory(src)

if(VECTORS_BUILD_EXAMPLES OR VECTORS_BUILD_TESTS)
    enable_testing()
endif()

if(VECTORS_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(VECTORS_BUILD_TOOLS)
    add_subdirectory(tools)
endif()

if(VECTORS_BUILD_TESTS)
    add_subdirectory(tests)
endif()

if(VECTORS_BUILD_SANDBOX)
    add_subdirectory(sandbox)
endif()

if(VECTORS_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()
