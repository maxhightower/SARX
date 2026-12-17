# Minimal out-of-tree consumer of the SARX runtime library (gate S1-B).
#   cmake -S examples/minimal_consumer -B build-consumer && cmake --build build-consumer
#   ./build-consumer/sarx_minimal_consumer <repo>/assets/anatomy/quaternius_humanoid.json
cmake_minimum_required(VERSION 3.20)
project(sarx_minimal_consumer LANGUAGES CXX)
set(SARX_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
set(SARX_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../.. sarx)
add_executable(sarx_minimal_consumer main.cpp)
target_link_libraries(sarx_minimal_consumer PRIVATE sarx)
target_compile_features(sarx_minimal_consumer PRIVATE cxx_std_20)
