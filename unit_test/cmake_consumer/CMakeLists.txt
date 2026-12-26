# Stand-alone project which verifies that an installed g2o can be used via
# find_package(g2o). Not part of the regular build, see the CI configuration.
cmake_minimum_required(VERSION 3.15...3.27)
# C is required by the package of CHOLMOD if g2o is built as static library
project(g2o_consumer LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(g2o REQUIRED)

add_executable(g2o_consumer main.cpp)
target_link_libraries(g2o_consumer PRIVATE g2o::core g2o::solver_eigen g2o::types_slam2d)

enable_testing()
add_test(NAME g2o_consumer COMMAND g2o_consumer)
