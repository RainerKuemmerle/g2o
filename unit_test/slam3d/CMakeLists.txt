set(UNITTEST_SLAM3D_SRC
  jacobians_slam3d.cpp
  evaluate_slam3d.cpp
  mappings_slam3d.cpp
  orthogonal_matrix.cpp
  optimization_slam3d.cpp
  slam3d_basic_tests.cpp
)
if (TARGET types_slam3d_addons)
  list(APPEND UNITTEST_SLAM3D_SRC edge_se3_line_tests.cpp)
endif()

add_executable(unittest_slam3d ${UNITTEST_SLAM3D_SRC})
target_link_libraries(unittest_slam3d unittest_helper types_slam3d)
if (TARGET types_slam3d_addons)
  target_link_libraries(unittest_slam3d types_slam3d_addons)
endif()
create_test(unittest_slam3d)
