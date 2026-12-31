add_executable(unittest_slam2d
  edge_line2d_tests.cpp
  mappings_se2.cpp
  jacobians_slam2d.cpp
  evaluate_slam2d.cpp
  optimization_slam2d_schur.cpp
  slam2d_basic_tests.cpp
  solve_direct_slam2d.cpp
)
target_link_libraries(unittest_slam2d unittest_helper types_slam2d_addons types_slam2d)
create_test(unittest_slam2d)
