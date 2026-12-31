add_executable(unittest_general
  auto_diff.cpp
  batch_statistics.cpp
  block_ordering_tests.cpp
  graph_io.cpp
  graph_io_dynamic.cpp
  graph_operations.cpp
  incomplete_edges.cpp
  block_solver_tests.cpp
  clear_and_redo.cpp
  base_fixed_sized_edge.cpp
  edge_jacobians.cpp
  robust_kernel_tests.cpp
  sparse_block_matrix.cpp
  type_traits_tests.cpp
  levenberg_tests.cpp
  evaluate.cpp
  optimization_basics.cpp
  partially_initialize.cpp
  cache_tests.cpp
)
target_link_libraries(unittest_general unittest_helper)
target_link_libraries(unittest_general types_slam3d types_slam2d types_data)
create_test(unittest_general)
