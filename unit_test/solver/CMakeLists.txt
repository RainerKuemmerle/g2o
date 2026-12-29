set(UNITTEST_SOLVER_SRC
  sparse_system_helper.cpp sparse_system_helper.h
  allocate_algorithm_test.cpp
  block_cholesky_algorithms_test.cpp
  linear_solver_test.cpp
  linear_solver_block_cholesky_test.cpp
  structure_only_solver_test.cpp)

if (TARGET solver_slam2d_linear)
  list(APPEND UNITTEST_SOLVER_SRC solver_slam2d_linear_test.cpp)
endif()
if (G2O_BUILD_SLAM2D_TYPES)
  list(APPEND UNITTEST_SOLVER_SRC robustness_test.cpp)
endif()

add_executable(unittest_solver
  ${UNITTEST_SOLVER_SRC}
)

# setting up linking of the test based on the available solvers
set(SOLVER_LIBRARIES solver_eigen solver_dense solver_pcg solver_structure_only
  types_sba types_slam3d)
if(G2O_BUILD_SLAM2D_TYPES)
  list(APPEND SOLVER_LIBRARIES solver_slam2d_linear types_slam2d)
endif()
if(CHOLMOD_FOUND)
  list(APPEND SOLVER_LIBRARIES solver_cholmod)
endif()
if(CSPARSE_FOUND)
  list(APPEND SOLVER_LIBRARIES solver_csparse)
endif()

target_link_libraries(unittest_solver ${SOLVER_LIBRARIES})
create_test(unittest_solver)
