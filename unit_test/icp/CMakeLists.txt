add_executable(unittest_icp
  icp_rotation.cpp
  vertex_scam.cpp
)
target_link_libraries(unittest_icp unittest_helper types_icp)
create_test(unittest_icp)
