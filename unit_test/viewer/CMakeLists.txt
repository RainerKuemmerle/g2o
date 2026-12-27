add_executable(unittest_viewer
  camera_tests.cpp
)
target_link_libraries(unittest_viewer viewer_library)
create_test(unittest_viewer)
