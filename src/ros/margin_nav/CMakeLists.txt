cmake_minimum_required(VERSION 3.8)
project(margin_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(margin_nav src/lawnmower.cpp src/path_follower.cpp
                       src/local_planner.cpp)

target_include_directories(
  margin_nav PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                    $<INSTALL_INTERFACE:include>)

install(
  TARGETS margin_nav
  EXPORT export_margin_nav
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_margin_nav HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lawnmower test/test_lawnmower.cpp)
  target_link_libraries(test_lawnmower margin_nav)
  ament_add_gtest(test_local_planner test/test_local_planner.cpp)
  target_link_libraries(test_local_planner margin_nav)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
