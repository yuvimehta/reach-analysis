cmake_minimum_required(VERSION 3.16)
project(reach_analysis VERSION 0.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(yaml-cpp REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(urdfdom REQUIRED urdfdom)
find_package(assimp REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io features search segmentation)

add_library(${PROJECT_NAME} SHARED
  src/types.cpp
  src/reach_study_config.cpp
  src/collision.cpp
  src/target_pose_generator.cpp
  src/run.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${urdfdom_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  Boost::serialization
  yaml-cpp
  ${urdfdom_LIBRARIES}
  assimp::assimp
  ${PCL_LIBRARIES}
)

enable_testing()
add_executable(db_roundtrip test/db_roundtrip.cpp)
target_link_libraries(db_roundtrip PRIVATE ${PROJECT_NAME})
add_test(
  NAME db_roundtrip
  COMMAND db_roundtrip ${CMAKE_CURRENT_SOURCE_DIR}/test/reach_study.yaml
)

add_executable(collision_check test/collision_check.cpp)
target_link_libraries(collision_check PRIVATE ${PROJECT_NAME})
add_test(
  NAME collision_check
  COMMAND collision_check ${CMAKE_CURRENT_SOURCE_DIR}/test/two_link.urdf ${CMAKE_CURRENT_SOURCE_DIR}/test/reach_study.yaml
)

add_executable(pose_gen_check test/pose_gen_check.cpp)
target_link_libraries(pose_gen_check PRIVATE ${PROJECT_NAME})
add_test(
  NAME pose_gen_check
  COMMAND pose_gen_check ${CMAKE_CURRENT_SOURCE_DIR}/test/unit_square.stl
)

add_executable(run_check test/run_check.cpp)
target_link_libraries(run_check PRIVATE ${PROJECT_NAME})
add_test(
  NAME run_check
  COMMAND run_check ${CMAKE_CURRENT_SOURCE_DIR}/test/two_link.urdf ${CMAKE_CURRENT_SOURCE_DIR}/test/reach_study.yaml
)

add_executable(optimize_check test/optimize_check.cpp)
target_link_libraries(optimize_check PRIVATE ${PROJECT_NAME})
add_test(
  NAME optimize_check
  COMMAND optimize_check ${CMAKE_CURRENT_SOURCE_DIR}/test/two_link.urdf ${CMAKE_CURRENT_SOURCE_DIR}/test/reach_study.yaml
)
