# CMake generated Testfile for 
# Source directory: /home/testbench/reach_analysis
# Build directory: /home/testbench/reach_analysis/build
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(db_roundtrip "/home/testbench/reach_analysis/build/db_roundtrip" "/home/testbench/reach_analysis/test/reach_study.yaml")
set_tests_properties(db_roundtrip PROPERTIES  _BACKTRACE_TRIPLES "/home/testbench/reach_analysis/CMakeLists.txt;39;add_test;/home/testbench/reach_analysis/CMakeLists.txt;0;")
add_test(collision_check "/home/testbench/reach_analysis/build/collision_check" "/home/testbench/reach_analysis/test/two_link.urdf" "/home/testbench/reach_analysis/test/reach_study.yaml")
set_tests_properties(collision_check PROPERTIES  _BACKTRACE_TRIPLES "/home/testbench/reach_analysis/CMakeLists.txt;46;add_test;/home/testbench/reach_analysis/CMakeLists.txt;0;")
add_test(pose_gen_check "/home/testbench/reach_analysis/build/pose_gen_check" "/home/testbench/reach_analysis/test/unit_square.stl")
set_tests_properties(pose_gen_check PROPERTIES  _BACKTRACE_TRIPLES "/home/testbench/reach_analysis/CMakeLists.txt;53;add_test;/home/testbench/reach_analysis/CMakeLists.txt;0;")
add_test(run_check "/home/testbench/reach_analysis/build/run_check" "/home/testbench/reach_analysis/test/two_link.urdf" "/home/testbench/reach_analysis/test/reach_study.yaml")
set_tests_properties(run_check PROPERTIES  _BACKTRACE_TRIPLES "/home/testbench/reach_analysis/CMakeLists.txt;60;add_test;/home/testbench/reach_analysis/CMakeLists.txt;0;")
add_test(optimize_check "/home/testbench/reach_analysis/build/optimize_check" "/home/testbench/reach_analysis/test/two_link.urdf" "/home/testbench/reach_analysis/test/reach_study.yaml")
set_tests_properties(optimize_check PROPERTIES  _BACKTRACE_TRIPLES "/home/testbench/reach_analysis/CMakeLists.txt;67;add_test;/home/testbench/reach_analysis/CMakeLists.txt;0;")
