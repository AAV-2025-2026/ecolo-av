cmake_minimum_required(VERSION 3.10)
# A Rust package, built as aav_stands is: CMake only runs cargo and installs the result, so
# colcon, `ros2 run` and launch files treat the peer nodes like any other node.
project(aav_peer NONE)
find_package(ament_cmake REQUIRED)
find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()
if(BUILD_TESTING)
  # The world's logic, without ROS: cargo test -p peer-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(peer_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CMAKE_CURRENT_BINARY_DIR}/target
      ${CARGO} test --release --locked --quiet -p peer-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()
ament_package()
