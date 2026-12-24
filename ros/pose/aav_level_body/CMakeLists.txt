cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_joy_alive is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat level_body like any other node.
project(aav_level_body NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

# Build in colcon's build folder, not in src/. cargo itself decides what's out of date.
# make's jobserver flags are dropped: cargo can't reach the jobserver from here, and says so.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet --bin level_body
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin level_body"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/level_body
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # The maths, without ROS: the filter, the frames, the self-check, on made-up drives.
  # cargo test -p level-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(level_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p level-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The process itself: an IMU and odometry in, the frames and the status out.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(level_body_node test/test_level_body_node.py TIMEOUT 120)
endif()

ament_package()
