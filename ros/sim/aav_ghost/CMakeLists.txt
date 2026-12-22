cmake_minimum_required(VERSION 3.10)
# A Rust package, built the same way as aav_stop_sign: CMake only runs cargo and installs
# the result, so colcon, `ros2 run` and launch files treat ghost_obstacle (and the `ghost`
# command) like any other node.
project(aav_ghost NONE)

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
    ${CARGO} build --release --locked --quiet --bin ghost_obstacle --bin ghost
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin ghost_obstacle --bin ghost"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/ghost_obstacle ${CARGO_TARGET_DIR}/release/ghost
  DESTINATION lib/${PROJECT_NAME})
# The node's settings (navigation.launch.py passes this file).
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The maths without ROS: cargo test -p ghost-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(ghost_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p ghost-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The process: placed by the `ghost` command (set_parameters_atomically), the scan and
  # the marker as navigation and the screens read them.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ghost_node test/test_ghost_node.py TIMEOUT 240)
endif()

ament_package()
