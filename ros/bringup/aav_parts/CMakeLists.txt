cmake_minimum_required(VERSION 3.10)
# A Rust package, built the same way as aav_mux_state: CMake only runs cargo and installs
# the result, so colcon, `ros2 run` and launch files treat car_announcer and parts_keeper
# like any other node.
project(aav_parts NONE)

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
    ${CARGO} build --release --locked --quiet --bin car_announcer --bin parts_keeper
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin car_announcer --bin parts_keeper"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/car_announcer
  ${CARGO_TARGET_DIR}/release/parts_keeper
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Who a car is, without ROS: cargo test -p parts-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(parts_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p parts-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # rclrs must wait out rcl_wait's early timeout itself (docs/languages.md, "rclrs from
  # Ben's fork"): 8 nodes with 1, 10 and 100 ms timers spin 45 s beside 4 busy threads,
  # and none may stop on its own. Unpatched rclrs 0.8.0 failed it in 5 runs of 5 (20 Dec).
  ament_add_test(spin_guard
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} run --release --locked --quiet -p parts-node --example spin_guard
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    ENV ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The process itself: aav_io_mux's test_domains.py finds a car on its domain the same
  # way the launch does (domains.car_on); aav_bringup's launch tests check it starts only
  # with car_file:=.
endif()

ament_package()
