cmake_minimum_required(VERSION 3.10)
# A Rust package, built as aav_simulator is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat stands_twin and lidar_merge like any
# other node. Its launch file and config are installed beside them.
project(aav_stands NONE)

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
    ${CARGO} build --release --locked --quiet --bin stands_twin --bin lidar_merge
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin stands_twin --bin lidar_merge"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/stands_twin
  ${CARGO_TARGET_DIR}/release/lidar_merge
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The twin and the merge, without ROS: cargo test -p stands-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(stands_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p stands-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The processes: everything they announce is STANDS; the twin moves on the wheels;
  # the merge keeps a near real point and adds the far ones.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(stands_nodes test/test_stands_nodes.py TIMEOUT 180)
endif()

ament_package()
