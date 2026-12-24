cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_voxels is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat lidar_group like any other program.
project(aav_lidar_group NONE)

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
    ${CARGO} build --release --locked --quiet --bin lidar_group
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin lidar_group"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/lidar_group
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # The wiring without ROS: which nodes run, who reads the cloud, the newest-only slot.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(lidar_group_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p lidar-group-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The same answers: the recorded clouds and radar points through the group and through
  # the four programs, every output compared to the bit.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(same_answers test/test_same_answers.py TIMEOUT 300)
endif()

ament_package()
