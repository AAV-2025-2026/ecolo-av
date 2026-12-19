cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_lidar_group is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat nav_group like any other program.
project(aav_nav_group NONE)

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
    ${CARGO} build --release --locked --quiet --bin nav_group
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin nav_group"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/nav_group
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  # Which nodes run, without ROS.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(nav_group_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p nav-group-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The same answers: navigation.launch.py alone and as the group (the design's step 2).
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(same_answers test/test_same_answers.py TIMEOUT 300)
endif()

ament_package()
