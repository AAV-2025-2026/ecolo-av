cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_things is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat lane_finder like any other node.
project(aav_lane_finder NONE)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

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
    ${CARGO} build --release --locked --quiet --bin lane_finder
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin lane_finder"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/lane_finder
  DESTINATION lib/${PROJECT_NAME})

# The Python half (no node): the maths with no ROS, the Rust's yardstick in the tests.
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The maths without ROS, and the Python's answers on the same pictures.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(lane_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p lane-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The node itself: pictures in, the Python's lane out.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(lane_finder_node test/test_lane_finder_node.py TIMEOUT 180)
  # The Python modules' own tests (no ROS).
  ament_add_pytest_test(test_birds_eye test/test_birds_eye.py)
  ament_add_pytest_test(test_lane_lines test/test_lane_lines.py)
endif()

ament_package()
