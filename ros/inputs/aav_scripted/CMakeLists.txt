cmake_minimum_required(VERSION 3.10)
# A Rust package, built as aav_drive_to_point is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat scripted_driver like any other node.
project(aav_scripted NONE)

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
    ${CARGO} build --release --locked --quiet --bin scripted_driver
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin scripted_driver"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/scripted_driver
  DESTINATION lib/${PROJECT_NAME})

# The Python half (no node): speed_profile.py, the Rust's yardstick and aav_language's.
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The rules without ROS: cargo test -p scripted-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(scripted_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p scripted-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_speed_profile test/test_speed_profile.py)
  ament_add_pytest_test(test_scripted_launch test/test_scripted_launch.py)
  # The process itself: a goal driven, a takeover, a cancel.
  ament_add_pytest_test(scripted_driver_node test/test_scripted_driver_node.py TIMEOUT 120)
endif()

ament_package()
