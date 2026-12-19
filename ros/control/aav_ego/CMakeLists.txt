cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_voxels is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat ego like any other node.
project(aav_ego NONE)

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
    ${CARGO} build --release --locked --quiet --bin ego
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin ego"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/ego
  DESTINATION lib/${PROJECT_NAME})

# The Python half (no node): the maths with no ROS, the Rust's yardstick in the tests and imported by other packages.
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The maths without ROS, and the Python modules' answers (vectors.json).
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(ego_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p ego-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The process itself: a command in, ego's Ackermann, trace and stop point out, and
  # look_ahead's line, as the Python nodes give them.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ego_node test/test_ego_node.py TIMEOUT 180)
  # The Python modules' own tests (no ROS).
  ament_add_pytest_test(test_ackermann test/test_ackermann.py)
  ament_add_pytest_test(test_dynamics test/test_dynamics.py)
  ament_add_pytest_test(test_ego_launch test/test_ego_launch.py)
  ament_add_pytest_test(test_lag_lead test/test_lag_lead.py)
  ament_add_pytest_test(test_look_ahead test/test_look_ahead.py)
  ament_add_pytest_test(test_pedal test/test_pedal.py)
  ament_add_pytest_test(test_road_limit test/test_road_limit.py)
  ament_add_pytest_test(test_stop_ahead test/test_stop_ahead.py)
  ament_add_pytest_test(test_trace_ahead test/test_trace_ahead.py)
  ament_add_pytest_test(test_vehicle_model test/test_vehicle_model.py)
endif()

ament_package()
