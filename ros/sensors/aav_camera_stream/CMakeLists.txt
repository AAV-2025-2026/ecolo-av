cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_lane_finder is: CMake only runs cargo and installs
# the result, so colcon, `ros2 run` and launch files treat camera_stream like any other node.
project(aav_camera_stream NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.87 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

# Build in colcon's build folder, not in src/. cargo itself decides what's out of date.
# make's jobserver flags are dropped: cargo can't reach the jobserver from here, and says so.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet --bin camera_stream
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin camera_stream"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/camera_stream
  DESTINATION lib/${PROJECT_NAME})
# The launch file and the cameras (config/cameras.yaml: each one's frame and lens file).
# The Python modules in aav_camera_stream/ are the Rust's yardstick only: not installed,
# so no Python goes to the car with the streams.
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The logic without ROS, and the Python's answers (gen_vectors.py).
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(stream_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p stream-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The node itself: a test stream in, pictures, camera_info and diagnostics out; and
  # the launch file's values reaching it.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(camera_stream_node test/test_camera_stream_node.py TIMEOUT 240)
  ament_add_pytest_test(camera_stream_launch_reaches_node test/test_launch_reaches_node.py
    TIMEOUT 180)
  # The launch file's values, and the yardstick modules' own tests (the Rust's answers).
  ament_add_pytest_test(camera_stream_launch test/test_launch.py TIMEOUT 120)
  ament_add_pytest_test(decoders test/test_decoders.py TIMEOUT 120)
  ament_add_pytest_test(latest test/test_latest.py TIMEOUT 120)
  ament_add_pytest_test(lens test/test_lens.py TIMEOUT 120)
  ament_add_pytest_test(timecode test/test_timecode.py TIMEOUT 120)
  ament_add_pytest_test(mediamtx_config test/test_mediamtx_config.py TIMEOUT 120)
endif()

ament_package()
