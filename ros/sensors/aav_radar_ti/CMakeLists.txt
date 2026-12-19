cmake_minimum_required(VERSION 3.10)
# A Rust package. CMake only runs cargo and installs the result, so colcon, `ros2 run`
# and launch files treat pcl_pub and mock_radar_publisher like any other node.
project(aav_radar_ti NONE)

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
    ${CARGO} build --release --locked --quiet --bins
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bins"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/pcl_pub
  ${CARGO_TARGET_DIR}/release/mock_radar_publisher
  DESTINATION lib/${PROJECT_NAME})
# TI's radar configs: pcl_pub's cfg_path, base.cfg by default.
install(DIRECTORY cfg DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The cfg and the frames without ROS: cargo test -p ti-mmwave.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(ti_mmwave
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p ti-mmwave
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The processes: frames into a pseudo-terminal, the cloud out; the pretend radar.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(radar_nodes test/test_radar_nodes.py TIMEOUT 120)
endif()

ament_package()
