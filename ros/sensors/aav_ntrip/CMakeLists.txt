cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_joy_alive is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat ntrip_client like any other node.
project(aav_ntrip NONE)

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
    ${CARGO} build --release --locked --quiet --bin ntrip_client
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin ntrip_client"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/ntrip_client
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The client without ROS: the RTCM framer, the replies, and a pretend caster on
  # 127.0.0.1 (tests/caster.rs). cargo test -p ntrip-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(ntrip_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p ntrip-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # The process itself: a pretend caster's frames out on /sensors/gps/rtcm, a fix in
  # and its $GPGGA line back to the caster.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(ntrip_client_node test/test_ntrip_client_node.py TIMEOUT 120)
endif()

ament_package()
