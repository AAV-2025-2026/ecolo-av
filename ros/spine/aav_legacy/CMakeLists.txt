cmake_minimum_required(VERSION 3.10)
# A Rust package, built the same way as aav_imu_yahboom: CMake only runs cargo and installs
# the result, so colcon, `ros2 run` and launch files treat legacy_uart_bridge like any other node.
project(aav_legacy NONE)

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
    ${CARGO} build --release --locked --quiet --bin legacy_uart_bridge --bin encoder_udp
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin legacy_uart_bridge --bin encoder_udp"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/legacy_uart_bridge
  ${CARGO_TARGET_DIR}/release/encoder_udp
  DESTINATION lib/${PROJECT_NAME})
# The launch file and config/legacy.yaml (from aav_legacy_py, 17 Dec). The Python modules in
# aav_legacy/ are the Rust's yardstick only: not installed, so no Python goes to the car
# with the bridge.
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The bridge's logic, without ROS: the Python modules' answers (tests/vectors.json, from
  # gen_vectors.py). cargo test -p legacy-bridge.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(legacy_bridge_logic
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p legacy-bridge
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  # encoder_udp's process: UDP packets in, /vehicle/odom out.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(encoder_udp_node test/test_encoder_udp_node.py TIMEOUT 120)
  # The bridge's process on ROS: the chain tests (a pseudo-terminal or a socket as the ESP32;
  # the muxes, rc_driver and twist_mux beside it where the chain needs them).
  ament_add_pytest_test(heartbeat_chain test/test_heartbeat_chain.py TIMEOUT 240)
  ament_add_pytest_test(uplink_chain test/test_uplink_chain.py TIMEOUT 240)
  ament_add_pytest_test(uplink_socket test/test_uplink_socket.py TIMEOUT 240)
  ament_add_pytest_test(no_timeout_lock test/test_no_timeout_lock.py TIMEOUT 240)
  ament_add_pytest_test(steering_calibration_chain test/test_steering_calibration_chain.py
    TIMEOUT 240)
  ament_add_pytest_test(wheel_speed_chain test/test_wheel_speed_chain.py TIMEOUT 240)
  # The yardstick modules' own tests (the answers gen_vectors.py gives the Rust).
  ament_add_pytest_test(legacy_protocol test/test_legacy_protocol.py TIMEOUT 120)
  ament_add_pytest_test(uart_relay test/test_uart_relay.py TIMEOUT 120)
  ament_add_pytest_test(speed_control test/test_speed_control.py TIMEOUT 120)
  ament_add_pytest_test(uplink_reader test/test_uplink_reader.py TIMEOUT 120)
  ament_add_pytest_test(link_report test/test_link_report.py TIMEOUT 120)
endif()

ament_package()
