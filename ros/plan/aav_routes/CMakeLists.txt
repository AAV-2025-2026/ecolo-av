cmake_minimum_required(VERSION 3.10)
# Rust and Python in one package (as aav_ego): CMake runs cargo for street_router, and
# installs the Python modules the tools use (route.py, osrm_route.py, campus_graph.py),
# the launch file and the config.
project(aav_routes NONE)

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
    ${CARGO} build --release --locked --quiet --bin street_router
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin street_router"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/street_router
  DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The logic without ROS: the Python modules' answers (tests/vectors.json, from
  # gen_vectors.py). cargo test -p route-core.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(route_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p route-core
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 300
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
  find_package(ament_cmake_pytest REQUIRED)
  # The Python modules (the tools use them).
  ament_add_pytest_test(test_route test/test_route.py)
  ament_add_pytest_test(test_osrm_route test/test_osrm_route.py)
  ament_add_pytest_test(test_campus_graph test/test_campus_graph.py)
  # The Rust process, with a fake router, navsat_transform and navigator.
  ament_add_pytest_test(street_router_node test/test_street_router_node.py TIMEOUT 180)
endif()

ament_package()
