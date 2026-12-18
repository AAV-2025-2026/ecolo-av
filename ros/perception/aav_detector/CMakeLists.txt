cmake_minimum_required(VERSION 3.10)
# A Rust package, built the way aav_voxels is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat the detector like any other node.
project(aav_detector NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

# Built everywhere. On a Mac ONNX Runtime (pyke's build, with Core ML) is downloaded and
# linked in. On Linux (CI, the car kit, the Orin) nothing is linked: the node opens
# libonnxruntime.so when it starts (ORT_DYLIB_PATH, set by launch/detector.launch.py:
# the Jetson build with TensorRT and CUDA, docs/onnx.md), so the offline ARM build needs
# no ONNX Runtime at all, and a computer without one skips the detector at launch.
# -DDETECTOR_RS=OFF leaves the node out.
option(DETECTOR_RS "build the Rust detector node" ON)
# Old command lines' -DDETECTOR_FEATURES=tensorrt: on Linux TensorRT and CUDA are always in.
set(DETECTOR_FEATURES "" CACHE STRING "extra cargo features for the detector")
set(FEATURE_ARGS "")
if(DETECTOR_FEATURES)
  set(FEATURE_ARGS --features ${DETECTOR_FEATURES})
endif()

# Build in colcon's build folder, not in src/. cargo itself decides what's out of date.
# make's jobserver flags are dropped: cargo can't reach the jobserver from here, and says so.
# A Mac's first build downloads ONNX Runtime (pyke's build) into its cache.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
if(DETECTOR_RS)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet --bin detector ${FEATURE_ARGS}
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin detector"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/detector
  DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "aav_detector: the Rust detector is not built here (-DDETECTOR_RS=ON builds it)")
endif()
# detector.launch.py (every profile includes it) and the test picture (pixi run detect
# picture:=..., tools/stream_check.py).
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The maths without ROS (resize, normalise, decode, labels, outlines); and, with the
  # model in models/, the same boxes as the Python on the saved pictures.
  find_package(ament_cmake_test REQUIRED)
  # Without ONNX Runtime, the maths alone (resize, normalise, decode, labels, outlines).
  # With it (a Mac: linked in), the model too. Linux: the maths alone, as CI has no
  # libonnxruntime.so to open.
  if(DETECTOR_RS AND APPLE)
    set(DETECTOR_TEST_FEATURES --features ort)
  else()
    set(DETECTOR_TEST_FEATURES "")
  endif()
  ament_add_test(detector_core
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p detector-core ${DETECTOR_TEST_FEATURES}
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    # A cold `cargo test --release` builds ort and the tests from scratch: over 10 min once (17 Nov).
    TIMEOUT 1800
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
