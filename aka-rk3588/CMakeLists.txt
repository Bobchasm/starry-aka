cmake_minimum_required(VERSION 3.10)
project(aka_rk3588_tennis)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Log level ─────────────────────────────────────────────────────────────────
if(NOT DEFINED LOG_LEVEL)
  set(LOG_LEVEL "INFO")
endif()
if(LOG_LEVEL STREQUAL "DEBUG")
  add_definitions(-DCURRENT_LOG_LEVEL=0)
elseif(LOG_LEVEL STREQUAL "INFO")
  add_definitions(-DCURRENT_LOG_LEVEL=1)
elseif(LOG_LEVEL STREQUAL "WARN")
  add_definitions(-DCURRENT_LOG_LEVEL=2)
elseif(LOG_LEVEL STREQUAL "ERROR")
  add_definitions(-DCURRENT_LOG_LEVEL=3)
else()
  add_definitions(-DCURRENT_LOG_LEVEL=1)
endif()

# ── yolov8 tree: 3rdparty sets LIBRKNNRT, LIBRKNNRT_INCLUDES, LIBJPEG_INCLUDES ─
set(YOLOV8_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../yolov8" CACHE PATH
    "Path to the rknn_model_zoo/yolov8 source tree")

if(NOT DEFINED TARGET_SOC)
  set(TARGET_SOC rk3588)
endif()

# ── NATIVE_BUILD: compile directly on the board (no cross-toolchain needed) ──
option(NATIVE_BUILD "Build natively on the board using system libraries" OFF)

# ── RKNN YOLOv8 sources (rknpu2 for rk3588) ──────────────────────────────────
set(RKNPU2_SRC
    ${YOLOV8_ROOT}/examples/yolov8/cpp/postprocess.cc
    ${YOLOV8_ROOT}/examples/yolov8/cpp/rknpu2/yolov8.cc
)

if(NATIVE_BUILD)
  # ── Board native build ─────────────────────────────────────────────────────
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LIBUVC  REQUIRED libuvc)
  pkg_check_modules(LIBUSB  REQUIRED libusb-1.0)
  pkg_check_modules(LIBJPEG REQUIRED libturbojpeg)

  # librknnrt shipped in 3rdparty tree
  set(RKNNRT_DIR         ${YOLOV8_ROOT}/3rdparty/rknpu2)
  set(LIBRKNNRT          ${RKNNRT_DIR}/Linux/aarch64/librknnrt.so)
  set(LIBRKNNRT_INCLUDES ${RKNNRT_DIR}/include)

  # utils/CMakeLists.txt needs these vars before add_subdirectory
  set(STB_INCLUDES        ${YOLOV8_ROOT}/3rdparty/stb_image)
  set(LIBJPEG_INCLUDES    ${LIBJPEG_INCLUDE_DIRS})
  set(LIBJPEG             ${LIBJPEG_LIBRARIES})
  set(LIBRGA              ${YOLOV8_ROOT}/3rdparty/librga/Linux/aarch64/librga.so)
  set(LIBRGA_INCLUDES     ${YOLOV8_ROOT}/3rdparty/librga/include)  # headers still needed for im2d.h
  add_definitions(-DDISABLE_RGA)

  # libsndfile: needed by audio_utils.c header inclusion
  pkg_check_modules(LIBSNDFILE REQUIRED sndfile)
  set(LIBSNDFILE          ${LIBSNDFILE_LIBRARIES})
  set(LIBSNDFILE_INCLUDES ${LIBSNDFILE_INCLUDE_DIRS})

  add_subdirectory(${YOLOV8_ROOT}/utils utils.out)

  include_directories(
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${LIBRKNNRT_INCLUDES}
      ${YOLOV8_ROOT}/examples/yolov8/cpp
      ${YOLOV8_ROOT}/utils
      ${LIBUVC_INCLUDE_DIRS}
      ${LIBUSB_INCLUDE_DIRS}
      ${LIBJPEG_INCLUDE_DIRS}
  )

  add_executable(tennis
      tennis.cpp
      motor/motor.cpp motor/pwm_motor_driver.cpp motor/uart_motor_driver.cpp
      arm/arm_controller.cpp arm/zp10s_arm_driver.cpp
      capture/uvc_capture.cpp capture/image_decode.cpp
      detect/detect.cpp detect/options.cpp detect/fp16.cpp
      perf/timing.cpp perf/bench_image.cpp perf/hardware_bench.cpp
      perf/live_drive_trace.cpp perf/live_loop_bench.cpp perf/live_perf_config.cpp
      ${RKNPU2_SRC}
  )

  target_link_libraries(tennis
      imageutils fileutils imagedrawing
      ${LIBRKNNRT}
      ${LIBRGA}
      ${LIBUVC_LIBRARIES}
      ${LIBUSB_LIBRARIES}
      ${LIBJPEG_LIBRARIES}
      -lpthread -ldl -lm
  )

else()
  # ── Cross-compile on PC ────────────────────────────────────────────────────
  add_subdirectory(${YOLOV8_ROOT}/3rdparty 3rdparty.out)
  add_subdirectory(${YOLOV8_ROOT}/utils    utils.out)

  set(LIBJPEG_DIR ${YOLOV8_ROOT}/3rdparty/jpeg_turbo)
  set(RUNTIME_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tgoskits/app/runtime_lib"
      CACHE PATH "Directory containing the deployed aarch64 runtime libraries")

  foreach(RUNTIME_LIB librknnrt.so libuvc.so.0 libusb-1.0.so.0 libturbojpeg.so.0)
    if(NOT EXISTS "${RUNTIME_LIB_DIR}/${RUNTIME_LIB}")
      message(FATAL_ERROR
          "Missing aarch64 runtime library: ${RUNTIME_LIB_DIR}/${RUNTIME_LIB}")
    endif()
  endforeach()

  include_directories(
      ${CMAKE_CURRENT_SOURCE_DIR}
      ${LIBRKNNRT_INCLUDES}
      ${YOLOV8_ROOT}/examples/yolov8/cpp
      ${YOLOV8_ROOT}/utils
      ${LIBJPEG_DIR}/include
      ${YOLOV8_ROOT}/3rdparty/libuvc/include
      /usr/include   # fallback for libuvc/libuvc.h
  )

  add_executable(tennis
      tennis.cpp
      motor/motor.cpp motor/pwm_motor_driver.cpp motor/uart_motor_driver.cpp
      arm/arm_controller.cpp arm/zp10s_arm_driver.cpp
      capture/uvc_capture.cpp capture/image_decode.cpp
      detect/detect.cpp detect/options.cpp detect/fp16.cpp
      perf/timing.cpp perf/bench_image.cpp perf/hardware_bench.cpp
      perf/live_drive_trace.cpp perf/live_loop_bench.cpp perf/live_perf_config.cpp
      ${RKNPU2_SRC}
  )

  target_link_options(tennis PRIVATE
      -Wl,--allow-shlib-undefined
  )

  target_link_libraries(tennis
      imageutils fileutils imagedrawing
      ${RUNTIME_LIB_DIR}/librknnrt.so
      -Wl,--no-as-needed
      ${RUNTIME_LIB_DIR}/libuvc.so.0
      ${RUNTIME_LIB_DIR}/libusb-1.0.so.0
      ${RUNTIME_LIB_DIR}/libturbojpeg.so.0
      -Wl,--as-needed
      -lpthread -ldl -lm
  )
endif()

# tennis.rknn is a single-class model (tennis ball only): output=[1,5,N].
# Keep the Rockchip OBJ_CLASS_NUM override scoped to YOLO-related translation
# units. Applying it target-wide also injects yolov8.h into camera, UART, and
# benchmark plumbing, which makes unrelated paths sensitive to model headers.
set(YOLOV8_MODEL_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/detect/yolov8_model_config.hpp")
set_source_files_properties(
    ${RKNPU2_SRC}
    detect/detect.cpp
    perf/bench_image.cpp
    perf/live_loop_bench.cpp
    tennis.cpp
    PROPERTIES COMPILE_OPTIONS "-include;${YOLOV8_MODEL_CONFIG}"
)

set_target_properties(tennis PROPERTIES
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "$ORIGIN/../lib;/opt/starry/lib")
install(TARGETS tennis DESTINATION bin)
