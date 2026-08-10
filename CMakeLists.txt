cmake_minimum_required(VERSION 3.16)
project(minicpm_realtime LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread)
find_package(OpenSSL REQUIRED)
find_package(ALSA REQUIRED)
find_package(PkgConfig REQUIRED)

pkg_check_modules(SPEEXDSP REQUIRED IMPORTED_TARGET speexdsp)
pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)

# This machine already has WebRTC APM 1.3 installed outside the system prefix.
# Keep the location configurable so the package remains portable.
set(WEBRTC_APM_PREFIX
  "/home/wzc/third_party/webrtc-audio-processing-1.3/install"
  CACHE PATH "Prefix containing webrtc-audio-processing-1.pc")
set(_webrtc_pc "${WEBRTC_APM_PREFIX}/lib/x86_64-linux-gnu/pkgconfig")
if(EXISTS "${_webrtc_pc}/webrtc-audio-processing-1.pc")
  set(ENV{PKG_CONFIG_PATH} "${_webrtc_pc}:$ENV{PKG_CONFIG_PATH}")
endif()
pkg_check_modules(WEBRTC_APM REQUIRED IMPORTED_TARGET webrtc-audio-processing-1>=1.0)

# Reuse the FSMN-VAD runtime and model layout already validated by voicews.
set(FUNASR_ROOT
  "/home/wzc/projects/RobotPro/voiceInterrupt/voicews/my_funasr_demo"
  CACHE PATH "voicews FunASR demo root")
set(FUNASR_INCLUDE_DIR "${FUNASR_ROOT}/third_party/funasr_runtime/include")
set(FUNASR_RUNTIME_DIR "${FUNASR_ROOT}/third_party/funasr_runtime/lib")
set(FUNASR_LIBRARY "${FUNASR_RUNTIME_DIR}/libfunasr.so")
set(FUNASR_VAD_MODEL_DIR "${FUNASR_ROOT}/model/vad")
if(NOT EXISTS "${FUNASR_INCLUDE_DIR}/funasrruntime.h" OR
   NOT EXISTS "${FUNASR_LIBRARY}" OR
   NOT EXISTS "${FUNASR_VAD_MODEL_DIR}/model.onnx")
  message(FATAL_ERROR
    "FunASR VAD resources not found under FUNASR_ROOT=${FUNASR_ROOT}")
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AudioFrame.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

add_library(minicpm_audio_core
  src/audio_utils.cpp
  src/base64.cpp
  src/webrtc_aec.cpp
)
target_include_directories(minicpm_audio_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(minicpm_audio_core PRIVATE -Wall -Wextra -Wpedantic)
target_compile_definitions(minicpm_audio_core PRIVATE
  WEBRTC_LIBRARY_IMPL WEBRTC_POSIX NOMINMAX)
target_link_libraries(minicpm_audio_core PUBLIC
  PkgConfig::SPEEXDSP
  PkgConfig::WEBRTC_APM
)

add_library(minicpm_gateway_client src/gateway_client.cpp)
target_include_directories(minicpm_gateway_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(minicpm_gateway_client PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(minicpm_gateway_client PUBLIC
  Boost::system Boost::thread OpenSSL::SSL OpenSSL::Crypto
)

add_library(minicpm_funasr_vad src/funasr_vad.cpp)
target_include_directories(minicpm_funasr_vad PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE ${FUNASR_INCLUDE_DIR}
)
target_compile_options(minicpm_funasr_vad PRIVATE -Wall -Wextra -Wpedantic)
# libfunasr.so was built elsewhere and contains stale RUNPATH entries. Make its
# bundled runtime libraries direct dependencies of this wrapper so our valid
# RPATH is used for ros2 run as well as for the launcher script.
set(FUNASR_BUNDLED_LIBRARIES
  "${FUNASR_RUNTIME_DIR}/libonnxruntime.so.1.14.0"
  "${FUNASR_RUNTIME_DIR}/libyaml-cpp.so.0.6"
  "${FUNASR_RUNTIME_DIR}/libfst.so.16"
  "${FUNASR_RUNTIME_DIR}/libglog.so.1"
  "${FUNASR_RUNTIME_DIR}/libavutil.so.58"
  "${FUNASR_RUNTIME_DIR}/libavcodec.so.60"
  "${FUNASR_RUNTIME_DIR}/libavformat.so.60"
  "${FUNASR_RUNTIME_DIR}/libswresample.so.4")
target_link_options(minicpm_funasr_vad PRIVATE "-Wl,--no-as-needed")
target_link_libraries(minicpm_funasr_vad PUBLIC
  "${FUNASR_LIBRARY}" ${FUNASR_BUNDLED_LIBRARIES})
set_target_properties(minicpm_funasr_vad PROPERTIES
  BUILD_RPATH "${FUNASR_RUNTIME_DIR}"
  INSTALL_RPATH "${FUNASR_RUNTIME_DIR}")

add_executable(minicpm_realtime_node src/minicpm_realtime_node.cpp)
target_compile_options(minicpm_realtime_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(minicpm_realtime_node rclcpp std_msgs)
target_link_libraries(minicpm_realtime_node
  minicpm_audio_core minicpm_gateway_client minicpm_funasr_vad PkgConfig::JSONCPP)
target_link_options(minicpm_realtime_node PRIVATE
  "-Wl,--disable-new-dtags,-rpath,${FUNASR_RUNTIME_DIR}")
set_target_properties(minicpm_realtime_node PROPERTIES
  INSTALL_RPATH "${FUNASR_RUNTIME_DIR}")

add_executable(audio_manager_node src/audio_manager_node.cpp)
target_compile_options(audio_manager_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(audio_manager_node rclcpp std_msgs)
target_link_libraries(audio_manager_node minicpm_audio_core ALSA::ALSA)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(minicpm_realtime_node "${cpp_typesupport_target}")
target_link_libraries(audio_manager_node "${cpp_typesupport_target}")

install(TARGETS
  minicpm_audio_core
  minicpm_gateway_client
  minicpm_funasr_vad
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS minicpm_realtime_node audio_manager_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

if(BUILD_TESTING)
  include(CTest)
  add_executable(audio_core_test test/audio_core_test.cpp)
  target_compile_options(audio_core_test PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(audio_core_test minicpm_audio_core)
  add_test(NAME audio_core_test COMMAND audio_core_test)

  add_executable(funasr_vad_test test/funasr_vad_test.cpp)
  target_compile_options(funasr_vad_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(funasr_vad_test PRIVATE
    FUNASR_VAD_MODEL_DIR="${FUNASR_VAD_MODEL_DIR}"
    FUNASR_VAD_EXAMPLE_WAV="${FUNASR_VAD_MODEL_DIR}/example/vad_example.wav")
  target_link_libraries(funasr_vad_test minicpm_funasr_vad)
  target_link_options(funasr_vad_test PRIVATE
    "-Wl,--disable-new-dtags,-rpath,${FUNASR_RUNTIME_DIR}")
  add_test(NAME funasr_vad_test COMMAND funasr_vad_test)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
