cmake_minimum_required(VERSION 3.18)
project(sysid LANGUAGES CXX)
find_package(Threads REQUIRED)
find_path(MJ_INCLUDE mujoco/mujoco.h HINTS "${MUJOCO_DIR}/include" REQUIRED)
find_library(MJ_LIB NAMES mujoco libmujoco.3.5.0.dylib libmujoco.so.3.5.0 HINTS "${MUJOCO_DIR}" "${MUJOCO_DIR}/lib" REQUIRED)
add_executable(sysid main.cpp)
target_compile_features(sysid PRIVATE cxx_std_17)
target_include_directories(sysid PRIVATE "${MJ_INCLUDE}")
target_link_libraries(sysid PRIVATE "${MJ_LIB}" Threads::Threads)
if(APPLE AND MJ_LIB MATCHES "libmujoco.3.5.0.dylib$")
  add_custom_command(TARGET sysid POST_BUILD
    COMMAND install_name_tool -change "@rpath/mujoco.framework/Versions/A/libmujoco.3.5.0.dylib" "${MJ_LIB}" "$<TARGET_FILE:sysid>"
    COMMAND codesign --force --sign - "$<TARGET_FILE:sysid>")
endif()
