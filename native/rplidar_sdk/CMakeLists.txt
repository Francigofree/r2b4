cmake_minimum_required(VERSION 3.16)
project(r2b4_slamtec_bridge LANGUAGES CXX)

# No download or device access at configure/build time. Use the exact reviewed
# upstream source; examples (GPL) are deliberately excluded from the library.
set(SLAMTEC_SDK_DIR "" CACHE PATH "SLAMTEC rplidar_sdk 99478e5 source directory")
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "Only the audited Linux CLOCK_MONOTONIC SDK backend is supported")
endif()
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/sdk.sha256" SDK_HASHES)
foreach(ENTRY IN LISTS SDK_HASHES)
  string(SUBSTRING "${ENTRY}" 0 64 EXPECTED)
  string(SUBSTRING "${ENTRY}" 66 -1 RELATIVE)
  if(NOT EXISTS "${SLAMTEC_SDK_DIR}/${RELATIVE}")
    message(FATAL_ERROR "Missing pinned SDK file: ${RELATIVE}; set SLAMTEC_SDK_DIR")
  endif()
  file(SHA256 "${SLAMTEC_SDK_DIR}/${RELATIVE}" ACTUAL)
  if(NOT ACTUAL STREQUAL EXPECTED)
    message(FATAL_ERROR "SLAMTEC SDK source differs from reviewed ref: ${RELATIVE}")
  endif()
endforeach()
configure_file("${SLAMTEC_SDK_DIR}/LICENSE" "SLAMTEC_LICENSE.txt" COPYONLY)

set(SDK "${SLAMTEC_SDK_DIR}/sdk")
# Keep the audited upstream tree untouched. Only this one copied translation
# unit is adapted; GNU patch may not use context fuzz or silently skip a hunk.
set(ANGLE_PATCH "${CMAKE_CURRENT_SOURCE_DIR}/standard_angle_guard.patch")
set(PATCHED_ROOT "${CMAKE_CURRENT_BINARY_DIR}/adapted_sdk")
set(HANDLER "sdk/src/dataunpacker/unpacker/handler_normalnode.cpp")
file(MAKE_DIRECTORY "${PATCHED_ROOT}/sdk/src/dataunpacker/unpacker")
configure_file("${SLAMTEC_SDK_DIR}/${HANDLER}" "${PATCHED_ROOT}/${HANDLER}" COPYONLY)
find_program(R2B4_PATCH_EXECUTABLE NAMES patch)
if(NOT R2B4_PATCH_EXECUTABLE)
  message(FATAL_ERROR "patch is required for the reviewed Standard-angle SDK adaptation")
endif()
execute_process(COMMAND "${R2B4_PATCH_EXECUTABLE}" --batch --forward --fuzz=0 -p1
                        --input=${ANGLE_PATCH}
  WORKING_DIRECTORY "${PATCHED_ROOT}" RESULT_VARIABLE PATCH_RESULT
  OUTPUT_VARIABLE PATCH_OUTPUT ERROR_VARIABLE PATCH_ERROR)
if(NOT PATCH_RESULT EQUAL 0)
  message(FATAL_ERROR "SDK angle adaptation failed: ${PATCH_OUTPUT}${PATCH_ERROR}")
endif()
file(SHA256 "${PATCHED_ROOT}/${HANDLER}" ADAPTED_HASH)
if(NOT ADAPTED_HASH STREQUAL "229cd1d8c18aecf1464aecc7b43c373040e0caadc4ca0dea3bcbf32ec8a7a4d4")
  message(FATAL_ERROR "Adapted Standard handler differs from reviewed source")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${ANGLE_PATCH}")
add_library(r2b4_slamtec SHARED
  bridge.cpp fixture_channel.cpp
  "${SDK}/src/sl_lidar_driver.cpp" "${SDK}/src/hal/thread.cpp"
  "${SDK}/src/sl_crc.cpp" "${SDK}/src/sl_serial_channel.cpp"
  "${SDK}/src/sl_lidarprotocol_codec.cpp" "${SDK}/src/sl_async_transceiver.cpp"
  "${SDK}/src/sl_tcp_channel.cpp" "${SDK}/src/sl_udp_channel.cpp"
  "${SDK}/src/dataunpacker/dataunpacker.cpp"
  "${PATCHED_ROOT}/${HANDLER}"
  "${SDK}/src/dataunpacker/unpacker/handler_hqnode.cpp"
  "${SDK}/src/dataunpacker/unpacker/handler_capsules.cpp"
  "${SDK}/src/arch/linux/net_serial.cpp" "${SDK}/src/arch/linux/net_socket.cpp"
  "${SDK}/src/arch/linux/timer.cpp")
target_include_directories(r2b4_slamtec SYSTEM PRIVATE
  "${SDK}/include" "${SDK}/src" "${SDK}/src/dataunpacker"
  "${SDK}/src/dataunpacker/unpacker")
target_compile_features(r2b4_slamtec PRIVATE cxx_std_14)
target_compile_definitions(r2b4_slamtec PRIVATE _GNU_SOURCE)
target_link_libraries(r2b4_slamtec PRIVATE pthread)
set_target_properties(r2b4_slamtec PROPERTIES CXX_VISIBILITY_PRESET hidden)
set_source_files_properties(bridge.cpp fixture_channel.cpp PROPERTIES
  COMPILE_OPTIONS "-Wall;-Wextra;-Werror;-Wconversion;-Wshadow")
install(TARGETS r2b4_slamtec LIBRARY DESTINATION .)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/SLAMTEC_LICENSE.txt"
              "${CMAKE_CURRENT_SOURCE_DIR}/UPSTREAM" "${ANGLE_PATCH}" DESTINATION .)
