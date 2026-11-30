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
add_library(r2b4_slamtec SHARED
  bridge.cpp fixture_channel.cpp
  "${SDK}/src/sl_lidar_driver.cpp" "${SDK}/src/hal/thread.cpp"
  "${SDK}/src/sl_crc.cpp" "${SDK}/src/sl_serial_channel.cpp"
  "${SDK}/src/sl_lidarprotocol_codec.cpp" "${SDK}/src/sl_async_transceiver.cpp"
  "${SDK}/src/sl_tcp_channel.cpp" "${SDK}/src/sl_udp_channel.cpp"
  "${SDK}/src/dataunpacker/dataunpacker.cpp"
  "${SDK}/src/dataunpacker/unpacker/handler_normalnode.cpp"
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
