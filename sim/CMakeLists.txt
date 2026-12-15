# Shared library for the Python tools in this folder: the firmware's own
# NanoSLAM ICP + scan projection and components/teammerge, built for the host.
#   cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release && cmake --build sim/build
cmake_minimum_required(VERSION 3.16)
project(teammerge_sim C)

set(NS ${CMAKE_CURRENT_SOURCE_DIR}/../components/nanoslam)
set(TM ${CMAKE_CURRENT_SOURCE_DIR}/../components/teammerge)

add_library(tmsim SHARED
    tm_ctypes.c
    ${TM}/teammerge.c ${TM}/tm_map.c
    ${NS}/icp/icp.c ${NS}/icp/icp_line.c ${NS}/scan.c)
target_include_directories(tmsim PRIVATE
    ${TM}/include ${TM} ${CMAKE_CURRENT_SOURCE_DIR}/../config
    ${NS} ${NS}/icp ${NS}/ls-slam)
target_compile_features(tmsim PRIVATE c_std_11)
# Count ICP distance checks to predict ESP32-S3 time
target_compile_definitions(tmsim PRIVATE ICP_LINE_COUNT_OPS)
target_link_libraries(tmsim PRIVATE m)
