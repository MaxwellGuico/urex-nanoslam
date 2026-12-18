# Onboard scan-to-map localisation (NDT, ICP, MCL, AMCL). Hardware-free, like
# components/nanoslam; the task glue lives in main/loc_task.c.
set(LOC_SOURCES map_loader.c localise.c ndt/ndt.c icp/icp_map.c mcl/mcl.c loc_gate.c loc_odom.c flow_odom.c loc_init.c ev_sender.c wall_heading.c head_logic.c)
set(LOC_INCLUDES ".")

if(COMMAND idf_component_register)
    idf_component_register(SRCS ${LOC_SOURCES}
                           INCLUDE_DIRS ${LOC_INCLUDES}
                           REQUIRES mavlink)
    target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-address-of-packed-member)
else()
    # Host build for unit tests:
    #   cmake -S components/localisation -B /tmp/loc-build
    #   cmake --build /tmp/loc-build && ctest --test-dir /tmp/loc-build --output-on-failure
    cmake_minimum_required(VERSION 3.16)
    project(localisation C)

    add_library(localisation STATIC ${LOC_SOURCES})
    target_include_directories(localisation PUBLIC ${LOC_INCLUDES})
    target_compile_features(localisation PUBLIC c_std_11)
    target_compile_options(localisation PRIVATE -Wall -Wextra)
    target_include_directories(localisation PUBLIC ../mavlink/include)
    target_compile_options(localisation PRIVATE -Wno-address-of-packed-member)
    target_link_libraries(localisation PUBLIC m)

    enable_testing()
    add_executable(loc_tests tests/test_localisation.c)
    target_link_libraries(loc_tests PRIVATE localisation)
    target_compile_options(loc_tests PRIVATE -Wall -Wextra -Wno-address-of-packed-member)
    target_compile_definitions(loc_tests PRIVATE
        LOC_TEST_MAPS="${CMAKE_CURRENT_SOURCE_DIR}/../../maps"
        LOC_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
    add_test(NAME loc_tests COMMAND loc_tests)

    # Wall-direction heading replay (laptop/localisation/wall_heading.py --check-c)
    add_executable(wall_heading_replay tests/wall_heading_replay.c)
    target_link_libraries(wall_heading_replay PRIVATE localisation)
    target_compile_options(wall_heading_replay PRIVATE -Wall -Wextra -O2)

    # Flight-log replay (laptop/localisation/replay.py): needs nanoslam's scan -> points
    set(NS ${CMAKE_CURRENT_SOURCE_DIR}/../nanoslam)
    add_executable(loc_replay tests/replay.c ${NS}/scan.c ${NS}/icp/icp.c ${NS}/icp/icp_line.c)
    target_include_directories(loc_replay PRIVATE ${NS} ${NS}/icp)
    target_link_libraries(loc_replay PRIVATE localisation)
    target_compile_options(loc_replay PRIVATE -O2 -Wno-address-of-packed-member)
endif()
