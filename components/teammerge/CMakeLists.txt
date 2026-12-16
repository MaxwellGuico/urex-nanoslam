set(TEAMMERGE_SOURCES teammerge.c tm_map.c tm_link.c)
set(TEAMMERGE_INCLUDES "include" "../../config")

if(COMMAND idf_component_register)
    idf_component_register(SRCS ${TEAMMERGE_SOURCES}
                           INCLUDE_DIRS ${TEAMMERGE_INCLUDES}
                           PRIV_INCLUDE_DIRS "."
                           REQUIRES nanoslam)
else()
    # Host build for unit tests (also builds the NanoSLAM sources it uses):
    #   cmake -S components/teammerge -B /tmp/teammerge-build
    #   cmake --build /tmp/teammerge-build && /tmp/teammerge-build/teammerge_tests
    cmake_minimum_required(VERSION 3.16)
    project(teammerge C)

    set(NS ${CMAKE_CURRENT_SOURCE_DIR}/../nanoslam)
    add_library(nanoslam_host STATIC
        ${NS}/icp/icp.c ${NS}/icp/icp_line.c ${NS}/scan.c)
    target_include_directories(nanoslam_host PUBLIC ${NS} ${NS}/icp ${NS}/ls-slam)
    target_compile_features(nanoslam_host PUBLIC c_std_11)
    target_link_libraries(nanoslam_host PUBLIC m)

    add_library(teammerge STATIC ${TEAMMERGE_SOURCES})
    target_include_directories(teammerge PUBLIC ${TEAMMERGE_INCLUDES} PRIVATE .)
    target_compile_options(teammerge PRIVATE -Wall -Wextra)
    target_link_libraries(teammerge PUBLIC nanoslam_host)

    enable_testing()
    add_executable(teammerge_tests tests/test_teammerge.c)
    target_include_directories(teammerge_tests PRIVATE .)
    target_link_libraries(teammerge_tests PRIVATE teammerge)
    target_compile_options(teammerge_tests PRIVATE -Wall -Wextra -UNDEBUG)
    add_test(NAME teammerge_tests COMMAND teammerge_tests)
    add_executable(link_tests tests/test_link.c)
    target_link_libraries(link_tests PRIVATE teammerge)
    target_compile_options(link_tests PRIVATE -Wall -Wextra -UNDEBUG)
    add_test(NAME link_tests COMMAND link_tests)
endif()
