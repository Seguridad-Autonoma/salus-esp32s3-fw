cmake_minimum_required(VERSION 3.22)
set(IDF_TARGET esp32s3)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/salus_board"
                         "${CMAKE_CURRENT_LIST_DIR}/../../components/salus_bus")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(salus_relay_bench_j9_3)
