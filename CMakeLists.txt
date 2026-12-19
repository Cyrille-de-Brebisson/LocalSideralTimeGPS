# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)

set(EXTRA_COMPONENT_DIRS "$ENV{IDF_PATH}/examples/bluetooth/common/ble_uart")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp_eqcontrol)
idf_build_set_property(COMPILE_OPTIONS "-Wno-misleading-indentation" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-Wno-missing-field-initializers" APPEND)
idf_build_set_property(COMPILE_OPTIONS "-I$ENV{IDF_PATH}" APPEND)
