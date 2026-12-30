# ESP-IDF project: C5 Corvette J1850 VPW -> CAN bridge, channels configured over Bluetooth LE.
cmake_minimum_required(VERSION 3.22)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(j1850_can_bridge_ble)
