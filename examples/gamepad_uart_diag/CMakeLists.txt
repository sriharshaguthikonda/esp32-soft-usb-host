cmake_minimum_required(VERSION 3.16)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/soft_usb_host")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(gamepad_uart_diag)
