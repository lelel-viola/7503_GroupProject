cmake_minimum_required(VERSION 3.16)

# Reuse the motor / kinematics / servo drivers that live in chassis_firmware so the
# hardware side of this app is byte-for-byte the same code the micro-ROS app uses.
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../chassis_firmware/components")

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(chassis_serial)
