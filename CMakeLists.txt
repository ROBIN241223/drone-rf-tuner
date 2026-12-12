cmake_minimum_required(VERSION 3.16)
project(drone_rf_tuner LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets Charts SerialPort)

# fw/ = the flight controller's own protocol and rate-loop code (refresh with sync_fw.sh)
add_executable(rf_tuner src/main.cpp src/tuner_window.cpp src/tuner_window.h
    fw/src/fc_rftlm.c fw/src/fc_devscan.c fw/src/fc_rate.c)
target_include_directories(rf_tuner PRIVATE fw/include)
target_link_libraries(rf_tuner PRIVATE Qt6::Widgets Qt6::Charts Qt6::SerialPort m)
