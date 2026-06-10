cmake_minimum_required(VERSION 4.0)
project(breakPoint)
set(ANDROID_ABI arm64-v8a)
set(CMAKE_CXX_STANDARD 20)
include_directories( / ${CMAKE_CURRENT_SOURCE_DIR}/include )

add_executable(breakPoint testHwBp.cpp)

add_executable(breakPointTarget testHwBpTarget.cpp)

add_executable(test test.cpp
GyroInject.cpp
src/ELFTools.cpp)

target_link_libraries(test PRIVATE log m atomic )

add_executable(testStep src/testStep.cpp
src/AospSensorHookResolver.cpp
src/KernelDriverSensorClient.cpp
src/SensorDataSimulator.cpp
src/ELFTools.cpp)

target_link_libraries(testStep PRIVATE log m atomic )

add_executable(testLocation src/testLocation.cpp
src/AospLocationHookResolver.cpp
src/KernelDriverLocationClient.cpp)

target_link_libraries(testLocation PRIVATE log m atomic )

add_executable(FindName FindThreadName.cpp)
