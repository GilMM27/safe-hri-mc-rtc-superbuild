cmake_minimum_required(VERSION 3.20)
project(ssmpfl_position_prototype LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(mc_rtc REQUIRED)
set(SSMPFL_MC_RTC_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/mc_rtc" CACHE PATH
    "mc_rtc source tree containing the integrated position function")
add_executable(ssmpfl_position_prototype prototype.cpp)
target_link_libraries(ssmpfl_position_prototype PRIVATE mc_rtc::mc_solver)
target_include_directories(ssmpfl_position_prototype PRIVATE ${SSMPFL_MC_RTC_SOURCE_DIR}/src/mc_solver)
enable_testing()
add_test(NAME ssmpfl_position_hard COMMAND ssmpfl_position_prototype)
add_test(NAME ssmpfl_position_soft COMMAND ssmpfl_position_prototype soft)

add_subdirectory(controller)
target_include_directories(KinovaPositionSSMPFLDamperController PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR} ${SSMPFL_MC_RTC_SOURCE_DIR}/src/mc_solver)
