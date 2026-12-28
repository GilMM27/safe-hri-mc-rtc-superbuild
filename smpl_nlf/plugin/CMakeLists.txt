cmake_minimum_required(VERSION 3.22)
project(smpl_nlf_plugin LANGUAGES CXX)

find_package(mc_rtc REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

add_plugin(SMPLNLF SMPLNLF.cpp)
target_compile_features(SMPLNLF PRIVATE cxx_std_17)
target_link_libraries(SMPLNLF PRIVATE rclcpp::rclcpp Threads::Threads
  ${std_msgs_TARGETS})

if(BUILD_TESTING)
  enable_testing()
  add_executable(ArticulatedKalmanFilterTest ArticulatedKalmanFilterTest.cpp)
  target_compile_features(ArticulatedKalmanFilterTest PRIVATE cxx_std_17)
  target_link_libraries(ArticulatedKalmanFilterTest PRIVATE mc_rtc::mc_rtc_utils)
  add_test(NAME ArticulatedKalmanFilterTest COMMAND ArticulatedKalmanFilterTest)
endif()
