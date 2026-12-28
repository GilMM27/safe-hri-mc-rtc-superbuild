cmake_minimum_required(VERSION 3.22)
project(smpl_nlf_plugin LANGUAGES CXX)

find_package(mc_rtc REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
find_path(MC_MUJOCO_INCLUDE_DIR mc_mujoco/SmplLiveInput.h REQUIRED)

add_plugin(SMPLNLF SMPLNLF.cpp)
target_include_directories(SMPLNLF PRIVATE "${MC_MUJOCO_INCLUDE_DIR}/mc_mujoco")
target_compile_features(SMPLNLF PRIVATE cxx_std_17)
target_link_libraries(SMPLNLF PRIVATE rclcpp::rclcpp Threads::Threads
  ${std_msgs_TARGETS})
