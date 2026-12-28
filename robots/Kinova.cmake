option(WITH_Kinova "Build Kinova support" OFF)
option(WITH_Kinova_Bota "Build Kinova with Bota force/torque sensor support" OFF)

if(NOT WITH_Kinova)
  if(WITH_Kinova_Bota)
    message(FATAL_ERROR "WITH_Kinova_Bota requires WITH_Kinova")
  endif()
  return()
endif()

if(NOT WITH_ROS_SUPPORT OR NOT ROS_IS_ROS2)
  message(FATAL_ERROR "ROS2 support is required to use the Kinova robot")
endif()

AddCatkinProject(
  ros_kortex
  GITHUB Kinovarobotics/ros2_kortex
  GIT_TAG origin/${ROS_DISTRO}
  WORKSPACE data_ws INSTALL_DEPENDENCIES
)

set(MC_KINOVA_DEPENDS mc_rtc ros_kortex)
if(WITH_Kinova_Bota)
  AddCatkinProject(
    bota_driver_ros2
    GIT_REPOSITORY https://gitlab.com/botasys/drivers/bota_driver_ros2.git
    GIT_TAG origin/main
    WORKSPACE data_ws INSTALL_DEPENDENCIES
  )
  AddProject(
    mc_robot_tools
    GITHUB isri-aist/mc_robot_tools
    GIT_TAG origin/main
    CMAKE_ARGS -DWITH_BOTA_SENSOR=ON
    DEPENDS mc_rtc bota_driver_ros2
  )
  list(APPEND MC_KINOVA_DEPENDS mc_robot_tools)
endif()

AddProject(
  mc_kinova
  GITHUB isri-aist/mc_kinova
  GIT_TAG origin/main
  DEPENDS ${MC_KINOVA_DEPENDS}
)

AddProject(
  mc_kortex
  GITHUB mathieu-celerier/mc_kortex
  GIT_TAG origin/main
  DEPENDS mc_rtc ros_kortex
)
