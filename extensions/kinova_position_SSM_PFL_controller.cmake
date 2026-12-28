include(${CMAKE_CURRENT_LIST_DIR}/human_robot_distance_api.cmake)

set(SMPLH_FORCE_LOG_ARGS)
if(WITH_SMPLH_PLAYBACK)
  set(SMPLH_FORCE_LOG_ARGS mc_mujoco)
endif()
set(BOTA_HARDWARE_DEPENDS)
if(WITH_Kinova AND WITH_Kinova_Bota)
  set(BOTA_HARDWARE_DEPENDS bota_driver_ros2 mc_kinova)
endif()

AddProject(
  kinova_position_SSM_PFL_controller
  GITHUB GilMM27/kinova_position_SSM_PFL_controller
  GIT_TAG origin/main
  CMAKE_ARGS -DWITH_SMPLH_CONTACT_LOGGING=${WITH_SMPLH_PLAYBACK}
             -DWITH_BOTA_HARDWARE=${WITH_Kinova_Bota}
  DEPENDS mc_rtc human_robot_distance_api ${SMPLH_FORCE_LOG_ARGS}
                 ${BOTA_HARDWARE_DEPENDS}
)
