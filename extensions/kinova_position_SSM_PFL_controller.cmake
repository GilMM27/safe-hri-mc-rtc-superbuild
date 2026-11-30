include(${CMAKE_CURRENT_LIST_DIR}/human_robot_distance_api.cmake)

set(SMPLH_FORCE_LOG_ARGS)
if(WITH_SMPLH_PLAYBACK)
  set(SMPLH_FORCE_LOG_ARGS mc_mujoco)
endif()

AddProject(kinova_position_SSM_PFL_controller
  GITHUB GilMM27/kinova_position_SSM_PFL_controller
  GIT_TAG 968e6790af82d595ed9b06586ecd6e557b10ffc7
  CMAKE_ARGS -DWITH_SMPLH_CONTACT_LOGGING=${WITH_SMPLH_PLAYBACK}
  DEPENDS mc_rtc human_robot_distance_api ${SMPLH_FORCE_LOG_ARGS}
)
