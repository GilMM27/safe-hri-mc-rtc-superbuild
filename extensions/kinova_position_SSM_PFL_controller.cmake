include(${CMAKE_CURRENT_LIST_DIR}/human_robot_distance_api.cmake)

set(SMPLH_FORCE_LOG_ARGS)
if(WITH_SMPLH_PLAYBACK)
  set(SMPLH_FORCE_LOG_ARGS mc_mujoco)
endif()

# Pin the fork commit containing the live integration.
if(WITH_SMPL_NLF)
  set(kinova_position_SSM_PFL_controller_GIT_TAG 19deca825da5bc645952b731b3c170f1e5da6b07)
else()
  set(kinova_position_SSM_PFL_controller_GIT_TAG origin/fix/ssmpfl-fixed-pair-api)
endif()
AddProject(kinova_position_SSM_PFL_controller
  GITHUB GilMM27/kinova_position_SSM_PFL_controller
  GIT_TAG ${kinova_position_SSM_PFL_controller_GIT_TAG}
  CMAKE_ARGS -DWITH_SMPLH_CONTACT_LOGGING=${WITH_SMPLH_PLAYBACK}
  DEPENDS mc_rtc human_robot_distance_api ${SMPLH_FORCE_LOG_ARGS}
)
