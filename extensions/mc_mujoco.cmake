set(MUJOCO_VERSION 3.5.0)

if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
  set(MUJOCO_URL "https://github.com/deepmind/mujoco/releases/download/${MUJOCO_VERSION}/mujoco-${MUJOCO_VERSION}-linux")
  if(${CMAKE_SYSTEM_PROCESSOR} MATCHES "arm")
    set(MUJOCO_URL "${MUJOCO_URL}-aarch64.tar.gz")
  else()
    set(MUJOCO_URL "${MUJOCO_URL}-x86_64.tar.gz")
  endif()
  DownloadFile("${MUJOCO_URL}" "${CMAKE_CURRENT_BINARY_DIR}/mujoco/mujoco.tar.gz" "")
  file(ARCHIVE_EXTRACT
        INPUT "${CMAKE_CURRENT_BINARY_DIR}/mujoco/mujoco.tar.gz"
        DESTINATION "${CMAKE_CURRENT_BINARY_DIR}/mujoco"
  )
  set(MUJOCO_ROOT_DIR "${CMAKE_CURRENT_BINARY_DIR}/mujoco/mujoco-${MUJOCO_VERSION}")
else()
  if(NOT DEFINED MUJOCO_ROOT_DIR)
    message(FATAL_ERROR "MuJoCo must be installed manually on your platform, you must then defined MUJOCO_ROOT_DIR")
  endif()
endif()

AptInstall(libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev libglew-dev)

option(WITH_SMPLH_PLAYBACK "Enable native SMPL-H cache playback in mc_mujoco (Linux)" OFF)
include(${CMAKE_CURRENT_LIST_DIR}/human_robot_distance_api.cmake)
if(WITH_SMPLH_PLAYBACK)
  if(NOT UNIX OR APPLE)
    message(FATAL_ERROR "The native SMPL-H bridge currently requires Linux")
  endif()
endif()

# Pin the fork commit containing the live integration.
if(WITH_SMPL_NLF)
  set(mc_mujoco_GIT_TAG 74193e7938c008934bdd915945d88b686ec84c26)
else()
  set(mc_mujoco_GIT_TAG origin/feat/ssmpfl-collision-geometry-config)
endif()
AddProject(mc_mujoco
  GITHUB GilMM27/mc_mujoco
  GIT_TAG ${mc_mujoco_GIT_TAG}
  CMAKE_ARGS -DMUJOCO_ROOT_DIR=${MUJOCO_ROOT_DIR}
  DEPENDS mc_rtc human_robot_distance_api
)
