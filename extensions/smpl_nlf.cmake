if(NOT WITH_SMPL_NLF)
  return()
endif()

if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT WITH_Kinova OR NOT WITH_SMPLH_PLAYBACK)
  message(FATAL_ERROR "WITH_SMPL_NLF requires Linux, WITH_Kinova and WITH_SMPLH_PLAYBACK")
endif()
if(NOT WITH_ROS_SUPPORT OR NOT ROS_IS_ROS2)
  message(FATAL_ERROR "WITH_SMPL_NLF requires ROS 2 (WITH_ROS_SUPPORT=ON)")
endif()
if(ROS_DISTRO)
  AptInstall(ros-${ROS_DISTRO}-std-msgs ros-${ROS_DISTRO}-rclpy)
endif()
AddProject(smpl_nlf_plugin
  SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../smpl_nlf/plugin"
  CMAKE_ARGS "-DCMAKE_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}"
  DEPENDS mc_rtc
  BUILD_ALWAYS ON
  SKIP_SYMBOLIC_LINKS NO_SOURCE_MONITOR)
option(WITH_SMPL_NLF_CAMERA "Build the Insta360 streamer for SMPL/NLF" ON)
if(WITH_SMPL_NLF_CAMERA)
  add_subdirectory(../smpl_nlf/camera smpl_nlf_camera)
endif()
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  ExternalProject_Add(smpl_nlf_native_probes
    SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../smpl_nlf"
    CMAKE_ARGS "-DCMAKE_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}"
               "-DMC_MUJOCO_SOURCE_DIR=${SOURCE_DESTINATION}/mc_mujoco/src"
               "-DMUJOCO_ROOT_DIR=${MUJOCO_ROOT_DIR}"
               "-DPython3_EXECUTABLE=${Python3_EXECUTABLE}"
    DEPENDS mc_mujoco
    TEST_COMMAND "${CMAKE_CTEST_COMMAND}" --output-on-failure
    INSTALL_COMMAND "")
endif()
install(DIRECTORY ../smpl_nlf ../smplh_playback DESTINATION share/smpl_nlf/python COMPONENT SMPLNLF
        FILES_MATCHING PATTERN "*.py" PATTERN "*.yaml" PATTERN "*.example.json"
        PATTERN "tests" EXCLUDE PATTERN "test_*.py" EXCLUDE PATTERN "__pycache__" EXCLUDE)
install(FILES ../smpl_nlf/camera/CMakeLists.txt
        DESTINATION share/smpl_nlf/python/smpl_nlf/camera COMPONENT SMPLNLF)
install(PROGRAMS ../smpl_nlf/smpl-nlf-live DESTINATION bin COMPONENT SMPLNLF)
