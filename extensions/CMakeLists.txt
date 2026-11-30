file(GLOB extension_dirs CONFIGURE_DEPENDS "*")
foreach(extension_dir ${extension_dirs})
  if(EXISTS "${extension_dir}/CMakeLists.txt")
    addextension(${extension_dir})
  endif()
  if(extension_dir MATCHES ".cmake$" AND NOT extension_dir MATCHES "kinova_position_SSM_PFL_controller.cmake$")
    include(${extension_dir})
  endif()
endforeach()

# The controller's optional contact logging uses a header installed by mc_mujoco.
include(${CMAKE_CURRENT_SOURCE_DIR}/kinova_position_SSM_PFL_controller.cmake)

if(WITH_SMPL_NLF)
  # A fresh prefix does not have the packages needed to configure these targets.
  AddProject(smpl_nlf_kinova_controllers
    SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../kinova_controllers"
    CMAKE_ARGS "-DCMAKE_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}"
    DEPENDS mc_rtc mc_mujoco mc_kinova human_robot_distance_api
    SKIP_SYMBOLIC_LINKS NO_SOURCE_MONITOR)
else()
  add_subdirectory(
    ${CMAKE_CURRENT_SOURCE_DIR}/../kinova_controllers
    ${CMAKE_CURRENT_BINARY_DIR}/kinova_controllers
  )
  if(WITH_SMPLH_PLAYBACK)
    add_dependencies(KinovaHoldController mc_mujoco)
    add_dependencies(KinovaSweepController mc_mujoco)
  endif()
endif()

if(WITH_SMPL_NLF)
  if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR NOT WITH_Kinova OR NOT WITH_SMPLH_PLAYBACK)
    message(FATAL_ERROR "WITH_SMPL_NLF requires Linux, WITH_Kinova and WITH_SMPLH_PLAYBACK")
  endif()
  smpl_nlf_patch(mc_mujoco mc_mujoco-live)
  smpl_nlf_patch(mc_mujoco mc_mujoco-profile mc_mujoco-live)
  smpl_nlf_patch(mc_mujoco mc_mujoco-live-topology mc_mujoco-profile)
  smpl_nlf_patch(kinova_position_SSM_PFL_controller kinova-position-damper)
  add_subdirectory(../smpl_nlf/camera smpl_nlf_camera)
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
endif()
