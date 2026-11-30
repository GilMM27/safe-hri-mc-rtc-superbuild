execute_process(COMMAND "${GIT_EXECUTABLE}" apply --reverse --check "${PATCH}"
                WORKING_DIRECTORY "${SOURCE}" RESULT_VARIABLE applied ERROR_QUIET)
if(NOT applied EQUAL 0)
  execute_process(COMMAND "${GIT_EXECUTABLE}" apply "${PATCH}"
                  WORKING_DIRECTORY "${SOURCE}" COMMAND_ERROR_IS_FATAL ANY)
endif()
