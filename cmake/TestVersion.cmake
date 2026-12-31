execute_process(COMMAND "${EXE}" --version OUTPUT_VARIABLE version
  OUTPUT_STRIP_TRAILING_WHITESPACE COMMAND_ERROR_IS_FATAL ANY)
if(NOT version STREQUAL "Mapping GS ${EXPECTED}")
  message(FATAL_ERROR "Incorrect version '${version}', expected '${EXPECTED}'")
endif()
