# The ref that triggered a tag build takes precedence when HEAD has multiple tags.
# An explicit override is useful for source archives without Git metadata.
set(MAPPING_VERSION "" CACHE STRING "Release tag (auto-detected if empty)")
if(MAPPING_VERSION STREQUAL "")
  if("$ENV{GITHUB_REF_TYPE}" STREQUAL "tag" AND NOT "$ENV{GITHUB_REF_NAME}" STREQUAL "")
    set(MAPPING_VERSION "$ENV{GITHUB_REF_NAME}")
  elseif(EXISTS "${CMAKE_SOURCE_DIR}/.git")
    find_package(Git QUIET)
    if(Git_FOUND)
      execute_process(COMMAND "${GIT_EXECUTABLE}" describe --tags --always
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" OUTPUT_VARIABLE MAPPING_VERSION
        OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
      # A subsequent cmake --build should notice checkout and tag changes too.
      if(IS_DIRECTORY "${CMAKE_SOURCE_DIR}/.git")
        file(GLOB_RECURSE tag_refs CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/.git/refs/tags/*")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
          "${CMAKE_SOURCE_DIR}/.git/HEAD" "${CMAKE_SOURCE_DIR}/.git/packed-refs" ${tag_refs})
        execute_process(COMMAND "${GIT_EXECUTABLE}" symbolic-ref -q HEAD
          WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}" OUTPUT_VARIABLE branch_ref
          OUTPUT_STRIP_TRAILING_WHITESPACE)
        if(branch_ref)
          set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
            "${CMAKE_SOURCE_DIR}/.git/${branch_ref}")
        endif()
      endif()
    endif()
  endif()
endif()
if(MAPPING_VERSION STREQUAL "")
  set(MAPPING_VERSION "0.0.0-dev")
endif()
# This value is also embedded in C++ and RC sources and used in artifact names.
if(NOT MAPPING_VERSION MATCHES "^[A-Za-z0-9][A-Za-z0-9._+-]*$")
  message(FATAL_ERROR "Unsupported release tag. Use e.g. v1.2.3 or v1.2.3-rc.1")
endif()
set(MAPPING_NUMERIC_VERSION 0.0.0)
set(MAPPING_DEB_VERSION "0.0.0+${MAPPING_VERSION}")
if(MAPPING_VERSION MATCHES "^[vV]?([0-9]+\\.[0-9]+\\.[0-9]+)(.*)$")
  set(MAPPING_NUMERIC_VERSION "${CMAKE_MATCH_1}")
  set(suffix "${CMAKE_MATCH_2}")
  if(suffix MATCHES "^-(alpha|beta|rc|pre)")
    string(REGEX REPLACE "^-" "~" suffix "${suffix}")
  endif()
  set(MAPPING_DEB_VERSION "${MAPPING_NUMERIC_VERSION}${suffix}")
endif()
string(REPLACE "_" "." MAPPING_DEB_VERSION "${MAPPING_DEB_VERSION}")
string(REPLACE "-" "+" MAPPING_DEB_VERSION "${MAPPING_DEB_VERSION}")
string(REPLACE "." "," MAPPING_FILE_VERSION "${MAPPING_NUMERIC_VERSION}")
set(MAPPING_VERSION_FILE "${CMAKE_BINARY_DIR}/metadata/VERSION")
file(CONFIGURE OUTPUT "${MAPPING_VERSION_FILE}" CONTENT "@MAPPING_VERSION@\n" @ONLY)
message(STATUS "Mapping GS ${MAPPING_VERSION}")
