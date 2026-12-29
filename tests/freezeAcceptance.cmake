cmake_minimum_required(VERSION 3.21)
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)
foreach(key debug_dir release_dir output)
  if(NOT DEFINED ${key} OR "${${key}}" STREQUAL "")
    message(FATAL_ERROR "Missing ${key}")
  endif()
  get_filename_component(${key} "${${key}}" ABSOLUTE)
endforeach()
execute_process(COMMAND "${Python3_EXECUTABLE}" -B tests/acceptance/freeze.py
  "${debug_dir}" "${release_dir}" "${output}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_LIST_DIR}/.."
  COMMAND_ERROR_IS_FATAL ANY)
