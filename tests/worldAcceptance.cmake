cmake_minimum_required(VERSION 3.21)
# The core can consume typed evidence, never the simulation state or hardware.
file(GLOB_RECURSE core include/robotmind/domain/* include/robotmind/ports/* include/robotmind/world/* src/world/* src/condition/*)
foreach(source IN LISTS core)
  file(READ "${source}" content)
  if(content MATCHES "SimWorld|robotmind/(adapters|provider|capability|body|device)/")
    message(FATAL_ERROR "World dependency violation in ${source}")
  endif()
endforeach()
foreach(scene delivery conflict)
  set(command "${inspector}" plan/V0.0.1/robot_c.json configs/providers.json configs/world.json configs/world-initial.json "configs/world-${scene}.json")
  foreach(run RANGE 1 2)
    execute_process(COMMAND ${command} RESULT_VARIABLE status OUTPUT_VARIABLE trace ERROR_VARIABLE diagnostic)
    if(NOT status EQUAL 0)
      message(FATAL_ERROR "${scene}: ${diagnostic}")
    endif()
    string(REGEX REPLACE "\"session_id\":[0-9]+" "\"session_id\":0" normalized "${trace}")
    if(run EQUAL 2 AND NOT previous STREQUAL normalized)
      message(FATAL_ERROR "Non-deterministic ${scene} replay")
    endif()
    set(previous "${normalized}")
  endforeach()
  file(WRITE "${output}/world-${scene}.jsonl" "${trace}")
  file(STRINGS "${output}/world-${scene}.jsonl" rows ENCODING UTF-8)
  set(truths "")
  set(statuses "")
  foreach(row IN LISTS rows)
    string(JSON value GET "${row}" condition truth)
    string(JSON status GET "${row}" status)
    list(APPEND truths "${value}")
    if(status)
      list(APPEND statuses "${status}")
    endif()
  endforeach()
  if(scene STREQUAL "delivery")
    set(expected "UNKNOWN;FALSE;UNKNOWN;UNKNOWN;UNKNOWN;UNKNOWN;UNKNOWN;UNKNOWN;UNKNOWN;TRUE;UNKNOWN;UNKNOWN")
    if(NOT statuses STREQUAL "WAITING;BEFORE_FENCE;WAITING;WAITING;WAITING;VERIFIED;VERIFIED")
      message(FATAL_ERROR "Unexpected window history: ${statuses}")
    endif()
  else()
    set(expected "UNKNOWN;TRUE;TRUE;UNKNOWN;TRUE;TRUE")
  endif()
  if(NOT truths STREQUAL expected)
    message(FATAL_ERROR "${scene}: ${truths}")
  endif()
endforeach()

# Exercise a real D assembly. The only path to the target is the camera's
# fixed mount, imported from the body under the base_link world frame.
file(WRITE "${output}/camera-world.json" [=[
{"schema_version":1,"world_config_revision":1,"world_frame":"base_link",
 "object":"bottle","surfaces":[],"tools":[],"zones":[],
 "sources":[{"id":"camera","authority":"primary","channels":["identity","pose"],"max_ttl_ms":600}]}
]=])
file(WRITE "${output}/camera-initial.json" [=[
{"object":"bottle","items":[{"channel":"identity","value":true},
 {"channel":"pose","frame":"camera_node","value":[0.2,0.1,-0.3]}]}
]=])
file(WRITE "${output}/camera-script.json" [=[
{"goal":{"parameters":{"o":"Object"},"condition":{"pred":"Located","args":[{"var":"o"}]}},
 "events":[{"op":"sample","at":1,"source":"camera","seq":1}]}
]=])
execute_process(COMMAND "${inspector}" plan/V0.0.1/robot_d.json configs/providers.json
  "${output}/camera-world.json" "${output}/camera-initial.json" "${output}/camera-script.json"
  RESULT_VARIABLE status OUTPUT_VARIABLE trace ERROR_VARIABLE diagnostic)
if(NOT status EQUAL 0 OR NOT trace MATCHES "\"truth\":\"TRUE\"")
  message(FATAL_ERROR "Body D localization failed: ${diagnostic} ${trace}")
endif()
