# tests/refusal_creates_nothing.cmake -- runs a program that must REFUSE and checks the refusal was real: a non-zero exit, the refusal's words in its output, and
# NOTHING created at the path it refused to use. Run by GeoFetchExe.RefusesACacheInsideAGitWorkTree and PartImportExe.RefusesAStoreInsideAGitWorkTree.
#
# Why not PASS_REGULAR_EXPRESSION alone: ctest then judges by the words only, so a tool that printed its refusal and created the cache (or store) anyway
# would pass. The SdkInstall refusal test had the same blind spot (gate 52, 2026-11-23).
#
#   cmake -DCMDLINE=<program>|<arg>|<arg>... -DPHRASE=<words in its output> -DMUST_NOT_EXIST=<path> -P refusal_creates_nothing.cmake
# CMDLINE is the program (not named COMMAND: inside if() that word is a CMake keyword) and its arguments joined with '|' (no argument holds one). MUST_NOT_EXIST is the path the program refuses: it must not exist
# before the run (a leftover from an earlier failed run is reported, not removed: it may be somebody's) and must not exist after it.
# The words are looked for with runs of white space folded to one space: CMake and the tools wrap their lines at different widths.

if(NOT CMDLINE OR NOT PHRASE OR NOT MUST_NOT_EXIST)
    message(FATAL_ERROR "refusal_creates_nothing: CMDLINE, PHRASE and MUST_NOT_EXIST are all required")
endif()
if(EXISTS "${MUST_NOT_EXIST}")
    message(FATAL_ERROR "refusal_creates_nothing: '${MUST_NOT_EXIST}' exists before the run (left by an earlier failed run?). Remove it by hand and run again.")
endif()
string(REPLACE "|" ";" command_list "${CMDLINE}")
execute_process(COMMAND ${command_list} RESULT_VARIABLE rc OUTPUT_VARIABLE out ERROR_VARIABLE err)
string(REGEX REPLACE "[ \t\r\n]+" " " flat "${out} ${err}")

set(problems "")
if(rc EQUAL 0)
    string(APPEND problems "it exited 0 (a refusal exits non-zero); ")
endif()
if(NOT flat MATCHES "${PHRASE}")
    string(APPEND problems "the output does not match '${PHRASE}': ${flat}; ")
endif()
if(EXISTS "${MUST_NOT_EXIST}")
    string(APPEND problems "'${MUST_NOT_EXIST}' exists after the run: it refused and created it anyway (left in place, remove it by hand); ")
endif()
if(problems)
    message(FATAL_ERROR "refusal_creates_nothing: ${problems}")
endif()
message(STATUS "refused: exit ${rc}, '${PHRASE}' said, '${MUST_NOT_EXIST}' not created")
