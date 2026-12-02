# SlangMirror.SurfacePatternCompilesAndACopyWithAnErrorIsRefused (tests/CMakeLists.txt): engine/shaders/surface_pattern.slang is the
# Slang twin of render/surface_pattern.hpp, a module with no entry point that no kernel imports yet, so the kernel build never
# compiles it. Without this check an edit to it (the carbon weave added thirty lines) can be wrong and nothing says so. slangc,
# the pinned compiler the kernel build uses, compiles it here as a module (`slangc x.slang -o x.slang-module`: every function body
# is type-checked, entry point or not). Three cases:
#   - the real file compiles and writes a module;
#   - a copy with one wrong identifier in the hash (the integer part every kind shares) is REFUSED, and slangc's message names it;
#   - a copy with one wrong identifier in the carbon branch (the newest code) is REFUSED, and slangc's message names it.
# The two refusals prove the check can fail, and that it reads the file's bodies: if the text a case replaces is moved or reworded
# the case fails with "marker not found", so it cannot quietly stop testing.
#
#   cmake -DSLANGC=<slangc> -DSRC=<surface_pattern.slang> -DINC_SHARED=<engine/shaders/shared> -DINC_SHADERS=<engine/shaders>
#         -DWORK_DIR=<dir in the build tree> -P slang_mirror_check.cmake
cmake_minimum_required(VERSION 3.28)

foreach(var SLANGC SRC INC_SHARED INC_SHADERS WORK_DIR)
    if(NOT DEFINED ${var} OR "${${var}}" STREQUAL "")
        message(FATAL_ERROR "SlangMirror: -D${var}= is required")
    endif()
endforeach()
foreach(path SLANGC SRC)
    if(NOT EXISTS "${${path}}")
        message(FATAL_ERROR "SlangMirror: ${path} does not exist: ${${path}}")
    endif()
endforeach()
file(REMOVE_RECURSE "${WORK_DIR}")
file(MAKE_DIRECTORY "${WORK_DIR}")

# Compile `in` as a module into `out`; the exit code and everything slangc printed come back.
function(slang_module in out rc_var text_var)
    execute_process(
        COMMAND "${SLANGC}" "${in}" -o "${out}" -I "${INC_SHARED}" -I "${INC_SHADERS}"
        RESULT_VARIABLE rc
        OUTPUT_VARIABLE printed
        ERROR_VARIABLE printed_err)
    set(${rc_var} "${rc}" PARENT_SCOPE)
    set(${text_var} "${printed}${printed_err}" PARENT_SCOPE)
endfunction()

# 1. The real mirror compiles.
slang_module("${SRC}" "${WORK_DIR}/real.slang-module" rc text)
if(NOT rc EQUAL 0)
    message(FATAL_ERROR "SlangMirror: ${SRC} does not compile with slangc (exit ${rc}):\n${text}")
endif()
if(NOT EXISTS "${WORK_DIR}/real.slang-module")
    message(FATAL_ERROR "SlangMirror: slangc exited 0 but wrote no module for ${SRC}")
endif()
file(SIZE "${WORK_DIR}/real.slang-module" module_bytes)
if(module_bytes EQUAL 0)
    message(FATAL_ERROR "SlangMirror: slangc wrote an empty module for ${SRC}")
endif()

# 2. A copy with one deliberate error is refused, naming it.
file(READ "${SRC}" body)
set(case_names hash carbon)
set(case_hash_marker "return (word >> 22u) ^ word;")
set(case_hash_broken "return (word >> 22u) ^ wordx;")
set(case_hash_name "wordx")
set(case_carbon_marker "const float2 pz = pattern_phase_filtered(position.z * inv, footprint.z * inv);")
set(case_carbon_broken "const float2 pz = pattern_phase_filtered(position.z * inv, footprint.z * invx);")
set(case_carbon_name "invx")
foreach(case IN LISTS case_names)
    string(FIND "${body}" "${case_${case}_marker}" at)
    if(at EQUAL -1)
        message(FATAL_ERROR "SlangMirror: case ${case}: marker not found in ${SRC} (the text moved: update this check):\n  ${case_${case}_marker}")
    endif()
    string(REPLACE "${case_${case}_marker}" "${case_${case}_broken}" broken "${body}")
    file(WRITE "${WORK_DIR}/${case}.slang" "${broken}")
    slang_module("${WORK_DIR}/${case}.slang" "${WORK_DIR}/${case}.slang-module" rc text)
    if(rc EQUAL 0)
        message(FATAL_ERROR "SlangMirror: case ${case}: slangc ACCEPTED a copy with '${case_${case}_name}' in it; the check cannot fail")
    endif()
    string(FIND "${text}" "${case_${case}_name}" named)
    if(named EQUAL -1)
        message(FATAL_ERROR "SlangMirror: case ${case}: slangc refused the copy (exit ${rc}) but its message does not name '${case_${case}_name}':\n${text}")
    endif()
endforeach()

message(STATUS "SlangMirror: ${SRC} compiles (${module_bytes} bytes); both broken copies are refused")
