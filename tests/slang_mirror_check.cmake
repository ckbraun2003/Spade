# SlangMirror.UnbuiltShadersCompileAndABrokenCopyIsRefused (tests/CMakeLists.txt): the .slang files under engine/shaders that no
# kernel build compiles. Of the 80 there, 78 are compiled by some kernel build (a kernel the CMake names, or a module such a kernel
# imports); two are not, found by following every `import` from every kernel the CMake names:
#   - engine/shaders/surface_pattern.slang, the Slang twin of render/surface_pattern.hpp: a module with no entry point, imported only by
#   - engine/shaders/kernels/raster_background.slang, the GPU raster's background pass: a compute kernel no CMake file registers.
# Without this check an edit to either can be wrong and nothing says so (the carbon weave added thirty lines to the first).
#   - MODULE (-DSRC): compiled by the pinned slangc as a module (`slangc x.slang -o x.slang-module`: every function body is type-checked,
#     entry point or not); the real file must compile and write a module, and a copy with one wrong identifier in the hash and a copy with
#     one in the carbon branch must each be REFUSED with slangc's message naming it. The two refusals prove the check can fail, and that it
#     reads the bodies: if the text a case replaces moves, the case fails with "marker not found" instead of quietly testing nothing.
#   - KERNELS (-DKERNELS, a "|" list): each is compiled the way the kernel build compiles any kernel (cmake/SpadeSlang.cmake's
#     spade_slang_kernel: -target spirv -profile <its SPADE_SLANG_PROFILE> -fp-mode precise, the same two -I folders); the real file must
#     compile and write SPIR-V. It is a list on purpose: a new .slang no build compiles is added here, and the next review of this list
#     (every .slang reachable from no kernel the CMake names) is the rule that finds it.
# The work folder is removed at the end, pass or fail (RULES: a test removes what it writes).
#
#   cmake -DSLANGC=<slangc> -DSRC=<surface_pattern.slang> -DKERNELS=<a.slang|b.slang> -DSLANG_CMAKE=<cmake/SpadeSlang.cmake>
#         -DINC_SHARED=<engine/shaders/shared> -DINC_SHADERS=<engine/shaders> -DWORK_DIR=<dir in the build tree>
#         -P slang_mirror_check.cmake
cmake_minimum_required(VERSION 3.28)

foreach(var SLANGC SRC KERNELS SLANG_CMAKE INC_SHARED INC_SHADERS WORK_DIR)
    if(NOT DEFINED ${var} OR "${${var}}" STREQUAL "")
        message(FATAL_ERROR "SlangMirror: -D${var}= is required")
    endif()
endforeach()
foreach(path SLANGC SRC SLANG_CMAKE)
    if(NOT EXISTS "${${path}}")
        message(FATAL_ERROR "SlangMirror: ${path} does not exist: ${${path}}")
    endif()
endforeach()
file(REMOVE_RECURSE "${WORK_DIR}")
file(MAKE_DIRECTORY "${WORK_DIR}")

# Every failure goes through here: the work folder is removed first, so a failing run leaves nothing behind either.
function(fail text)
    file(REMOVE_RECURSE "${WORK_DIR}")
    message(FATAL_ERROR "SlangMirror: ${text}")
endfunction()

# Run slangc with `args`; the exit code and everything it printed come back.
function(run_slangc rc_var text_var)
    execute_process(
        COMMAND "${SLANGC}" ${ARGN}
        RESULT_VARIABLE rc
        OUTPUT_VARIABLE printed
        ERROR_VARIABLE printed_err)
    set(${rc_var} "${rc}" PARENT_SCOPE)
    set(${text_var} "${printed}${printed_err}" PARENT_SCOPE)
endfunction()

# Compile `in` as a module into `out`.
function(slang_module in out rc_var text_var)
    run_slangc(rc text "${in}" -o "${out}" -I "${INC_SHARED}" -I "${INC_SHADERS}")
    set(${rc_var} "${rc}" PARENT_SCOPE)
    set(${text_var} "${text}" PARENT_SCOPE)
endfunction()

# The kernel build's profile, read from the file that sets it, so the two cannot drift.
file(STRINGS "${SLANG_CMAKE}" profile_line REGEX "^set\\(SPADE_SLANG_PROFILE \"[^\"]+\"\\)")
list(LENGTH profile_line profile_lines)
if(NOT profile_lines EQUAL 1)
    fail("expected one `set(SPADE_SLANG_PROFILE \"...\")` line in ${SLANG_CMAKE}, found ${profile_lines}")
endif()
string(REGEX REPLACE "^set\\(SPADE_SLANG_PROFILE \"([^\"]+)\"\\)" "\\1" profile "${profile_line}")

# 1. The real module compiles.
slang_module("${SRC}" "${WORK_DIR}/real.slang-module" rc text)
if(NOT rc EQUAL 0)
    fail("${SRC} does not compile with slangc (exit ${rc}):\n${text}")
endif()
if(NOT EXISTS "${WORK_DIR}/real.slang-module")
    fail("slangc exited 0 but wrote no module for ${SRC}")
endif()
file(SIZE "${WORK_DIR}/real.slang-module" module_bytes)
if(module_bytes EQUAL 0)
    fail("slangc wrote an empty module for ${SRC}")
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
        fail("case ${case}: marker not found in ${SRC} (the text moved: update this check):\n  ${case_${case}_marker}")
    endif()
    string(REPLACE "${case_${case}_marker}" "${case_${case}_broken}" broken "${body}")
    file(WRITE "${WORK_DIR}/${case}.slang" "${broken}")
    slang_module("${WORK_DIR}/${case}.slang" "${WORK_DIR}/${case}.slang-module" rc text)
    if(rc EQUAL 0)
        fail("case ${case}: slangc ACCEPTED a copy with '${case_${case}_name}' in it; the check cannot fail")
    endif()
    string(FIND "${text}" "${case_${case}_name}" named)
    if(named EQUAL -1)
        fail("case ${case}: slangc refused the copy (exit ${rc}) but its message does not name '${case_${case}_name}':\n${text}")
    endif()
endforeach()

# 3. Each unbuilt kernel compiles the way the kernel build compiles one.
string(REPLACE "|" ";" kernel_list "${KERNELS}")
set(kernel_report "")
foreach(kernel IN LISTS kernel_list)
    if(NOT EXISTS "${kernel}")
        fail("kernel ${kernel} does not exist (renamed or deleted: update tests/CMakeLists.txt)")
    endif()
    get_filename_component(kernel_name "${kernel}" NAME_WE)
    set(spv "${WORK_DIR}/${kernel_name}.spv")
    run_slangc(rc text "${kernel}" -target spirv -profile ${profile} -fp-mode precise
               -I "${INC_SHARED}" -I "${INC_SHADERS}" -o "${spv}")
    if(NOT rc EQUAL 0)
        fail("kernel ${kernel} does not compile with slangc (exit ${rc}):\n${text}")
    endif()
    if(NOT EXISTS "${spv}")
        fail("slangc exited 0 but wrote no SPIR-V for ${kernel}")
    endif()
    file(SIZE "${spv}" spv_bytes)
    if(spv_bytes EQUAL 0)
        fail("slangc wrote an empty SPIR-V file for ${kernel}")
    endif()
    string(APPEND kernel_report " ${kernel_name} (${spv_bytes} bytes)")
endforeach()

file(REMOVE_RECURSE "${WORK_DIR}")
message(STATUS "SlangMirror: ${SRC} compiles (${module_bytes} bytes); both broken copies are refused; kernels:${kernel_report}")
