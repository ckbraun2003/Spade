# spade_sandbox -- the engine's reference application (SL10-SL13, Plan C).
#
# SL2b: this target may include only headers the engine INSTALLS and may link
# only spade:: targets, plus -- from task C2 -- the windowing vendor targets.
# That is why the engine link list below is aliases and nothing else: no
# spade_render, no relative include into engine/, no vendor target beyond the
# two the window genuinely needs.
#
# ⚠⚠ THE WINDOWING DEPENDENCIES ARE LINKED ONLY WHEN THERE IS A BACKEND, AND
# THAT IS A LINK-CORRECTNESS DECISION RATHER THAN A SIZE ONE. ImGui's OpenGL3
# backend references GL symbols at LINK time even when no GL call of ours is
# reached. On an image with no GL (measured 2026-09-18 on a Linux CI image --
# GL_HEADERS_PRESENT=no, X11=no, EGL=no) GLFW is built with no backend, so
# linking imgui there would fail the link for a window nobody asked it to open.
#
# With SPADE_GLFW_HAS_BACKEND=0 this target links neither, compiles
# gl_target_sink.cpp with its GL half guarded out, and the sandbox REFUSES at
# runtime with the cause named. A missing capability refuses, never degrades.
#
# ⭐ gl_target_sink.cpp is in the source list UNCONDITIONALLY. Its conversion,
# its frame budget and its refusal path are logic, and they keep their Linux
# compile coverage; only the code that touches GLFW/GL/ImGui sits behind the
# guard. That is the mitigation plan-c-sandbox.md names for this task.

add_executable(spade_sandbox
    main.cpp
    # Where the app finds its assets, and what a bare launch opens (L73a); the message box and the browser.
    app_paths.cpp
    app_host.cpp
    gl_target_sink.cpp
    # The drone sim box's setup and its one frame function, shared by the
    # window and the live smoke.
    scene_sessions.cpp
    # The tour's chapter 4: the row of four shapes under L68's contact tumbling, drawn (bodies_sim.hpp is the tested half).
    bodies_session.cpp
    # --live-smoke: the recorded tour (scripts/live-smoke.ps1). Its verdict
    # machinery is display-free in live_smoke.hpp and tested in spade_tests.
    live_tour.cpp
    # --editor: the editor's window. Its decisions are display-free in
    # editor_workspace.hpp and tested in spade_tests; these draw them.
    editor_session.cpp
    editor_panels_ui.cpp
)

target_link_libraries(spade_sandbox PRIVATE
    spade::core
    spade::world
    spade::render
    # The drone sim box steps a Simulation (drone_sim.hpp) -- the first scene
    # in the sandbox that does.
    spade::sim
    # The editor composes and runs scene files (compose_file(), instantiate()).
    spade::scene
    # The editor draws a model's parts (N12, vehicle_draw.hpp).
    spade::render_parts
    # The live smoke's airflow chapter asks LiveRun for the drone-box run.
    spade::analysis
    # The editor's gizmo and keymap, header-only and shared with KAT's editor (engine/editing/).
    spade::editing
    # The keymap's text reader, the one compiled piece (engine/editing/keymap_reader.cpp): the default and the user's file are read through it.
    spade::editing_reader
    # The editor imports glTF (N15, editor_import.hpp): Core's readers, installed
    # and exported, so the standalone build finds them too. Never the step's:
    # MeshImport.TheStepNeverLinksTheReaders pins spade_sim.
    spade::mesh_import
)

if(SPADE_RENDER_GL)
    # The PRIMARY render path. Linked only when the option is on; with it off
    # the sandbox still builds and runs on raster_cpu, which is exactly what
    # "the cpu is the fallback" has to mean for a build with no GL at all.
    target_link_libraries(spade_sandbox PRIVATE spade::render_gl)
    target_compile_definitions(spade_sandbox PRIVATE SPADE_SANDBOX_HAS_GPU=1)
else()
    target_compile_definitions(spade_sandbox PRIVATE SPADE_SANDBOX_HAS_GPU=0)
endif()

target_compile_features(spade_sandbox PRIVATE cxx_std_23)

# The version header (L73a): spade::version::kString for --version and About.
target_link_libraries(spade_sandbox PRIVATE spade_version)

# live_tour.cpp has so many template instantiations (the tour chapters, one lambda each) that a /Od /Zi debug object
# passes the PE/COFF 65535-section limit (C1128). /bigobj lifts it; this one file only, so no other object changes.
if(MSVC)
    set_source_files_properties(live_tour.cpp PROPERTIES COMPILE_OPTIONS /bigobj)
endif()

# Run air on the GPU (slice 3; the lead's grant, 2026-10-27): the editor's
# window starts Run air through spike/airflow's start_live_run()
# (editor_air_gpu.hpp). The root adds spike/airflow after this directory, under
# the same option, so the runner is linked by name: that resolves when CMake
# generates, not here.
if(SPADE_VULKAN)
    target_link_libraries(spade_sandbox PRIVATE spade_airflow_runner)
    target_compile_definitions(spade_sandbox PRIVATE SPADE_EDITOR_AIR_GPU=1)
endif()

if(WIN32)
    # GetProcessMemoryInfo, for the memory figure the user asked to sit beside
    # the fps. Linked OUTSIDE the backend guard on purpose: working_set_bytes()
    # is declared unconditionally, so it must link in a no-backend build too --
    # a symbol that resolves on only one configure path fails at somebody
    # else's link rather than at mine.
    target_link_libraries(spade_sandbox PRIVATE psapi)
endif()

if(SPADE_GLFW_HAS_BACKEND)
    target_compile_definitions(spade_sandbox PRIVATE
        SPADE_SANDBOX_HAS_GL=1
        # glfw3.h:241 pulls <GL/gl.h> without this, which is what broke the
        # no-GL-headers probe until the macro was added. Kept here as well as
        # on the imgui target because THIS target includes glfw3.h itself, and
        # a definition that arrives only transitively is one refactor from
        # vanishing.
        GLFW_INCLUDE_NONE
    )
    target_link_libraries(spade_sandbox PRIVATE glfw imgui)

    if(WIN32)
        target_compile_definitions(spade_sandbox PRIVATE
            # TARGET-scoped, never directory-scoped: windows.h's unguarded
            # min/max macros shadow GLM's quaternion_exponential.inl, which is
            # the same defect CMakeLists.txt already records against v1.
            NOMINMAX
            WIN32_LEAN_AND_MEAN
        )
        # GL 1.1 -- glGenTextures/glBindTexture/glTexImage2D/glTexParameteri and
        # the GL_RGBA/GL_LINEAR constants -- is what this target calls, and
        # opengl32 is where Windows exports it. Everything above 1.1 is ImGui's
        # problem and ImGui loads it itself.
        target_link_libraries(spade_sandbox PRIVATE opengl32)
    else()
        find_package(OpenGL QUIET)
        if(OpenGL_FOUND)
            target_link_libraries(spade_sandbox PRIVATE OpenGL::GL)
        endif()
    endif()
else()
    target_compile_definitions(spade_sandbox PRIVATE SPADE_SANDBOX_HAS_GL=0)
    message(STATUS
        "spade_sandbox: no windowing backend (SPADE_GLFW_HAS_BACKEND=0). "
        "The target builds and --headless works; the window refuses at runtime with the cause.")
endif()

# SpadeEditor.exe, the launcher (L73a): a WIN32-subsystem program, so a Start-menu launch has no console window. It
# starts spade_sandbox.exe beside it with its own arguments, the sandbox's output going to a log in
# %LOCALAPPDATA%\Spade\logs, and returns its exit code. spade_sandbox itself stays a console program, so the live
# smoke's exit code and CI's output are as they were. launcher_logic.hpp is its tested part.
if(WIN32)
    add_executable(spade_editor_launcher WIN32 launcher/main.cpp)
    set_target_properties(spade_editor_launcher PROPERTIES OUTPUT_NAME SpadeEditor)
    target_compile_features(spade_editor_launcher PRIVATE cxx_std_23)
    target_compile_definitions(spade_editor_launcher PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN UNICODE _UNICODE)
endif()

# The UI font (the editor design's §13; assets/fonts/README.md), copied beside
# the executable, where the window loads it from whatever the working
# directory. Its OFL licence travels with it, as the licence requires.
set(SPADE_SANDBOX_FONTS
    "${CMAKE_CURRENT_SOURCE_DIR}/../assets/fonts/Inter-Regular.ttf"
    "${CMAKE_CURRENT_SOURCE_DIR}/../assets/fonts/Inter-SemiBold.ttf"
    "${CMAKE_CURRENT_SOURCE_DIR}/../assets/fonts/OFL.txt")
add_custom_command(TARGET spade_sandbox POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:spade_sandbox>/fonts"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different ${SPADE_SANDBOX_FONTS} "$<TARGET_FILE_DIR:spade_sandbox>/fonts/"
    VERBATIM)

# The DEFAULT KEYMAP (builder spec 4a), copied beside the executable like the fonts: the editor reads <exe dir>/keymaps/default.keymap.json
# at start and refuses, naming the place, when it is not there. The installer carries it to the same place (packaging/Packaging.cmake).
add_custom_command(TARGET spade_sandbox POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:spade_sandbox>/keymaps"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_CURRENT_SOURCE_DIR}/../engine/editing/default.keymap.json" "$<TARGET_FILE_DIR:spade_sandbox>/keymaps/"
    VERBATIM)

# NOT in the SDK install, and that is deliberate: SL2a gives Spade a release identity of
# eleven LIBRARY modules. The sandbox is a consumer of that surface, not part
# of it -- installing it would put a developer tool in a package whose whole
# claim is "a domain-neutral engine an out-of-tree consumer links against".
# (L73a: packaging/Packaging.cmake installs it in its own `editor` component,
# every rule EXCLUDE_FROM_ALL, so only `cmake --install --component editor`
# and the Windows installer carry it.)
