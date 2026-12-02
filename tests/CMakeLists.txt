# ==============================================================================
# READ THIS BEFORE ADDING A TEST HERE. Two facts about where these tests run,
# neither visible from inside a test file.
#
# ------------------------------------------------------------------------------
# 1. WHAT RUNS THIS SUITE
# ------------------------------------------------------------------------------
# The root CMakeLists.txt adds this directory, and scripts/test.ps1
# (`ctest -L spade`) is the gate: green on both presets
# (docs/design/test-docs/02-build-and-gate.md). There is no hosted CI. Every
# TEST() is registered as its own ctest case below, so never run
# spade_tests.exe directly.
#
# Consumers build against an INSTALLED Spade through
# `find_package(spade CONFIG)`, never against this tree; tests/consumer/ is
# the worked example, and proves something no test here can: that the
# installed tree is usable from outside. Nothing runs it today
# (docs/design/backlog.md).
#
# ------------------------------------------------------------------------------
# 2. GPU COVERAGE IS DEVELOPER-MACHINE-ONLY. SAY SO WHEN YOU CITE IT.
# ------------------------------------------------------------------------------
# Tests in Gpu* suites get the `gpu` label (AppendSpadeLabels.cmake) and open
# with `if (!vulkan_available()) GTEST_SKIP();` (test-docs TD-6). No hosted CI
# job this suite ever ran on had a GPU, so no gate has ever observed one of
# them pass or fail; they run where a developer has a device. And
# `--no-tests=error` only fires on ZERO REGISTERED tests, so a battery that
# always skips is invisible to red/green. They are still the only check on
# cross-backend determinism, which SL18 requires.
#
# THE EIGHT THAT ALWAYS RUN ARE NOT AN OVERSIGHT, AND THEY ARE WHY THIS IS A
# DECLARED LIMIT RATHER THAN A HOLE. These sites in the GPU test files are
# deliberately NOT device-gated; each is a CPU-side half that needs no device:
#   test_compute_context.cpp  ComputeBackendAvailability.ForcedUnavailableReturnsUnavailable
#   test_gpu_invariance.cpp   WorkgroupSizeContract.AllowedSetMatchesCompiledVariants
#                             WorkgroupSizeContract.UnsupportedSizeIsRejectedByName
#                             BackendSeamReproof.CpuPathCorpusDigestsUnchangedAtTip
#   test_gpu_parity.cpp       ParityCorpus.EveryCorpusScenarioIsInTheParitySet
#                             ParityGeometry.HeterogeneousGeometrySetMatchesSoloRuns
#                             ParityChaos.ShowerPileAmplifiesOneUlpOnTheCpuAlone
#   test_gpu_state_mirror.cpp BackendKnobInvariance.CpuBackendReproducesTodaysDigestsAcrossTheFullCorpus
#
# ParityCorpus.EveryCorpusScenarioIsInTheParitySet is the load-bearing one: it
# is a MEMBERSHIP FLOOR over the parity corpus, so a device-less run still
# catches a scenario silently dropping OUT of the set the GPU tests would
# compare. What such a run cannot see is whether the two backends AGREE; what
# it can still see is that the question is being asked about every scenario.
# Keep that property if you touch these files.
#
# If you add a GPU-gated test: it is on you to run it on a machine with a
# device, and to say in the commit that you did. Nothing downstream will.
# ==============================================================================

# ctest's own TIMEOUT for every discovered test. The test that has not finished is stopped by the in-process watchdog
# (budget_harness.hpp: max(60 s, 20 x the test's quiet wall), "hung"); this is the backstop behind it, which also bounds a process
# that never reaches main(). budget_harness.hpp refuses a table row whose watchdog plus 120 s passes it, and holds the same number
# (kBackstopS); a test reads this line and fails if the two differ.
set(SPADE_BUDGET_BACKSTOP_S 1500)

add_executable(spade_tests
    test_core.cpp
    test_math.cpp
    test_fp32_math.cpp
    test_srgb.cpp
    test_fp32_exact.cpp
    test_spirv_scan_estimates.cpp
    test_core_fp16.cpp
    test_core_flow_volume.cpp
    test_core_lambda2.cpp
    test_core_build_identity.cpp
    test_core_utf8.cpp
    test_path_text.cpp
    test_fpv_trim.cpp
    test_unique_temp.cpp
    test_fatal_report.cpp
    # The per-test budget pair (O322 part B): main() with its listener, in place of GTest::gtest_main.
    budget_main.cpp
    budget_harness.cpp
    test_budget_harness.cpp
    test_budget_probe.cpp
    test_sdf.cpp
    test_mesh.cpp
    test_mesh_diagnosed.cpp
    test_mesh_field.cpp
    test_mesh_mass.cpp
    test_mesh_shapes.cpp
    test_mesh_file.cpp
    # L85 geo G2 (SP-5): the map cache's file hash (world/sha256.hpp).
    test_sha256.cpp
    # L85e: decode_png (world/mesh_import/png.cpp), the geo terrain's aerial image.
    test_png_decode.cpp
    # The geo map cache's layout and georef (world/map_cache.hpp), and the fetch tool's pure parts (tools/geo_fetch, compiled in).
    test_map_cache.cpp
    test_geo_services.cpp
    ../tools/geo_fetch/geo_services.cpp
    test_geo_raster_formats.cpp
    ../tools/geo_fetch/raster_formats.cpp
    test_geo_cache_store.cpp
    ../tools/geo_fetch/cache_store.cpp
    test_geo_fetch.cpp
    ../tools/geo_fetch/fetch.cpp
    test_geo_cli.cpp
    ../tools/geo_fetch/cli.cpp
    test_geo_area.cpp
    ../tools/geo_fetch/area.cpp
    # L85e part 2: the cache reader (world/terrain_map.hpp, in spade_mesh_import).
    test_terrain_map.cpp
    test_mesh_import.cpp
    test_state.cpp
    test_snapshot.cpp
    test_snapshot_old_row.cpp
    test_rng_medium.cpp
    test_integrator.cpp
    test_contacts.cpp
    test_no_body_contact.cpp
    test_grid.cpp
    test_forces.cpp
    test_airflow_grid.cpp
    test_airflow_pressure.cpp
    test_airflow_advect.cpp
    test_airflow_configs.cpp
    test_airflow_step.cpp
    test_airflow_momentum_account.cpp
    test_airflow_dense_disc.cpp
    test_airflow_publish.cpp
    test_rotor_discs.cpp
    test_rotor_lines.cpp
    test_fit_kernel.cpp
    test_airflow_grid_io.cpp
    test_airflow_solids.cpp
    test_solid_tile_map.cpp
    test_airflow_solids_solve.cpp
    test_airflow_solids_step.cpp
    test_airflow_wall_load.cpp
    test_airflow_ftz.cpp
    test_airflow_threads.cpp
    test_airflow_dye.cpp
    test_airflow_tip_dye.cpp
    test_gpu_live_near_field.cpp
    test_x500_build_table.cpp
    test_x500_case.cpp
    test_x500_kit_inertia.cpp
    test_openframe5f_inertia.cpp
    test_openframe5f_case.cpp
    test_airflow_fpv_solids.cpp
    test_airflow_fpv_grid.cpp
    test_airflow_sgs.cpp
    test_airflow_blade.cpp
    test_airflow_bemt_uiuc.cpp
    test_airflow_line.cpp
    test_airflow_line_aperture.cpp
    test_airflow_line_v2.cpp
    test_airflow_line_torque_gap.cpp
    test_airflow_line_tip.cpp
    # the quad film's own case, compiled in for AirflowSgsFilm (L52)
    ../tools/flow_movie/quad_case.cpp
    test_airflow_check_grid.cpp
    test_vehicles_airflow_solids.cpp
    test_airflow_validation.cpp
    test_airflow_caradonna_data.cpp
    test_airflow_tgv_data.cpp
    test_gpu_airflow_d1_acceptance.cpp
    test_dryden.cpp
    test_rotor.cpp
    test_spawn_overrides.cpp
    test_rotor_wake.cpp
    test_motor.cpp
    test_blowup_viz.cpp
    test_rotor_frequencies.cpp
    test_battery.cpp
    test_propeller.cpp
    test_composite_inertia.cpp
    test_propulsion_steady.cpp
    test_airframe_compile.cpp
    test_basic_quad.cpp
    test_quadrotor.cpp
    test_x500_ground_contact.cpp
    test_step_convergence.cpp
    test_sensor_errors.cpp
    test_imu.cpp
    test_imu_hover.cpp
    test_imu_interval_x500.cpp
    test_camera.cpp
    test_camera_module.cpp
    test_camera_host.cpp
    test_camera_capacities.cpp
    test_camera_lens.cpp
    test_ray_scene.cpp
    test_render_pick_at.cpp
    test_render_item_layer.cpp
    test_render_pick_layer.cpp
    test_render_world_layer.cpp
    test_render_grid_aa.cpp
    test_render_camera_follow.cpp
    test_view_decor.cpp
    test_camera_shade.cpp
    test_camera_frame.cpp
    test_camera_mount.cpp
    test_camera_golden.cpp
    test_world_file_v4.cpp
    test_world_file_v5.cpp
    test_world_file_v6.cpp
    test_material_keys_v8.cpp
    test_gnss.cpp
    test_baro.cpp
    test_mag.cpp
    test_world_file.cpp
    test_scene_file.cpp
    test_scene_airflow.cpp
    test_device_limits.cpp
    test_device_features.cpp
    test_model_file.cpp
    test_object_file.cpp
    test_group_file.cpp
    test_project_file.cpp
    test_project.cpp
    test_format_doc.cpp
    test_material_guide.cpp
    test_library_group.cpp
    test_scene_bounds.cpp
    test_library_starters.cpp
    test_group_generators.cpp
    test_scene_v7.cpp
    test_scene_v7_compose.cpp
    test_scene_edit.cpp
    test_library_crate.cpp
    test_geodesy.cpp
    test_world_anchor.cpp
    test_gnss_geodetic.cpp
    test_library_quad.cpp
    test_library.cpp
    test_library_set.cpp
    test_library_query.cpp
    test_library_store.cpp
    test_library_find.cpp
    test_library_place.cpp
    test_library_resolve.cpp
    test_library_part_meshes.cpp
    test_library_default_root.cpp
    test_library_x500_entries.cpp
    test_library_validate.cpp
    test_library_props.cpp
    test_library_sources.cpp
    test_model_sources.cpp
    test_part_blocks.cpp
    test_part_file.cpp
    test_part_spec.cpp
    test_library_compile.cpp
    test_library_parts.cpp
    test_library_drones.cpp
    test_library_install.cpp
    test_library_drone_solids.cpp
    test_determinism.cpp
    test_set_body_state.cpp
    test_pose_publication.cpp
    test_translation_lock.cpp
    test_sim_medium.cpp
    test_world_wind.cpp
    test_rigid_contact.cpp
    test_module_schedule.cpp
    test_module_config.cpp
    test_parts_fold.cpp
    test_resident.cpp
    test_rebuild.cpp
    test_point_samples.cpp
    test_regions.cpp
    test_design_frame.cpp
    test_model_registry.cpp
    test_model_parts.cpp
    test_model_propulsion.cpp
    test_part_pose.cpp
    test_part_cull.cpp
    test_quadrotor_look.cpp
    test_contact_sets.cpp
    test_contact_pass.cpp
    test_lbm_lattice.cpp
    test_lbm_collision.cpp
    test_lbm_flow.cpp
    test_lbm_cases.cpp
    test_lbm_cost.cpp
    test_blade_azimuth.cpp
    test_part_bounds.cpp
    test_backend_stub_parity.cpp
    test_vulkan_off_includes.cpp
    test_m1b_bar.cpp
    test_temp_hygiene.cpp
    test_fc_run_folder.cpp
    test_fc_link_run.cpp
    test_fc_live_harness.cpp
    test_fc_live_px4.cpp
    test_fc_flight_world.cpp
    test_fc_flight_report.cpp
    test_fc_flight_record.cpp
    test_fc_live_companion.cpp
    test_fc_live_flight.cpp
    test_render_target.cpp
    test_render_scene.cpp
    test_render_tessellate.cpp
    test_render_raster.cpp
    test_render_shading.cpp
    test_render_gltf.cpp
    test_render_parts.cpp
    test_render_csg.cpp
    test_render_csg_raster.cpp
    test_render_transfer_function.cpp
    test_render_flow_sample.cpp
    test_render_flow_volume.cpp
    test_render_flow_iso.cpp
    test_render_flow_lines.cpp
    test_render_flow_look.cpp
    test_render_view_mode.cpp
    test_render_mesh_resolver.cpp
    test_render_sensor_views.cpp
    test_render_segmentation.cpp
    test_render_flow_tracers.cpp
    test_render_flow_draw.cpp
    test_render_flow_line_style.cpp
    test_render_polyline_s1.cpp
    test_render_sprites_s3.cpp
    test_render_hud_h1.cpp
    test_render_layers_h4.cpp
    test_render_hud_h3.cpp
    test_render_hud_text_h2.cpp
    test_vendor_stb_truetype.cpp
    test_render_hud_text_stb.cpp
    test_render_see_through.cpp
    test_shadow_focus_fit.cpp
    test_render_terrain.cpp
    test_render_surface_pattern.cpp
    test_render_pattern_cpu.cpp
    test_render_ground_pattern.cpp
    test_render_pbr_lite.cpp
    test_render_pbr_raster.cpp
    test_render_carbon_pattern.cpp
    test_render_pattern_aa.cpp
    test_render_planar_texture.cpp
    test_render_flow_feed.cpp
    test_render_flow_field.cpp
    test_render_solid_drone.cpp
    test_render_shadow.cpp
    test_render_shadow_soft.cpp
    test_render_raymarch.cpp
    test_render_agreement.cpp
    test_render_agreement_matrix.cpp
    test_render_field.cpp
    test_objects_graph.cpp
    test_objects_component.cpp
    test_objects_determinism.cpp
    test_objects_serialize.cpp
    test_objects_behavior.cpp
    test_render_velocity.cpp
    test_objects_spawn_helpers.cpp
    test_transfer_register.cpp
    # INT-4: replays spade_viewer's eight scenes (spade_viewer_scenes, v1-free)
    # against the trajectory goldens in golden/viewer/. One case per scene.
    test_viewer_trajectories.cpp
    # Composer task 5: assets/worlds/ and assets/scenes/ hold the viewer scenes
    # as files; each runs beside the viewer's own setup, row for row.
    test_viewer_successors.cpp
    # The gate scene's lobs pass through its ring (the live smoke's finding).
    test_viewer_gate.cpp
    # spade::scene's composer: compose_transform, compose, compose_file and
    # instantiate (the drone-builder joint spec, section 3).
    test_scene_compose.cpp
    # spade::analysis: the drone CFD analysis's case, its file and resolving
    # it (INT-5, INT-6; interface/plans/2026-10-12-drone-builder-cfd-design.md).
    test_analysis_case.cpp
    test_analysis_coefficients.cpp
    test_analysis_runs.cpp
    test_analysis_runner.cpp
    test_analysis_launch.cpp
    test_analysis_validation.cpp
    test_analysis_queue.cpp
    test_analysis_controls.cpp
    test_analysis_live_fluid.cpp
    test_analysis_live_run.cpp
    test_analysis_live_run_save.cpp
    test_d1_case.cpp
    test_hover_download.cpp
    test_flow_movie_frame_check.cpp
    test_flow_movie_web.cpp
    test_flow_movie_look.cpp
    test_flow_movie_materials.cpp
    test_flow_movie_build_parts.cpp
    test_fc_host_lockstep.cpp
    test_fc_host_trace.cpp
    test_fc_host_boot.cpp
    test_fc_host_run_record.cpp
    test_fc_link_mavlink.cpp
    test_fc_link_frames.cpp
    test_fc_link_px4.cpp
    test_fc_link_exchange.cpp
    test_fc_link_run_support.cpp
    test_fc_link_companion.cpp
    test_fc_link_tcp.cpp
    test_fc_link_udp.cpp
    test_fc_link_flight.cpp
    test_fc_link_ardupilot.cpp
    test_fc_link_ardupilot_udp.cpp
    test_autopilot_map.cpp
    test_x500_contact_model.cpp
    test_installed_layout.cpp
    test_sensor_profiles.cpp
    test_openframe5f_build_table.cpp
    test_flow_movie_blowup.cpp
    test_flow_movie_blowup_adapter.cpp
    test_flow_movie_blowup_clock.cpp
    test_flow_movie_blowup_frames.cpp
    test_flow_movie_blowup_paths.cpp
    test_flow_movie_blowup_view.cpp
    test_flow_movie_blowup_card.cpp
    test_flow_movie_blowup_captions.cpp
    test_flow_movie_blowup_alias.cpp
    test_flow_movie_blowup_look.cpp
    test_flow_movie_blowup_chunks.cpp
    test_flow_movie_particles.cpp
    test_flow_movie_stream.cpp
    test_flow_movie_box_down.cpp
    # the D1 films' hold (L63): live_case.cpp compiled in from the tool
    test_flow_movie_live_case.cpp
    ../tools/flow_movie/live_case.cpp
    # The hover frame's streamlines as JSON (the lead, 2026-11-10), compiled in from the tool.
    test_flow_movie_export.cpp
    ../tools/flow_movie/line_export.cpp
    # write_frame(), which every film's frames pass through (the lead's grant,
    # 2026-10-27): the recorder's cache, compiled in from the tool.
    ../tools/flow_movie/cache.cpp
    # spade_mesh_pack's run() (CORE-6 D, Task S1), compiled in from the tool,
    # as the recorder's cache is above.
    test_mesh_pack.cpp
    ../tools/mesh_pack/mesh_pack.cpp
    # spade_part_import's parts (L88): the codes and JSON, the part frame, the unit guess and the cache key, compiled in from the tool.
    test_part_import_basics.cpp
    test_part_import_store.cpp
    test_part_import_run.cpp
    test_part_import_process.cpp
    test_part_import_step.cpp
    test_mesh_import_objects.cpp
    ../tools/part_import/report.cpp
    ../tools/part_import/transform.cpp
    ../tools/part_import/store.cpp
    ../tools/part_import/options.cpp
    ../tools/part_import/run.cpp
    ../tools/part_import/process.cpp
    ../tools/part_import/step.cpp
    # spade_library's JSON calls and C ABI (L88l, S4), compiled in from the tool: the tests drive the ABI's functions and replay the golden
    # exchanges in tests/data/library_contract.
    test_library_c.cpp
    ../tools/library_c/library_json.cpp
    ../tools/library_c/mesh_info.cpp
    ../tools/library_c/c_api.cpp
    # spade_part_stand_in's boxes (L88l), compiled in from the tool: the stand-in shapes a part with store meshes carries.
    test_part_stand_in.cpp
    ../tools/part_stand_in/stand_in.cpp
    # spade_camera_frames (O150, video 4), compiled in from the tool: the engine camera's CPU reference frames as PNGs.
    test_camera_frames_tool.cpp
    ../tools/camera_frames/camera_frames.cpp
)

# test_library_install.cpp (L50) installs the `spade_library` component from THIS build tree into a temp prefix and checks it. It needs
# the build tree and the cmake that configured it, so those two are defined for that one file (not for the whole target: a target-wide
# definition would recompile every test).
set_source_files_properties(test_library_install.cpp PROPERTIES
    COMPILE_DEFINITIONS "SPADE_TEST_BUILD_DIR=\"${CMAKE_BINARY_DIR}\";SPADE_TEST_CMAKE_COMMAND=\"${CMAKE_COMMAND}\"")

# test_compute_context.cpp (S6 Task 1) -- includes compute/vulkan/context.hpp
# directly, which needs volk on ITS OWN include path (see engine/CMakeLists.txt's
# spade_compute target comment: its volk/Vulkan::Headers links are PRIVATE +
# BUILD_INTERFACE-wrapped, which reaches spade_compute's OWN compilation but
# does not propagate to a consumer like this executable just by linking
# spade::compute -- the identical reason this target already links
# yaml-cpp::yaml-cpp directly below for engine/testing/scenario_file.hpp).
# Compiled ONLY when SPADE_VULKAN built spade_compute at all -- with it OFF
# there is no VulkanContext to test and no volk/Vulkan-Headers target to link
# against.
#
# test_slang_layouts.cpp (S6 Task 3) joins it under the same gate for a related
# but distinct reason: it includes the D9 GENERATED headers
# (layout_check.gen.hpp, bindings.gen.hpp, and one <kernel>.spv.gen.hpp for
# every compiled kernel -- it named pipeline_smoke's too until S6 Task 8 retired
# that stub), which cmake/SpadeSlang.cmake only generates when spade_compute
# exists. It reaches
# them through spade::compute's PUBLIC $<BUILD_INTERFACE:...> include directory
# -- and through the add_dependencies() edge on the generator targets, which is
# what orders the generation before this TU compiles. Unlike
# test_compute_context.cpp it executes NOTHING on a device and never skips.
#
# test_gpu_fp32_math.cpp (S6 Task 4) joins them under the same gate: it
# includes compute/vulkan/probe_runner.hpp (volk, like test_compute_context.cpp)
# AND the generated fp32_math_probe.spv.gen.hpp (like test_slang_layouts.cpp),
# so it needs both reasons above at once. Its GpuFp32Math.* suites execute on
# the device and each begins with the mandated
# `if (!vulkan_available()) GTEST_SKIP()`.
#
# test_gpu_state_mirror.cpp (S6 Task 5) joins the same gate: it exercises
# compute::VulkanBackend (state_mirror.cpp/step_recorder.cpp/backend.cpp,
# compiled into spade_compute only when SPADE_VULKAN is ON) directly, plus
# sim/simulation.hpp's vulkan path. Its A7 cpu-leg test
# (BackendKnobInvariance.*) is host-only and does not need a device, but the
# TU as a whole still needs spade::compute's headers on its include path, so
# it is gated here rather than split across two files.
#
# test_gpu_parity.cpp (S6 Task 6) joins the same gate, for the union of the
# reasons above: it drives sim/simulation.hpp's vulkan path (spade::compute's
# headers), reads back a compute::StepWitness, and its GpuParity* suites execute
# on the device behind the mandated `if (!vulkan_available()) GTEST_SKIP()`.
#
# THREE of its cases are deliberately HOST-ONLY and never skip:
#
#   ParityCorpus.*    the corpus completeness table -- reads a directory and a
#                     list of names, never a device
#   ParityGeometry.*  (S6 Task 6b) the heterogeneous-worlds solo-run digest
#                     lock, a pure CPU-backend comparison
#   ParityChaos.*     (S6 Task 7) the shower pile's one-ulp amplification
#                     control, two CPU runs
#
# THE COUNT HAS MOVED TWICE AND THIS COMMENT NOW SAYS WHY, since it going stale
# is the review minor (T7 M5) S6 Task 8 was asked to close. It read THREE
# through Task 6b; Task 7 added ParityChaos and made it four without updating
# the line; Task 8 deleted ParityGate -- the unported-pass refusal, which had
# nothing left to refuse once every schedule slot got a kernel -- and it is
# three again, for a different three.
#
# So a CI runner with no GPU still exercises the parts that do not need one.
# The `Gpu` NAME PREFIX is what attaches the ctest "gpu" label
# (tests/AppendSpadeLabels.cmake's `^Gpu[^.]*\.` rule), which is exactly why
# these three do not carry it -- see test_gpu_parity.cpp's own section 0.
#
# test_gpu_invariance.cpp (S6 Task 9) joins the same gate for the same union of
# reasons: it drives sim/simulation.hpp's vulkan path with varying BackendDesc
# values, reads back compute::GridEntryRow via vulkan_grid_entries(), and its
# GpuInvarianceTest/GpuGridSortDeepTest suites execute on the device behind the
# mandated `if (!vulkan_available()) GTEST_SKIP()`. ONE case,
# BackendSeamReproof.CpuPathCorpusDigestsUnchangedAtTip, is host-only and never
# skips -- the cpu-path corpus-digest re-proof needs no device, exactly like
# ParityCorpus/ParityGeometry/ParityChaos above.
#
# test_gpu_module_schedule.cpp (module-API plan, stage 2) checks that the
# Vulkan step records the compiled schedule's passes. It includes
# compute/vulkan/context.hpp for vulkan_available(), so it lives here rather
# than in test_module_schedule.cpp, which builds with SPADE_VULKAN off too.
# test_gpu_contact_sets.cpp (L10): static_contact's contact-set table on the
# device, binding 28, against the host's table, GpuContactSets* on the device.
# test_gpu_contact_pass.cpp (L9): collision_static.slang's set path, the
# Phantom at rest on the device against the CPU, GpuContactPass*.
# test_gpu_translation_lock.cpp (module API stage 6): the translation lock's select in integrate.slang against the
# CPU's, GpuTranslationLock*: pos and vel bit-exact under a lock.
# test_admit.cpp, test_gpu_mirror_staging.cpp and test_memory_report.cpp (module API stage 7, batch A): admit()'s
# device-limit checks with synthetic limits, the scratch and derived buffers that lose their staging twins, and
# memory_report() with the VRAM cap and the allocation ledger.
# test_gpu_denorm_probe.cpp (banded-parity plan T6): the device's own fp32
# denormal behaviour per op class, printed in every gate log and asserted only
# on its harness rules. It began as M1 in the measurement build.
# test_gpu_airflow_runner.cpp (plan B, B1): the airflow chain runner
# (spike/airflow, spade_airflow_runner, linked below) and its test kernels;
# GpuAirflowRunner* on the device, AirflowRunnerSpirv on the host.
# test_gpu_airflow_projection.cpp (plan B, B2): the multigrid projection on the
# runner against plan A's CPU projection, GpuAirflowProjection* on the device.
# test_gpu_airflow_advection.cpp (plan B, B3): the advection kernel against
# advect.cpp, GpuAirflowAdvection* on the device.
# test_gpu_airflow_publish.cpp (plan B, B6): the publish kernels against
# publish_render_volume, GpuAirflowPublish* on the device.
# test_gpu_airflow_actuator.cpp (plan B, B4): the rotor discs' gather against
# spread_actuator(), GpuAirflowActuator* on the device.
# test_gpu_airflow_viscous.cpp (plan B, B3): the velocity conditions and the
# implicit viscosity against boundaries.cpp and viscous.cpp,
# GpuAirflowViscous* on the device.
# test_gpu_airflow_step.cpp (plan B, B7): GpuFluid, the whole step on the
# device, against fluid_step(), GpuAirflowStep* on the device.
# test_gpu_airflow_solids.cpp (plan B, B5): the solids projection's kernels
# against projection.cpp, pcg.cpp and reduce.cpp, GpuAirflowSolids* on the
# device; AirflowSolidsChain (the packer, the pcg block) on the host.
# test_gpu_airflow_d1_device.cpp (plan B, B7): B7's acceptance harness
# (b7_harness.hpp) on GpuFluid against the CPU's run, GpuB7Acceptance* on the
# device; the 32 steps and the times opt-in (SPADE_AIRFLOW_VALIDATION).
# test_gpu_live_fluid.cpp (B7's seam, slice 2): LiveRun's fluid on GpuFluid
# (spike/airflow/live_fluid.hpp) against its CPU run, GpuLiveFluid* on the
# device.
if(SPADE_VULKAN)
    target_sources(spade_tests PRIVATE
        test_compute_context.cpp
        test_gpu_denorm_probe.cpp
        test_slang_layouts.cpp
        test_bindings_airflow.cpp
        test_gpu_fp32_math.cpp
        test_gpu_state_mirror.cpp
        test_gpu_parity.cpp
        test_gpu_invariance.cpp
        test_gpu_module_schedule.cpp
        test_gpu_contact_sets.cpp
        test_gpu_contact_pass.cpp
        test_gpu_no_body_contact.cpp
        test_gpu_translation_lock.cpp
        test_admit.cpp
        test_gpu_mirror_staging.cpp
        test_memory_report.cpp
        test_cadence.cpp
        test_grid_kernels.cpp
        test_dispatch_shape.cpp
        test_recipes.cpp
        test_spirv_pin.cpp
        test_gpu_device_limits.cpp
        test_gpu_airflow_runner.cpp
        test_gpu_dispatch_3d.cpp
        test_gpu_recipes.cpp
        test_gpu_cadence.cpp
        test_gpu_pose_view.cpp
        test_gpu_step_semaphore.cpp
        test_gpu_vram_wiring.cpp
        test_gpu_module_config.cpp
        test_gpu_resident.cpp
        test_gpu_rebuild.cpp
        test_gpu_point_samples.cpp
        test_gpu_world_wind.cpp
        test_gpu_rotor_nolag.cpp
        test_gpu_motor_entry.cpp
        test_motor_entry.cpp
        test_x500_trim_case.cpp
        test_gpu_x500_trim.cpp
        test_gpu_rigid_contact.cpp
        test_gpu_grid_kernels.cpp
        test_gpu_airflow_projection.cpp
        test_gpu_airflow_advection.cpp
        test_gpu_airflow_publish.cpp
        test_gpu_airflow_actuator.cpp
        test_gpu_airflow_viscous.cpp
        test_gpu_airflow_solids.cpp
        test_gpu_airflow_step.cpp
        test_gpu_airflow_line.cpp
        test_gpu_airflow_line_v2b.cpp
        test_gpu_airflow_dye.cpp
        test_gpu_airflow_tip_dye.cpp
        test_gpu_airflow_line_binned.cpp
        test_gpu_airflow_line_stills.cpp
        test_gpu_x500_one_rotor.cpp
        test_gpu_fpv_four_rotors.cpp
        test_gpu_fpv_trim.cpp
        test_gpu_airflow_d1_device.cpp
        test_gpu_live_fluid.cpp
        test_gpu_live_lines.cpp
        test_gpu_lbm.cpp
    )
endif()

# -----------------------------------------------------------------------
# Plan C task C1: SL10's same-path invariant across the TargetSink seam.
#
# GATED ON SPADE_BUILD_SANDBOX BECAUSE THE FLAG MUST STAY A REAL OFF SWITCH.
# ../sandbox/target_sink.hpp does not exist as a compiled thing when the
# sandbox is off, and a test suite that failed to configure at OFF would make
# the flag a lie -- C0 introduced it precisely so the target can be omitted
# entirely.
#
# ⚠⚠ AND A GATED TEST THAT VANISHES QUIETLY IS THE 61-GPU-TEST DEFECT AGAIN:
# `--no-tests=error` only fires on ZERO registered tests, so a battery that
# disappears at a flag is invisible to red/green. THE COUNT IS THE EVIDENCE --
# assert the count, never the rate, because a missing test reads exactly like a
# passing one.
#
# THE INVARIANT, RATHER THAN TWO NUMBERS: the ON total minus the OFF total is
# EXACTLY the cases registered by THE SANDBOX TEST SOURCES LISTED BELOW, and
# nothing else moves with this flag. That stays true when someone adds a test;
# a pair of baked totals would not.
#
# ⚠ AND THE SENTENCE ABOVE USED TO NAME ONE FILE. C2 added a second, which
# turned a correct invariant into a false one WITHOUT ANY TEST GOING RED --
# the count still balances, and only the prose was wrong. A claim that names a
# MEMBER goes stale when the SET grows; a claim that names the SET does not.
# This is the same repair shape as every other stale count in this estate, and
# it is here because the file that hosts the rule is not exempt from it.
#
# (An earlier draft of this comment stated "825 at ON and 821 at OFF" -- both
# WRITTEN BEFORE EITHER WAS MEASURED, and both already wrong: ON measured 829.
# A number in a comment is a claim, and this one was a guess wearing a
# measurement's clothes. It is also the third time in one night this realm
# wrote something that named a MOMENT rather than a CONDITION and went stale
# immediately; the fix is always the same shape.)
#
# ⚠ A SOURCE-LEVEL REACH INTO ../sandbox, AND IT IS THE THIRD IN THIS FILE.
# The alternative was to make the sandbox a library so the test could LINK it,
# which would have added a twelfth target to a release identity SL2a states as
# eleven library modules, and changed the answer to "how many targets are
# there" for everyone downstream. An include path costs less and claims less.
# The header is header-only by design so no link is needed at all.
#
# This is what SL15b ("headless is the test surface") requires structurally
# rather than by discipline: an executable's internals are not reachable from
# a test, so a seam that lives only inside spade_sandbox cannot be asserted by
# anything, however carefully it is written.
# -----------------------------------------------------------------------
if(SPADE_BUILD_SANDBOX)
    target_sources(spade_tests PRIVATE
        test_sandbox_target_sink.cpp
        # C2. The two pieces of the window that are NOT the window: the single
        # channel-order statement both sinks call, and OrbitCamera. Neither
        # needs a display, which is the whole reason they are out here -- a
        # windowed path can be COMPILED on both platforms and EXECUTED on
        # neither gate, so anything that stays inside the window is untestable
        # by construction.
        #
        # This file also carries L301's discharge: a KNOWN-ANSWER case whose
        # expectations are hand-written literals rather than a second
        # expression of the mapping under test.
        test_sandbox_camera_and_channels.cpp
        # A click's screen ray and the unit meshes every view scales
        # (sandbox/screen_ray.hpp, unit_meshes.hpp), with no display.
        test_sandbox_unit_meshes.cpp
        # The drone sim box: the test stand's pin, the attitude controller and
        # mixer (checked against the engine, not only against their own
        # formulas), the accumulator cap and the rebuild carry.
        test_sandbox_drone.cpp
        # The drone's view: its real-size parts, the panel and the keys.
        test_sandbox_drone_view.cpp
        # The live smoke's verdict machinery (journal, declared-step ledger,
        # expiring known-open entries, inject hooks), its artefact names, the
        # ffmpeg command, the title cards and the PNG encoder. The tour itself
        # needs a display and runs from scripts/live-smoke.ps1, not ctest.
        test_sandbox_live_smoke.cpp
        # The built-in scenes' physics records (a bridge until world file v3),
        # pinned to spade_viewer's make_scene() records field by field.
        test_sandbox_builtin_records.cpp
        # What the live smoke's scene main functions measure: bounce's
        # rebounds, gate's ring crossings.
        test_sandbox_scene_checks.cpp
        # The end-goal smoke's checks (N20): each fails on a stub of the fault it
        # catches -- still air, a pinned drone, a buried object -- and passes on
        # a stub of the right state.
        test_sandbox_end_goal_checks.cpp
        # The scene files the live smoke used to open (shower, bounce, hover,
        # wind), headless: each composes, places its bodies and does what it
        # is for (the tour storyboard's §4).
        test_sandbox_scene_files.cpp
        # Batch 2: the library, identities, imports, the region's bookkeeping, the
        # views, save and reopen, and the measuring helpers for a placed object.
        test_sandbox_end_goal_scene_checks.cpp
        # The D1 hover preview: the body in the flow, no leak, the downwash
        # with the body, the C_p legend's note, and publishing with solids.
        test_sandbox_d1_checks.cpp
        # C8q: LiveRun's test nudge (unset, a run the same to the bit) and the
        # ensemble judge; the 128^3 four-run record is opt-in (SPADE_C8Q).
        test_end_goal_c8q.cpp
        # The UI conventions of the editor design's §13 (EDT-021): a source scan.
        test_sandbox_ui_conventions.cpp
        test_sandbox_viewport.cpp
        # L74b: when the editor waits for an event and when it draws (sandbox/idle_pacer.hpp).
        test_sandbox_idle_pacer.cpp
        # The editor (plans/2026-10-05-editor-plan.md), display-free: one
        # file per task's unit, sharing editor_test_support.hpp.
        test_editor_document.cpp
        test_editor_scene_edits.cpp
        test_editor_model_params.cpp
        # L82: a model's contact shape in the editor (sandbox/editor_shapes.hpp): checks, hull, inertia, wireframe.
        test_editor_shapes.cpp
        # L82: the scene edit that sets or clears a model's shape, and its text form.
        test_editor_shape_edit.cpp
        test_editor_world_edits.cpp
        test_editor_files.cpp
        test_editor_hash_follow.cpp
        test_editor_run.cpp
        test_editor_edit_text.cpp
        test_editor_airflow.cpp
        test_editor_flight_readout.cpp
        test_editor_cli.cpp
        test_sandbox_app_paths.cpp
        test_sandbox_launcher.cpp
        test_sandbox_bodies.cpp
        test_sandbox_perf.cpp
        test_editor_sdf_edit.cpp
        test_editor_library.cpp
        test_editor_pick.cpp
        test_editor_workspace.cpp
        test_editor_display.cpp
        test_editor_gizmo.cpp
        test_editor_selection_box.cpp
        test_keymap.cpp
        test_keymap_reader.cpp
        test_png_reader.cpp
        test_library_thumbnails.cpp
        test_editor_library_save.cpp
        test_flight_mixer.cpp
        test_flight_controller.cpp
        test_pilot_keys.cpp
        test_editor_keys.cpp
        test_editor_input.cpp
        test_consumer_script.cpp
        test_editor_import.cpp
        # Placing a drone with mesh parts (L7b0): its sidecars staged, carried by Save.
        test_editor_place_meshes.cpp
        # The default library's primitives (N3) against the editor's built-in
        # ones (builtin_library()); the rest of the library is test_library.cpp.
        test_library_builtin.cpp
        # The editor's per-view state and its mode menu (N19): supports()' answer per
        # base, refusals in its words, and a view never drawn blank.
        test_editor_views.cpp
        # A vehicle drawn from its parts (N12): posed with the vehicle, the same meshes
        # frame to frame, and a CSG root flagged for a per-frame upload.
        test_sandbox_vehicle_parts.cpp
        # The tour's airflow chapter, display-free (N4's library quad live at 32^3): the
        # case, the views over the drone, and the frames the downwash check reads.
        test_sandbox_airflow_live.cpp
    )
    target_include_directories(spade_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../sandbox)
    # The drone stand on the Vulkan backend (GpuSandboxDrone*: the lock's bits and the banded rest); the tests
    # skip with a reason on a box with no device.
    if(SPADE_VULKAN)
        target_sources(spade_tests PRIVATE test_gpu_sandbox_drone.cpp)
    endif()
endif()

# Run air on the GPU (Rendering's design note, slice 3): the editor's
# AirflowRun through gpu_air_starter() (sandbox/editor_air_gpu.hpp) against
# its CPU run, GpuEditorAirflow* on the device. The sandbox's tests and the
# device's both.
# test_gpu_airflow_records.cpp (plan B, B8): S1, S3 and C8q's boxes through
# B7's harness on GpuFluid, the records' GPU blocks, GpuB8Records* on the
# device; C8q's case comes from c8q_case.hpp, which reads the sandbox.
if(SPADE_BUILD_SANDBOX AND SPADE_VULKAN)
    target_sources(spade_tests PRIVATE test_gpu_editor_airflow.cpp test_gpu_airflow_records.cpp)
endif()

# GlRenderer on a real GL context (SR-13 back-face culling first). GPU-gated:
# its suite is GpuGlRenderer, so it carries the `gpu` label, runs on the
# development box and skips by name where no display or GL 4.3 context exists
# (TD-13). It needs spade_render_gl and the glfw target, which is fetched only
# when the sandbox or v1 is built.
#
# GLFW_INCLUDE_NONE: glad declares GL here, and glfw3.h must not pull in
# <GL/gl.h> beside it. glad is linked here, not through render_gl: the test
# calls GL itself, and render_gl keeps its own private function table.
if(SPADE_RENDER_GL AND TARGET glfw)
    target_sources(spade_tests PRIVATE test_gpu_gl_renderer.cpp test_gpu_csg_upload_cost.cpp test_gpu_blowup_field.cpp test_gpu_item_layer.cpp test_gpu_grid_aa.cpp)
    target_link_libraries(spade_tests PRIVATE spade::render_gl glfw glad)
    target_compile_definitions(spade_tests PRIVATE GLFW_INCLUDE_NONE)
endif()

# O168 stage 3: the surface pattern's GLSL held to the CPU module by a compute pass on the same GL context rules (suite GpuPatternGlsl, label gpu).
if(SPADE_RENDER_GL AND TARGET glfw)
    target_sources(spade_tests PRIVATE test_gpu_pattern_glsl.cpp)
endif()

# spade_fp_strict (plain link, not BUILD_LOCAL_INTERFACE -- spade_tests is an
# executable, not an installed/exported target, so there is no export-set
# concern to guard against): test TUs re-derive reference arithmetic of their
# own (test_dryden.cpp, test_rotor.cpp's 25 EXPECT_FLOAT_EQ assertions at
# 4-ULP tolerance) and compile header-only engine code inline (core/rng.hpp's
# next_gauss, sensors/rings.hpp, state/layout.hpp) -- fp32 expressions that
# feed a determinism-sensitive assertion just as much as anything inside the
# five libraries this target links. Without this, gcc/clang would contract
# those expressions while the libraries themselves do not (engine/
# CMakeLists.txt's spade_fp_strict comment), a mismatch this PR's first-ever
# Linux/gcc CI run would otherwise hit blind.
#
# yaml-cpp (S5 Task 7): engine/testing/scenario_file.hpp parses the committed
# scenario corpus (tests/golden/scenarios/*.scenario.yaml) and is compiled INTO
# THIS TARGET -- it is header-only test support, like replay.hpp beside it, and
# is not part of any library. spade::world links yaml-cpp PRIVATE (its parser
# is world_file.cpp's alone and no yaml-cpp type crosses its API), so nothing
# propagates the headers here and this target has to name it itself.
#
# nlohmann_json (S7a Task R4): test_render_gltf.cpp builds/mutates glTF JSON
# documents programmatically for its malformed-input cases rather than
# hand-editing fragile raw string literals, and independently re-parses the
# committed gate-ring.gltf fixture to pin its accessor counts. render/gltf.cpp
# also uses nlohmann_json, but PRIVATE to spade_render (it never appears in
# gltf.hpp's signature), so -- exactly like yaml-cpp above -- nothing
# propagates it here and this target names it itself. INTERFACE-only
# (header-only, no compiled archive), unlike yaml-cpp, so there is no
# yaml-cpp-style final-link-line concern either way.
#
# NOT a packaging change: spade_tests is an executable that never leaves the
# build tree, so there is no export set, no install rule and no consumer to
# consider. Test support never ships.
target_link_libraries(spade_tests PRIVATE
    spade::core
    spade::world
    spade::state
    spade::objects
    spade::render
    spade::physics
    spade::vehicles
    spade::sim
    spade_fc_host
    spade_fc_link
    spade_warnings
    spade_fp_strict
    yaml-cpp::yaml-cpp
    nlohmann_json::nlohmann_json
    GTest::gtest
    # The viewer's scenes and setup, for test_viewer_trajectories.cpp. Built in
    # every configuration and v1-free (engine/CMakeLists.txt).
    spade_viewer_scenes
    spade::scene
    spade::analysis
    # A model's parts drawn (RND-9): test_render_parts.cpp.
    spade::render_parts
    # The editor's logic, header-only (test_editor_gizmo.cpp), and the keymap's text reader (test_keymap_reader.cpp).
    spade::editing
    spade::editing_reader
    # The CAD mesh readers (CORE-6, Task B6): test_mesh_import.cpp.
    spade::mesh_import
)
# miniz's header (3MF, Task B8; L15): test_mesh_import.cpp zips its 3MF
# fixtures with it. Its code is in libspade_mesh_import (engine/CMakeLists.txt's
# spade_threemf_deps), which the line above links.
target_include_directories(spade_tests SYSTEM PRIVATE ${SPADE_THREEMF_INCLUDE_DIRS})

# spade::compute + volk + Vulkan::Headers (S6 Task 1): same
# not-a-packaging-change posture as yaml-cpp above -- spade_tests is an
# executable that never leaves the build tree, so no export-set concern
# applies to a plain (non-genex) link here, unlike engine/CMakeLists.txt's
# spade_compute target. Guarded by SPADE_VULKAN alongside
# test_compute_context.cpp's conditional target_sources() above: neither the
# source file nor these three targets exist when it is OFF.
if(SPADE_VULKAN)
    target_link_libraries(spade_tests PRIVATE
        spade::compute
        volk
        Vulkan::Headers
        # Plan B's chain runner and its kernels' generated headers (B1).
        spade_airflow_runner
        # The LBM tier's GPU twin (L1): its buffer list and kernels.
        spade_lbm_chain
    )
    # Build-ORDER edge onto the D9 generators (S6 Task 3). The generated
    # headers' include DIRECTORY already arrives with spade::compute's PUBLIC
    # $<BUILD_INTERFACE:...> usage requirement; this is the separate guarantee
    # that they have been WRITTEN before test_slang_layouts.cpp compiles. See
    # cmake/SpadeSlang.cmake's spade_slang_attach_generated() for why it is
    # stated rather than inferred.
    # SpadeSlang.cmake's paths and tool directories are variables of the directory that includes it (engine/ does), so this
    # directory includes it too, as spike/airflow does: without it the generator's embed script path is empty.
    include("${PROJECT_SOURCE_DIR}/cmake/SpadeSlang.cmake")
    # The tests' own kernels (tests/kernels/), built for the tests and never reached by the engine (stage 7 Task B1):
    # dispatch_3d_id is the 3D dispatch's witness. Registered before the attach below so its generator is ordered too.
    spade_slang_kernel_variants(spade_tests dispatch_3d_id SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    spade_slang_kernel_variants(spade_tests recipe_probe SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    spade_slang_kernel_variants(spade_tests points_probe_provide SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    spade_slang_kernel_variants(spade_tests resident_add_one SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    spade_slang_kernel_variants(spade_tests rebuild_fill_derived SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    spade_slang_kernel_variants(spade_tests rebuild_add_derived SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/kernels")
    target_include_directories(spade_tests PRIVATE "${CMAKE_CURRENT_BINARY_DIR}/generated/spade_slang")
    spade_slang_attach_generated(spade_tests)
endif()

# The golden corpus -- tests/golden/scenarios/*.scenario.yaml (the determinism
# scenarios, each carrying its own expected digest) and
# tests/golden/worlds/*.world.yaml (the worlds they name) -- located by an
# absolute path baked in at configure time rather than by a CWD-relative one.
# gtest_discover_tests below does set WORKING_DIRECTORY, but the no-CWD rule
# is the right posture for a data file a test MUST find: a
# compile definition cannot be defeated by running the exe from elsewhere.
#
# SPADE_ENGINE_DIR / SPADE_TESTS_DIR (Task 20's test_m1b_bar.cpp): the same
# discipline, for the M1B "fixed-step"/"headless" canaries' source-tree scan
# -- an absolute path baked in at configure time, not a CWD-relative guess.
#
# SPADE_ENGINE_DIR is NORMALIZED (cmake_path(NORMALIZE), not a bare
# "${CMAKE_CURRENT_SOURCE_DIR}/../engine" concatenation): an un-normalized
# path bakes a literal "tests/../engine" segment into the compiled string,
# which means the string itself contains a "tests" path COMPONENT even
# though it resolves to engine/. test_m1b_bar.cpp's source-tree scanner
# filters by path component name (skipping "tools" today); if a future skip
# list ever added "tests" -- an entirely reasonable thing to want to
# exclude -- an un-normalized SPADE_ENGINE_DIR would match on that spurious
# component and silently skip the ENTIRE scan, not just a real tests/
# subdirectory under engine/ (there is none). Normalizing removes the ".."
# before it can be baked in, so the string the scanner sees never contains a
# component that isn't a real directory on the path to engine/.
cmake_path(SET SPADE_ENGINE_DIR_NORMALIZED NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../engine")
# The same normalization, for the content test_viewer_successors.cpp reads.
cmake_path(SET SPADE_ASSETS_DIR_NORMALIZED NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../assets")

# The analysis's queued runs, end to end (W2c; INT-7): test_analysis_launch.cpp
# launches the real runner tool (tools/analysis_runner/) and a stand-in host
# that launches it and exits at once (analysis_host_probe.cpp), each by the
# explicit path its build put it at.
add_executable(spade_analysis_host_probe analysis_host_probe.cpp)
target_link_libraries(spade_analysis_host_probe PRIVATE spade::analysis spade_warnings)
add_dependencies(spade_tests spade_analysis_runner spade_analysis_host_probe)
target_compile_definitions(spade_tests PRIVATE
    SPADE_ANALYSIS_RUNNER="$<TARGET_FILE:spade_analysis_runner>"
    SPADE_ANALYSIS_HOST_PROBE="$<TARGET_FILE:spade_analysis_host_probe>"
)

# The generated version header and the product's VERSION file (L73a).
target_sources(spade_tests PRIVATE test_version_header.cpp)
target_link_libraries(spade_tests PRIVATE spade_version)
target_compile_definitions(spade_tests PRIVATE SPADE_REPO_DIR="${PROJECT_SOURCE_DIR}")

target_compile_definitions(spade_tests PRIVATE
    SPADE_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/golden"
    SPADE_ENGINE_DIR="${SPADE_ENGINE_DIR_NORMALIZED}"
    SPADE_TESTS_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    SPADE_ASSETS_DIR="${SPADE_ASSETS_DIR_NORMALIZED}"
    # Where opt-in test output goes: the build tree, never the source tree.
    # Writers: RasterGolden's frame dump (SPADE_RENDER_DUMP_FRAMES) and
    # AgreementMatrix's measurements (SPADE_AGREEMENT_MEASURE).
    SPADE_TEST_OUTPUT_DIR="${CMAKE_CURRENT_BINARY_DIR}/test-output"
)

# The editor's command line, run as the real executable once (editor plan
# Task 8; EDT-002). test_editor_cli.cpp tests the same code in process; this
# proves main() reaches it. The edits file saves nothing, so the committed
# scene and world are never written. LABELS spade, or test.ps1's -L spade
# would skip it.
if(SPADE_BUILD_SANDBOX)
    add_test(NAME SandboxEditCli.RunsTheExecutable
        COMMAND $<TARGET_FILE:spade_sandbox> --edit "${SPADE_ASSETS_DIR_NORMALIZED}/scenes/hover.scene.yaml"
                --apply "${CMAKE_CURRENT_SOURCE_DIR}/fixtures/editor/hover_edits.txt" --run 25)
    set_tests_properties(SandboxEditCli.RunsTheExecutable PROPERTIES
        LABELS spade
        PASS_REGULAR_EXPRESSION "done: applied 3 edits, ran 25 steps"
        TIMEOUT 120)

    # --version (L73a item 2): "Spade Editor 0.1.0+<sha>", Core's generated version, and exit 0 with no window.
    add_test(NAME SandboxVersion.PrintsTheVersionAndExits COMMAND $<TARGET_FILE:spade_sandbox> --version)
    set_tests_properties(SandboxVersion.PrintsTheVersionAndExits PROPERTIES
        LABELS spade
        PASS_REGULAR_EXPRESSION "^Spade Editor [0-9]+[.][0-9]+[.][0-9]+[+](unknown|[0-9a-f]+)(-dirty)?"
        TIMEOUT 60)
endif()

# The build stamp's fallbacks (core/build_identity.hpp), which a build inside a
# git checkout never reaches, and its header and package fragment agreeing:
# cmake/stamp_identity.cmake run on fixtures that stamp_identity_test.cmake
# writes in this build tree, and on the source tree. LABELS spade, as above.
cmake_path(SET SPADE_STAMP_SCRIPT NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../cmake/stamp_identity.cmake")
cmake_path(GET CMAKE_CURRENT_SOURCE_DIR PARENT_PATH SPADE_STAMP_SOURCE)
add_test(NAME StampIdentity.ArchiveFallback
    COMMAND "${CMAKE_COMMAND}" "-DSTAMP_SCRIPT=${SPADE_STAMP_SCRIPT}" "-DSPADE_SOURCE=${SPADE_STAMP_SOURCE}"
            "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/stamp-identity"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/stamp_identity_test.cmake")
set_tests_properties(StampIdentity.ArchiveFallback PROPERTIES
    LABELS spade
    TIMEOUT 60)

# cmake/SpadePython.cmake: the build warns, naming the fix, when the generators' Python is the Microsoft Store's (L75), and
# stays quiet for any other. python_choice_test.cmake checks the warning text without a configure. LABELS spade, as above.
cmake_path(SET SPADE_PYTHON_CHOICE_SCRIPT NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../cmake/SpadePython.cmake")
add_test(NAME SpadePython.StoreWarning
    COMMAND "${CMAKE_COMMAND}" "-DPYTHON_CHOICE_SCRIPT=${SPADE_PYTHON_CHOICE_SCRIPT}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/python_choice_test.cmake")
set_tests_properties(SpadePython.StoreWarning PROPERTIES
    LABELS spade
    TIMEOUT 60)

# cmake/SpadeVersion.cmake builds the version header from any project that includes it, as sandbox/standalone (the SL2b guard) does:
# version_consumer_test.cmake writes a throwaway project outside the repository, builds spade_version_header and checks the header.
# LABELS spade, as above.
cmake_path(SET SPADE_VERSION_REPO_DIR NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/..")
add_test(NAME SpadeVersion.IncludedFromAnotherProject
    COMMAND "${CMAKE_COMMAND}" "-DREPO_DIR=${SPADE_VERSION_REPO_DIR}"
            "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/version-consumer"
            "-DGENERATOR=${CMAKE_GENERATOR}" "-DMAKE_PROGRAM=${CMAKE_MAKE_PROGRAM}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/version_consumer_test.cmake")
set_tests_properties(SpadeVersion.IncludedFromAnotherProject PROPERTIES
    LABELS spade
    TIMEOUT 120)

# The .slang files under engine/shaders that no kernel build compiles: surface_pattern.slang (the Slang twin of render/surface_pattern.hpp,
# a module no kernel imports but the next one) and kernels/raster_background.slang (the GPU raster's background pass, a kernel no CMake
# file registers). slang_mirror_check.cmake compiles the module with the pinned slangc, compiles two copies with one deliberate error each
# (both must be refused, naming the error) and compiles the kernel as the kernel build compiles one. The list is on purpose: see the
# script's header. Only where vendor/ has fetched slangc. LABELS spade, as above.
if(SPADE_SLANGC)
    add_test(NAME SlangMirror.UnbuiltShadersCompileAndABrokenCopyIsRefused
        COMMAND "${CMAKE_COMMAND}" "-DSLANGC=${SPADE_SLANGC}"
                "-DSRC=${PROJECT_SOURCE_DIR}/engine/shaders/surface_pattern.slang"
                "-DKERNELS=${PROJECT_SOURCE_DIR}/engine/shaders/kernels/raster_background.slang"
                "-DSLANG_CMAKE=${PROJECT_SOURCE_DIR}/cmake/SpadeSlang.cmake"
                "-DINC_SHARED=${PROJECT_SOURCE_DIR}/engine/shaders/shared"
                "-DINC_SHADERS=${PROJECT_SOURCE_DIR}/engine/shaders"
                "-DWORK_DIR=${CMAKE_CURRENT_BINARY_DIR}/slang-mirror"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/slang_mirror_check.cmake")
    set_tests_properties(SlangMirror.UnbuiltShadersCompileAndABrokenCopyIsRefused PROPERTIES
        LABELS spade
        TIMEOUT 120)
endif()

# The fetch tool's executable, as built (L85e part 2): it starts, prints its usage, and refuses a cache inside a git work tree (the
# build directory of a clone is one), all without the network. The library's behaviour is tested with a fake network in
# test_geo_cli.cpp; this is only that the program itself is linked and runs. spade_tests depends on it so a test build makes it.
# LABELS spade, as above.
add_dependencies(spade_tests spade_geo_fetch)
add_test(NAME GeoFetchExe.PrintsItsUsage COMMAND spade_geo_fetch --help)
set_tests_properties(GeoFetchExe.PrintsItsUsage PROPERTIES
    LABELS spade
    TIMEOUT 60
    PASS_REGULAR_EXPRESSION "usage: spade_geo_fetch --lat <deg> --lon <deg>.*--check")
if(EXISTS "${PROJECT_SOURCE_DIR}/.git")  # a source tree with no .git (an export, a container mount) has no work tree to refuse
    # Run through tests/refusal_creates_nothing.cmake: a non-zero exit, the words, and NOTHING created at the cache path (the regex alone passed a tool
    # that printed its refusal and made the cache anyway). The program and its arguments are joined with '|'.
    add_test(NAME GeoFetchExe.RefusesACacheInsideAGitWorkTree
        COMMAND "${CMAKE_COMMAND}"
                "-DCMDLINE=$<TARGET_FILE:spade_geo_fetch>|--lat|40.76|--lon|-113.90|--check|--cache|${PROJECT_SOURCE_DIR}/geo_fetch_exe_cache"
                "-DPHRASE=refused: .*inside a git work tree" "-DMUST_NOT_EXIST=${PROJECT_SOURCE_DIR}/geo_fetch_exe_cache"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/refusal_creates_nothing.cmake")
    set_tests_properties(GeoFetchExe.RefusesACacheInsideAGitWorkTree PROPERTIES LABELS spade TIMEOUT 60)
endif()

# The SDK install carries the map fetch tool, on Windows (the tool's HTTP layer is WinHTTP; elsewhere it is not installed): installs the SDK
# into <build>/sdk_install_test (about 6 s, 108 MB; the script removes that prefix first and takes no path but the build dir) and checks that
# bin/spade_geo_fetch.exe is there and answers --help. Nothing else runs the SDK install on Windows. LABELS spade, as above.
if(WIN32)
    add_test(NAME SdkInstall.GeoFetchIsInstalledAndAnswersHelp
        COMMAND "${CMAKE_COMMAND}" -DBUILD_DIR=${PROJECT_BINARY_DIR} -DCONFIG=$<CONFIG>
                -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk_install_geo_fetch.cmake")
    set_tests_properties(SdkInstall.GeoFetchIsInstalledAndAnswersHelp PROPERTIES
        LABELS spade
        TIMEOUT 120)
endif()

# The script refuses a directory that is not a CMake build tree, by name and before it removes anything (SdkInstall's scratch prefix is derived
# from the build directory alone). sdk_install_refusal_check.cmake runs it on a scratch directory under the build tree (no CMakeCache.txt, a sentinel
# where the prefix would be) and checks the exit is non-zero, the output names the refusal and the sentinel is still there. It is NOT WILL_FAIL plus
# PASS_REGULAR_EXPRESSION: ctest reads that pair as "the regex was found, so invert", and the correct refusal failed gate 52 (2026-11-23).
if(WIN32)
    add_test(NAME SdkInstall.RefusesADirectoryThatIsNotABuildTreeBeforeRemovingAnything
        COMMAND "${CMAKE_COMMAND}" -DBUILD_DIR=${PROJECT_BINARY_DIR} -DCONFIG=$<CONFIG>
                -P "${CMAKE_CURRENT_SOURCE_DIR}/sdk_install_refusal_check.cmake")
    set_tests_properties(SdkInstall.RefusesADirectoryThatIsNotABuildTreeBeforeRemovingAnything PROPERTIES
        LABELS spade
        TIMEOUT 60)
endif()

# The part import tool's executable, as built (L88): it starts, prints its usage, and refuses a store inside a git work tree, all without
# Python. The library's behaviour is tested in-process (test_part_import_run.cpp); this is only that the program is linked and runs.
# LABELS spade, as above.
add_dependencies(spade_tests spade_part_import)
add_test(NAME PartImportExe.PrintsItsUsage COMMAND spade_part_import --help)
set_tests_properties(PartImportExe.PrintsItsUsage PROPERTIES
    LABELS spade
    TIMEOUT 60
    PASS_REGULAR_EXPRESSION "usage: spade_part_import --probe.*--inspect <file>.*--import <file>")
if(EXISTS "${PROJECT_SOURCE_DIR}/.git")  # a source tree with no .git (an export, a container mount) has no work tree to refuse
    # As GeoFetchExe.RefusesACacheInsideAGitWorkTree above: exit non-zero, the refusal's code named, and no store created.
    add_test(NAME PartImportExe.RefusesAStoreInsideAGitWorkTree
        COMMAND "${CMAKE_COMMAND}"
                "-DCMDLINE=$<TARGET_FILE:spade_part_import>|--import|nothing.stl|--unit|mm|--store|${PROJECT_SOURCE_DIR}/part_import_exe_store"
                "-DPHRASE=store_in_git_tree" "-DMUST_NOT_EXIST=${PROJECT_SOURCE_DIR}/part_import_exe_store"
                -P "${CMAKE_CURRENT_SOURCE_DIR}/refusal_creates_nothing.cmake")
    set_tests_properties(PartImportExe.RefusesAStoreInsideAGitWorkTree PROPERTIES LABELS spade TIMEOUT 60)
endif()

# The pre-push guard (scripts/pre-push-guard.sh), the tracked copy, against
# throwaway bare repositories: every push without the owner's word refused, a
# reader that closes early included, and the authorised one let through
# (push_guard_test.sh says why the piped cases). Only where sh and git are
# found: Git for Windows' sh sits beside its git, so it is looked for there.
# The installed hook is checked against this copy by the lead's push step, not
# here. LABELS spade, as above.
find_package(Git QUIET)
if(GIT_FOUND)
    get_filename_component(SPADE_GIT_DIR "${GIT_EXECUTABLE}" DIRECTORY)
    find_program(SPADE_SH NAMES sh HINTS "${SPADE_GIT_DIR}/../bin" "${SPADE_GIT_DIR}/../usr/bin")
endif()
if(GIT_FOUND AND SPADE_SH)
    cmake_path(SET SPADE_PUSH_GUARD NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/pre-push-guard.sh")
    add_test(NAME PushGuard.RefusesEveryPushWithoutTheOwnersWord
        COMMAND "${SPADE_SH}" "${CMAKE_CURRENT_SOURCE_DIR}/push_guard_test.sh" "${SPADE_PUSH_GUARD}" "${GIT_EXECUTABLE}")
    # The test makes real clones and pushes: 49-52 s on a quiet box, 73 s while other jobs share it (measured 2026-11-24).
    # 120 s was too close for a gate that runs debug and release chunks beside other jobs, so 300.
    set_tests_properties(PushGuard.RefusesEveryPushWithoutTheOwnersWord PROPERTIES
        LABELS spade
        TIMEOUT 300)
endif()

# A down Docker daemon gets started (scripts/docker-up.ps1, run first by scripts/docker-leg.ps1 and scripts/gcc-check.sh), with a fake docker and a
# fake Docker Desktop on PATH: the real Docker is never touched. Windows only (PowerShell); the gcc-check case needs Git Bash (SPADE_SH). LABELS spade.
if(WIN32)
    find_program(SPADE_POWERSHELL NAMES powershell)
    if(SPADE_POWERSHELL)
        cmake_path(SET SPADE_DOCKER_UP_REPO NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/..")
        add_test(NAME DockerUp.StartsADownDaemon
            COMMAND "${SPADE_POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
                    -File "${CMAKE_CURRENT_SOURCE_DIR}/docker_up_test.ps1" "${SPADE_DOCKER_UP_REPO}" "${SPADE_SH}")
        set_tests_properties(DockerUp.StartsADownDaemon PROPERTIES
            LABELS spade
            TIMEOUT 120)
    endif()
endif()

# The `fc` label (TD-17): the FcLive* suites carry `fc` and not `spade`, so `-L spade` (the gates) leaves them out, `-L fc` finds them, and the unit
# suites of the same work stay in `spade`. A cmake script asks ctest itself (-N, nothing runs), so the rule is pinned against the real label sets.
# LABELS spade.
add_test(NAME FcLabel.LiveSuitesAreOutsideTheSpadeSet
    COMMAND "${CMAKE_COMMAND}" "-DCTEST=${CMAKE_CTEST_COMMAND}" "-DBUILD=${CMAKE_BINARY_DIR}"
            -P "${CMAKE_CURRENT_SOURCE_DIR}/fc_label_check.cmake")
set_tests_properties(FcLabel.LiveSuitesAreOutsideTheSpadeSet PROPERTIES
    LABELS spade
    TIMEOUT 120)

# scripts/fc-run.ps1 runs the `fc` tests as one job (Docker up, one PX4 container, the tests, the container stopped, a summary), with a fake docker-up,
# a fake px4-sitl.ps1 and a fake ctest on PATH: no Docker, no PX4, no real test is touched. Windows only (PowerShell). LABELS spade.
if(WIN32)
    find_program(SPADE_POWERSHELL NAMES powershell)
    if(SPADE_POWERSHELL)
        cmake_path(SET SPADE_FC_RUN_REPO NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/..")
        add_test(NAME FcRun.RunsTheAutopilotTestsAsOneJob
            COMMAND "${SPADE_POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
                    -File "${CMAKE_CURRENT_SOURCE_DIR}/fc_run_test.ps1" "${SPADE_FC_RUN_REPO}")
        set_tests_properties(FcRun.RunsTheAutopilotTestsAsOneJob PROPERTIES
            LABELS spade
            TIMEOUT 180)
        # scripts/px4-sitl.ps1 start and -Stop, on a fake docker (no Docker, no PX4): every -Stop failure is named and exits 7, the log is
        # timestamp-ordered, the run folder must be a fully qualified path, a start creates PX4's log folder. LABELS spade.
        add_test(NAME Px4Sitl.StopReportsItsFailures
            COMMAND "${SPADE_POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
                    -File "${CMAKE_CURRENT_SOURCE_DIR}/px4_sitl_test.ps1" "${SPADE_FC_RUN_REPO}")
        set_tests_properties(Px4Sitl.StopReportsItsFailures PROPERTIES
            LABELS spade
            TIMEOUT 180)
        # The function that names the program in a v1 baseline capture.json (engine/tools/viewer/recorded-path.ps1, dot-sourced by
        # capture-v1-baselines.ps1): inside the repository root the root-relative forward-slash path, anywhere else (the user's home folder
        # included) the file name only, the root's case and a trailing separator not mattering. No capture runs. LABELS spade.
        add_test(NAME RecordedPath.NamesTheProgramRelativeToTheRepositoryRootNeverAbsolute
            COMMAND "${SPADE_POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
                    -File "${CMAKE_CURRENT_SOURCE_DIR}/recorded_path_test.ps1" "${SPADE_FC_RUN_REPO}")
        set_tests_properties(RecordedPath.NamesTheProgramRelativeToTheRepositoryRootNeverAbsolute PROPERTIES
            LABELS spade
            TIMEOUT 60)
    endif()
endif()

# The installer test's record (scripts/package-test-record.ps1, written by scripts/package-test.ps1 beside each setup.exe tested): every field
# the owner asked for is present for a pass, a fail and a run with no smoke, and the ledger row is one line with its nine cells. Only on
# Windows, where the installer test itself runs; no install, no display, no GPU. LABELS spade, as above.
if(WIN32)
    find_program(SPADE_POWERSHELL NAMES powershell)
    if(SPADE_POWERSHELL)
        cmake_path(SET SPADE_PACKAGE_TEST_RECORD NORMALIZE "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/package-test-record.ps1")
        add_test(NAME PackageTest.RecordHasEveryField
            COMMAND "${SPADE_POWERSHELL}" -NoProfile -ExecutionPolicy Bypass
                    -File "${CMAKE_CURRENT_SOURCE_DIR}/package_test_record_test.ps1" "${SPADE_PACKAGE_TEST_RECORD}")
        set_tests_properties(PackageTest.RecordHasEveryField PROPERTIES
            LABELS spade
            TIMEOUT 120)
    endif()
endif()

include(GoogleTest)
# WORKING_DIRECTORY is gtest_discover_tests()'s OWN top-level keyword, not a
# PROPERTIES entry (S5 T9 ticket B, first of two root causes -- see
# AppendSpadeLabels.cmake for the second): it used to sit inside PROPERTIES,
# which cmake_parse_arguments -- used internally by gtest_discover_tests() to
# split its own arguments -- has no concept of "inside PROPERTIES" as a
# nested scope for. It recognizes ITS OWN keywords (WORKING_DIRECTORY among
# them, see CMake's own Modules/GoogleTest.cmake) WHEREVER they appear in the
# argument list, so the old call's `PROPERTIES LABELS <labels>
# WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} TIMEOUT 60` had its own
# WORKING_DIRECTORY token silently reinterpreted as gtest_discover_tests()'s
# TOP-LEVEL WORKING_DIRECTORY argument, prematurely terminating the
# PROPERTIES capture right there -- everything after it (TIMEOUT and 60)
# fell into cmake_parse_arguments's UNPARSED_ARGUMENTS bucket, which
# gtest_discover_tests() never reads, and was silently dropped. Moving
# WORKING_DIRECTORY to its correct, dedicated top-level slot (this call)
# removes that collision; TIMEOUT below (a single scalar value, no embedded
# semicolon) now reaches CTest intact -- proof is in this task's report.
#
# LABELS is deliberately NOT listed here even though it has none of
# WORKING_DIRECTORY's collision problem -- see AppendSpadeLabels.cmake,
# included below, for the SECOND, independent bug that made it necessary to
# set LABELS a different way.
# NO_PRETTY_VALUES: by default GoogleTestAddTests.cmake registers a value-
# parameterized test under GetParam()'s PRINTED VALUE instead of the name its
# TestParamInfo generator assigns, so `ctest -N`/`ctest -R` would show a
# different name from the one --gtest_filter selects. This makes CTest use the
# real name everywhere. No TEST_P suite exists today (the one that needed this,
# a KAT-world agreement matrix, left this suite on 2026-10-01); the flag stays
# so the next one registers correctly without anyone rediscovering why.
gtest_discover_tests(spade_tests
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    NO_PRETTY_VALUES
    # DISCOVERY_TIMEOUT is NOT the same knob as PROPERTIES TIMEOUT below.
    # TIMEOUT 60 bounds how long each discovered test may RUN; this bounds how
    # long `spade_tests --gtest_list_tests` may take to ENUMERATE them, and its
    # CMake default is a mere 5 seconds. S7a's render suite grew this one
    # binary by ~750 tests across ten new test_render_*.cpp files, and on a
    # GitHub windows-latest runner the enumeration crossed that 5s line --
    # "Result: Process terminated due to timeout" at link time, so the job
    # died before a single test ran. It stayed invisible locally because this
    # box enumerates faster than the shared runner.
    DISCOVERY_TIMEOUT 180
    PROPERTIES
        TIMEOUT ${SPADE_BUDGET_BACKSTOP_S}
)

# SECOND ROOT CAUSE, and why LABELS is set here instead of above (S5 T9
# ticket B). Proved with a standalone repro script (this task's report has
# the transcript) rather than by reading GoogleTestAddTests.cmake alone:
# `PROPERTIES LABELS "spade;gpu"` builds a CORRECTLY escaped list value
# (`LABELS;spade\;gpu`, the `\;` meaning "one element containing a literal
# semicolon") all the way through gtest_discover_tests()'s own
# cmake_parse_arguments call, through the -D-forwarded cache variable
# GoogleTestAddTests.cmake's script-mode block re-reads, and into that
# module's OWN oneValueArgs re-capture -- the escape survives every one of
# those hops intact. It is LOST at the very last step:
# GoogleTestAddTests.cmake's write_test_to_file() forwards it into
# set_tests_properties() via `add_command(set_tests_properties ...
# ${arg_TEST_PROPERTIES})`, an UNQUOTED variable expansion inside a function
# call's argument list -- and CMake's unquoted-expansion argument-splitting
# rule (distinct from list()/foreach(IN LISTS)'s own escape-aware iteration)
# splits on EVERY literal `;` it finds, `\;` or not. "spade;gpu" -- meant to
# survive as one PROPERTIES value -- flattens into two separate, unpaired
# tokens, and the generated script ends up calling
# `set_tests_properties(... LABELS spade gpu)`: LABELS pairs with "spade"
# only, "gpu" dangles with no value and is silently dropped by
# set_tests_properties. This is a real limitation of GoogleTestAddTests.cmake
# itself (upstream CMake, not this project's code) -- no keyword reordering
# on our side can fix a bug inside its own internal forwarding.
#
# THE WORKAROUND: GoogleTest.cmake's own docs name the escape hatch --
# "If more fine-grained test control is needed, custom content may be
# provided through an external CTest script using the TEST_INCLUDE_FILES
# directory property. The set of discovered tests is made accessible to such
# a script via the <target>_TESTS variable." AppendSpadeLabels.cmake is that
# script: CTest evaluates TEST_INCLUDE_FILES entries in append order, so it
# runs AFTER gtest_discover_tests()'s own generated include (appended first,
# inside that function) has already `set(spade_tests_TESTS ...)` -- a REAL
# CMake list built by this module's own list-construction code, not
# reconstructed through the broken unquoted-expansion path -- and calls
# set_tests_properties() with a QUOTED "spade;gpu" literal written directly in
# THIS repo's own source text, which never needs the escape trick that
# breaks: a quoted argument is never list-split, regardless of what
# characters it contains.
set_property(DIRECTORY APPEND PROPERTY TEST_INCLUDE_FILES
    "${CMAKE_CURRENT_SOURCE_DIR}/AppendSpadeLabels.cmake"
)

# The budget pair end to end (budget_harness.hpp, test_budget_probe.cpp): each entry runs one probe test in its own spade_tests
# process, with the probe table and a watchdog floor lowered to 1 s, and passes when the process's output matches. The probes
# do nothing in the plain suite (they skip), so these are the only runs that exercise them. LABELS spade, as above.
set(SPADE_BUDGET_PROBE_TABLE "${CMAKE_CURRENT_SOURCE_DIR}/budget/probe_table.tsv")
function(spade_budget_run name filter env regex)
    add_test(NAME BudgetRun.${name} COMMAND $<TARGET_FILE:spade_tests> --gtest_filter=${filter})
    set_tests_properties(BudgetRun.${name} PROPERTIES
        LABELS spade
        ENVIRONMENT "SPADE_BUDGET_TABLE=${SPADE_BUDGET_PROBE_TABLE};SPADE_BUDGET_FLOOR_S=1;${env}"
        PASS_REGULAR_EXPRESSION "${regex}"
        TIMEOUT 120)
endfunction()
# A test that uses 0.30 s of CPU against a 0.2 s median (limit 0.2 s x the factor, 0.25 s today) is failed, naming used and allowed.
spade_budget_run(OverBudgetIsFailedWithTheBudgetLine BudgetProbe.BurnsCpu "SPADE_BUDGET_PROBE_CPU_S=0.30"
    "CPU budget exceeded: used [0-9.]+ s of [0-9.]+ s \\(median 0[.]200 s x [0-9.]+\\)")
# 0.15 s is within it, and its log line says so: the same CPU gives the same verdict whatever else the box is doing.
spade_budget_run(WithinBudgetPasses BudgetProbe.BurnsCpu "SPADE_BUDGET_PROBE_CPU_S=0.15"
    "BudgetProbe.BurnsCpu cpu=[0-9.]+ s .* verdict=within")
# A test that only waits (2 s = 10 x its quiet wall of 0.2 s, inside its 4 s watchdog) passes both.
spade_budget_run(SlowButNotHungPasses BudgetProbe.Sleeps "SPADE_BUDGET_PROBE_SLEEP_S=2"
    "BudgetProbe.Sleeps cpu=[0-9.]+ s wall=2[.][0-9]+ s .* verdict=within")
# The same wait past its watchdog (5 s against 4 s) passes the CPU budget and is caught only by the watchdog.
spade_budget_run(WaitingPastTheWatchdogIsHungNotOverBudget BudgetProbe.Sleeps "SPADE_BUDGET_PROBE_SLEEP_S=5"
    "hung     \\] BudgetProbe.Sleeps: no finish in 4 s .* within its CPU budget")
# A test that blocks forever, with no row, gets the floor alone (1 s here) and is named hung.
spade_budget_run(ABlockedTestIsStoppedAndNamedHung BudgetProbe.BlocksForever "SPADE_BUDGET_PROBE_BLOCK=1"
    "hung     \\] BudgetProbe.BlocksForever: no finish in 1 s .* unbudgeted")

# A table this run cannot use (refused, or not there) is not a build failure and not a stop: the run goes on with every test unbudgeted
# (watchdog only), and the one named test BudgetTable.TheTableThisRunLoadedHasNoFault fails with the fault. Gate 57 found the other way:
# main() returned 2 before RUN_ALL_TESTS, so gtest_discover_tests failed and one data file took down the whole build.
function(spade_budget_run_with_table name table filter env regex)
    add_test(NAME BudgetRun.${name} COMMAND $<TARGET_FILE:spade_tests> --gtest_filter=${filter})
    set(envs "SPADE_BUDGET_TABLE=${table}")
    if(NOT "${env}" STREQUAL "")
        list(APPEND envs "${env}")
    endif()
    set_tests_properties(BudgetRun.${name} PROPERTIES
        LABELS spade
        ENVIRONMENT "${envs}"
        PASS_REGULAR_EXPRESSION "${regex}"
        TIMEOUT 120)
endfunction()
set(SPADE_BUDGET_BROKEN_TABLE "${CMAKE_CURRENT_SOURCE_DIR}/budget/broken_table.tsv")
spade_budget_run_with_table(ARefusedTableFailsOneNamedTestAndNamesTheFault "${SPADE_BUDGET_BROKEN_TABLE}"
    "BudgetTable.TheTableThisRunLoadedHasNoFault" ""
    "the budget table .*broken_table[.]tsv: line 2: the header is not exactly")
spade_budget_run_with_table(ARefusedTableLeavesEveryOtherTestRunningUnbudgeted "${SPADE_BUDGET_BROKEN_TABLE}"
    "BudgetProbe.BurnsCpu" "SPADE_BUDGET_PROBE_CPU_S=0.15"
    "BudgetProbe.BurnsCpu cpu=[0-9.]+ s .*cpu_budget=none watchdog=1380 s verdict=unbudgeted")
spade_budget_run_with_table(AMissingTableFailsOneNamedTestAndNamesIt "${CMAKE_CURRENT_SOURCE_DIR}/budget/no_such_table.tsv"
    "BudgetTable.TheTableThisRunLoadedHasNoFault" ""
    "the budget table .*no_such_table[.]tsv cannot be opened")

# ------------------------------------------------------------------------------
# spade_bench: manual google-benchmark harness (bench/bench_core.cpp,
# bench/bench_sim.cpp). Deliberately NOT passed to gtest_discover_tests/
# add_test -- see either file's header comment for the "not ctest, run by
# hand" policy, in force until S6.
#
# spade::sim (Task 21): bench_sim.cpp benchmarks Simulation::step() itself, so
# it needs the whole stack sim carries PUBLICly -- physics, world, state,
# vehicles, core. spade::core stays listed too even though sim now pulls it
# in transitively: bench_core.cpp's own dependency (math_ops.hpp) predates
# sim's, and this target's link list should say what each file in it actually
# uses rather than rely on one file's transitive closure covering another's.
# ------------------------------------------------------------------------------
add_executable(spade_bench
    bench/bench_core.cpp
    bench/bench_sim.cpp
    bench/bench_render.cpp
    bench/bench_airflow.cpp
)

# spade_fp_strict here too, same reasoning as spade_tests above: bench_core.cpp
# calls spade::math::integrate_orientation directly (header-only math_ops.hpp
# inlines into this TU) and bench_sim.cpp builds scenario state inline --
# both are fp32 expressions this executable evaluates itself, not just calls
# into a pre-built library for.
# spade::render (base-package phase W6c, 2026-09-08): bench_render.cpp calls
# spade::render::render() directly to measure the CPU rasterizer's per-pixel
# fill cost -- the render side of the MV3 render-scale-cap question, whose
# present side the editor realm measured as neutral (1.03x). Listed explicitly
# rather than leaned on transitively, per this target's own stated convention
# that the link list should say what each file in it actually uses.
target_link_libraries(spade_bench PRIVATE
    spade::core
    spade::sim
    spade::render
    spade_warnings
    spade_fp_strict
    benchmark::benchmark
)

# NO spade::compute/volk/Vulkan::Headers LINK HERE, DELIBERATELY (S6 Task 10).
# bench_sim.cpp's new GPU families name compute::BackendDesc/BackendKind/
# PassDurationsNs -- all three Vulkan-FREE (compute/backend.hpp, already
# reachable via spade::sim's own PUBLIC link) -- and skip gracefully by
# catching Simulation::create()'s Code::unavailable rather than calling
# compute::vulkan_available() directly, so this file never includes a Vulkan
# header at all (see bench_sim.cpp's own header comment, "THE THIRD AND
# FOURTH SWEEPS", for why that distinction matters: spade_bench compiles
# bench_sim.cpp UNCONDITIONALLY, unlike spade_tests's GPU-touching test files,
# which are added to that target's sources only inside the SPADE_VULKAN guard
# immediately above -- so an unconditional Vulkan-header include here would
# break the SPADE_VULKAN=OFF configuration).
