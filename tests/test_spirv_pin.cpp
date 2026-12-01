// test_spirv_pin.cpp -- every existing kernel's SPIR-V is byte-identical across the stage 7 variant-build change
// (module API stage 7, Task B1; the lead's pin of 2026-11-07).
//
// RE-TAKEN once, in the PassParams commit (48 -> 64 bytes): the fourteen kernels that read pass_params (collision_dynamic,
// collision_fill, collision_gather, collision_static, field_dryden, field_environment, forces_drag, grid_build, grid_sort,
// integrate, medium_update, rotors, sensor_gnss, sensor_imu; 42 variants) declare the push-constant struct, so their words moved
// with its size; every other row (the airflow runner's kernels, the probes) is unchanged from before batch B. The proof that only
// the declaration moved is the standard set's device digest (68eff17213201d8f) and the GpuParity bands, both unchanged.
//
// Stage 7 adds SPADE_WG_X/Y/Z defines to the variant compile (cmake/SpadeSlang.cmake) so a grid kernel can be a 3D
// workgroup. A define a 1D kernel never reads must not move a byte of its SPIR-V, or a standard kernel's arithmetic
// could change silently. This table is FNV-1a 64 over each compiled variant's bytes as built from master bd207ee8,
// before the change; the test hashes what is embedded now. A PIN: green at red, and it must stay green. A kernel that
// is changed on purpose in a later task re-records its own rows in that task's commit, with the reason in the message.
//
// RE-TAKEN, the three `rotors` rows (tau_down, O144): RotorRow's reserved lane `_r0` is named `tau_down` in layouts.slang, and the kernel's
// SPIR-V carries the member name; no arithmetic moved (the kernel never reads the lane, and the GpuParity bands and the standard digest are
// unchanged). Every other row is unchanged.
// RE-TAKEN AGAIN, the same three `rotors` rows (K2 slice 1, 2026-11-25): the kernel's lag step takes the fall time constant when a positive tau_down
// and a command below the shaft speed say so (the host pass's own two lines), and assigns omega = omega_cmd when there is no lag (tau <= 0), since
// `w + (cmd - w) * 1` is not cmd in float. Old -> new: 32: 0xeabffc38c9ade1b3 -> 0x11e3103f50875e5a; 64: 0x4cd195a3816c6293 -> 0xff991416eb19603a; 128: 0xaabea42d4d5c55d3 -> 0xc4138b243d0493fa.
// Every other row is unchanged (the run named exactly these three).
// RE-TAKEN ONCE MORE, the same three `rotors` rows (the manual-flight slice, 2026-11-30): RotorRow's reserved lane `_r3` is named `armed` (uint) in layouts.slang
// (a host-side flag the kernel never reads; SPIR-V carries member names). Old -> new: 32: 0x11e3103f50875e5a -> 0xf3676ff19419d457; 64: 0xff991416eb19603a -> 0xeac4ba8bc96d9877;
// 128: 0xc4138b243d0493fa -> 0x0943a21778636db7. Every other row is unchanged (the run named exactly these three).
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>

#include "compute/spirv_variants.hpp"
#include "airflow_actuator_gather.spv.gen.hpp"
#include "airflow_line_load.spv.gen.hpp"
#include "airflow_line_tipcorr.spv.gen.hpp"
#include "airflow_dye_advect.spv.gen.hpp"
#include "airflow_dye_source.spv.gen.hpp"
#include "airflow_dye_tip.spv.gen.hpp"
#include "airflow_line_spread_binned.spv.gen.hpp"
#include "airflow_dye_publish.spv.gen.hpp"
#include "airflow_line_sample.spv.gen.hpp"
#include "airflow_line_spread.spv.gen.hpp"
#include "airflow_add_increments.spv.gen.hpp"
#include "airflow_add_one.spv.gen.hpp"
#include "airflow_advection.spv.gen.hpp"
#include "airflow_copy.spv.gen.hpp"
#include "airflow_divergence.spv.gen.hpp"
#include "airflow_gradient_subtract.spv.gen.hpp"
#include "airflow_mg_prolong.spv.gen.hpp"
#include "airflow_mg_residual.spv.gen.hpp"
#include "airflow_mg_restrict.spv.gen.hpp"
#include "airflow_mg_restrict_full.spv.gen.hpp"
#include "airflow_mg_smooth.spv.gen.hpp"
#include "airflow_pack_f16.spv.gen.hpp"
#include "airflow_pcg_apply.spv.gen.hpp"
#include "airflow_pcg_measure.spv.gen.hpp"
#include "airflow_pcg_scalars.spv.gen.hpp"
#include "airflow_pcg_update.spv.gen.hpp"
#include "airflow_plan_a_measure.spv.gen.hpp"
#include "airflow_publish_fields.spv.gen.hpp"
#include "airflow_region_mean.spv.gen.hpp"
#include "airflow_remove_mean.spv.gen.hpp"
#include "airflow_solid_divergence.spv.gen.hpp"
#include "airflow_solid_gradient.spv.gen.hpp"
#include "airflow_solid_velocities.spv.gen.hpp"
#include "airflow_tile_dot.spv.gen.hpp"
#include "airflow_tile_sum.spv.gen.hpp"
#include "airflow_tile_sum_probe.spv.gen.hpp"
#include "airflow_velocity_bc.spv.gen.hpp"
#include "airflow_viscous.spv.gen.hpp"
#include "airflow_wall_load.spv.gen.hpp"
#include "collision_dynamic.spv.gen.hpp"
#include "collision_fill.spv.gen.hpp"
#include "collision_gather.spv.gen.hpp"
#include "collision_shape.spv.gen.hpp"
#include "collision_static.spv.gen.hpp"
#include "denorm_probe.spv.gen.hpp"
#include "field_dryden.spv.gen.hpp"
#include "field_environment.spv.gen.hpp"
#include "forces_drag.spv.gen.hpp"
#include "forces_drag_points.spv.gen.hpp"
#include "fp32_math_probe.spv.gen.hpp"
#include "grid_build.spv.gen.hpp"
#include "grid_sort.spv.gen.hpp"
#include "integrate.spv.gen.hpp"
#include "medium_update.spv.gen.hpp"
#include "points_positions.spv.gen.hpp"
#include "rotors.spv.gen.hpp"
#include "sensor_gnss.spv.gen.hpp"
#include "sensor_imu.spv.gen.hpp"

namespace {

using spade::compute::SpirvVariantSet;

[[nodiscard]] uint64_t fnv1a64_words(const uint32_t* words, std::size_t count) {
    uint64_t h = 0xcbf29ce484222325ull;
    for (std::size_t i = 0; i < count; ++i) {
        for (int b = 0; b < 4; ++b) {
            h ^= static_cast<uint8_t>(words[i] >> (8 * b));
            h *= 0x100000001b3ull;
        }
    }
    return h;
}

struct Row {
    const SpirvVariantSet* set;
    const char* name;
    uint32_t workgroup_size;
    uint64_t hash;
};

// L90 (2026-11-18): airflow_advection and airflow_dye_advect (the velocity sampler reads an ambient ghost past an outlet face) and
// airflow_velocity_bc (an outlet's faces are left to the projection) changed bytes on purpose; their nine rows are the new compile's.
const Row kRows[] = {
    {&spade::compute::gen::kSpvVariants_airflow_actuator_gather, "airflow_actuator_gather", 32, 0x4e277f29c0b7972aull},
    {&spade::compute::gen::kSpvVariants_airflow_actuator_gather, "airflow_actuator_gather", 64, 0xf87449936054de8aull},
    {&spade::compute::gen::kSpvVariants_airflow_actuator_gather, "airflow_actuator_gather", 128, 0xb443b6d75cfb914aull},
    // P4c: the actuator line's three kernels, recorded at the build that first compiled them (new kernels, not moved ones).
    {&spade::compute::gen::kSpvVariants_airflow_line_load, "airflow_line_load", 32, 0xa8b04616db337126ull},
    {&spade::compute::gen::kSpvVariants_airflow_line_load, "airflow_line_load", 64, 0x9d39dba38a0056c6ull},
    {&spade::compute::gen::kSpvVariants_airflow_line_load, "airflow_line_load", 128, 0xeeb393910fbda186ull},
    // L72k A1: the tip/smearing correction kernel, new (recorded at the build that first compiled it).
    {&spade::compute::gen::kSpvVariants_airflow_line_tipcorr, "airflow_line_tipcorr", 32, 0x06b05fe82c6f498eull},
    {&spade::compute::gen::kSpvVariants_airflow_line_tipcorr, "airflow_line_tipcorr", 64, 0x9c9d26bf1009a4eeull},
    {&spade::compute::gen::kSpvVariants_airflow_line_tipcorr, "airflow_line_tipcorr", 128, 0x1341a512de277c2eull},
    // P10: the passive dye's three kernels, new (recorded at the build that first compiled them).
    {&spade::compute::gen::kSpvVariants_airflow_dye_advect, "airflow_dye_advect", 32, 0x0e12bc9b0e388f8aull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_advect, "airflow_dye_advect", 64, 0x2e85bd84a1a9496aull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_advect, "airflow_dye_advect", 128, 0xb53c69a655fe942aull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_source, "airflow_dye_source", 32, 0xf1137aad6328daf9ull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_source, "airflow_dye_source", 64, 0x46dfa6765d69d259ull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_source, "airflow_dye_source", 128, 0x202ab6914ec57a19ull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_tip, "airflow_dye_tip", 32, 0x2ebabab9183be89cull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_tip, "airflow_dye_tip", 64, 0xf79281624491c0fcull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_tip, "airflow_dye_tip", 128, 0xabcda4407aa6c4bcull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread_binned, "airflow_line_spread_binned", 32, 0x570822b903a6c88cull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread_binned, "airflow_line_spread_binned", 64, 0xdcd7bcc4375352acull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread_binned, "airflow_line_spread_binned", 128, 0x37eac5ae8903976cull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_publish, "airflow_dye_publish", 32, 0x34cec21e31178564ull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_publish, "airflow_dye_publish", 64, 0xb74b46b23a7b0e44ull},
    {&spade::compute::gen::kSpvVariants_airflow_dye_publish, "airflow_dye_publish", 128, 0x21b57c39973d7084ull},
    {&spade::compute::gen::kSpvVariants_airflow_line_sample, "airflow_line_sample", 32, 0xfc4bbca18bcd96cdull},
    {&spade::compute::gen::kSpvVariants_airflow_line_sample, "airflow_line_sample", 64, 0x09d39026c7b4df6dull},
    {&spade::compute::gen::kSpvVariants_airflow_line_sample, "airflow_line_sample", 128, 0xd28935fd2777492dull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread, "airflow_line_spread", 32, 0x7f75dfc7d6fcb5b1ull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread, "airflow_line_spread", 64, 0xd98bda559dcd6351ull},
    {&spade::compute::gen::kSpvVariants_airflow_line_spread, "airflow_line_spread", 128, 0x2c4144e530d9cc11ull},
    {&spade::compute::gen::kSpvVariants_airflow_add_increments, "airflow_add_increments", 32, 0x965d899125eba947ull},
    {&spade::compute::gen::kSpvVariants_airflow_add_increments, "airflow_add_increments", 64, 0x7b5ddec1bed6fee7ull},
    {&spade::compute::gen::kSpvVariants_airflow_add_increments, "airflow_add_increments", 128, 0x3ef92492d1bc98a7ull},
    {&spade::compute::gen::kSpvVariants_airflow_add_one, "airflow_add_one", 32, 0x6cdff9ab96d5e17eull},
    {&spade::compute::gen::kSpvVariants_airflow_add_one, "airflow_add_one", 64, 0x3355e3a7176ab35eull},
    {&spade::compute::gen::kSpvVariants_airflow_add_one, "airflow_add_one", 128, 0xf262343195c0a71eull},
    {&spade::compute::gen::kSpvVariants_airflow_advection, "airflow_advection", 32, 0xbd952d77e96e847eull},
    {&spade::compute::gen::kSpvVariants_airflow_advection, "airflow_advection", 64, 0x54a8430c266500deull},
    {&spade::compute::gen::kSpvVariants_airflow_advection, "airflow_advection", 128, 0x12c7f8c23175681eull},
    {&spade::compute::gen::kSpvVariants_airflow_copy, "airflow_copy", 32, 0xafbbcbf43729c891ull},
    {&spade::compute::gen::kSpvVariants_airflow_copy, "airflow_copy", 64, 0xccb64e62782a14b1ull},
    {&spade::compute::gen::kSpvVariants_airflow_copy, "airflow_copy", 128, 0x26ed6c0f4f2ed3f1ull},
    {&spade::compute::gen::kSpvVariants_airflow_divergence, "airflow_divergence", 32, 0x0a9ae19292910ca6ull},
    {&spade::compute::gen::kSpvVariants_airflow_divergence, "airflow_divergence", 64, 0xa1031c309c2f8546ull},
    {&spade::compute::gen::kSpvVariants_airflow_divergence, "airflow_divergence", 128, 0x445ec1a426543906ull},
    {&spade::compute::gen::kSpvVariants_airflow_gradient_subtract, "airflow_gradient_subtract", 32, 0x88cdb88d2b4b6bbeull},
    {&spade::compute::gen::kSpvVariants_airflow_gradient_subtract, "airflow_gradient_subtract", 64, 0x57a31f251339979eull},
    {&spade::compute::gen::kSpvVariants_airflow_gradient_subtract, "airflow_gradient_subtract", 128, 0x41df1b019afd30deull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_prolong, "airflow_mg_prolong", 32, 0x1ca148fc8f207b5full},
    {&spade::compute::gen::kSpvVariants_airflow_mg_prolong, "airflow_mg_prolong", 64, 0x508da48f95c55f3full},
    {&spade::compute::gen::kSpvVariants_airflow_mg_prolong, "airflow_mg_prolong", 128, 0x1017d28373935f7full},
    {&spade::compute::gen::kSpvVariants_airflow_mg_residual, "airflow_mg_residual", 32, 0x01f16f1baf6d7d2bull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_residual, "airflow_mg_residual", 64, 0x03fbdfe0d7116c8bull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_residual, "airflow_mg_residual", 128, 0x914bb9ed47af6c4bull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict, "airflow_mg_restrict", 32, 0x54f2beb3a1646547ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict, "airflow_mg_restrict", 64, 0x84622131b0346c67ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict, "airflow_mg_restrict", 128, 0x6c5f8e7dd209f9a7ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict_full, "airflow_mg_restrict_full", 32, 0x00a11104c37e9bf7ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict_full, "airflow_mg_restrict_full", 64, 0xa5b3fb17a576f9d7ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_restrict_full, "airflow_mg_restrict_full", 128, 0x67e5fe2dbd526597ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_smooth, "airflow_mg_smooth", 32, 0x6a6e33dbb72cc146ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_smooth, "airflow_mg_smooth", 64, 0x913f4ff111594626ull},
    {&spade::compute::gen::kSpvVariants_airflow_mg_smooth, "airflow_mg_smooth", 128, 0xb9a34a12aa726ce6ull},
    {&spade::compute::gen::kSpvVariants_airflow_pack_f16, "airflow_pack_f16", 32, 0xa41872aecc00fa1cull},
    {&spade::compute::gen::kSpvVariants_airflow_pack_f16, "airflow_pack_f16", 64, 0x055d8b1c49fc9f7cull},
    {&spade::compute::gen::kSpvVariants_airflow_pack_f16, "airflow_pack_f16", 128, 0x64fd97dac1dbc23cull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_apply, "airflow_pcg_apply", 32, 0x29c5cb02ce829168ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_apply, "airflow_pcg_apply", 64, 0x28676990d0a96ac8ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_apply, "airflow_pcg_apply", 128, 0xa1f5292d24cc0a88ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_measure, "airflow_pcg_measure", 32, 0xe14cad46cb47ff61ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_measure, "airflow_pcg_measure", 64, 0x3177d25c77acd601ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_measure, "airflow_pcg_measure", 128, 0x8495de017da401c1ull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_scalars, "airflow_pcg_scalars", 32, 0x458e0cd4e3d4164eull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_scalars, "airflow_pcg_scalars", 64, 0xe8a1ef29255fb8aeull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_scalars, "airflow_pcg_scalars", 128, 0xcad21fe21f38946eull},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_update, "airflow_pcg_update", 32, 0x9c607db68b920c7full},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_update, "airflow_pcg_update", 64, 0xfe16061920a3735full},
    {&spade::compute::gen::kSpvVariants_airflow_pcg_update, "airflow_pcg_update", 128, 0xb49f6a643b1c1b1full},
    {&spade::compute::gen::kSpvVariants_airflow_plan_a_measure, "airflow_plan_a_measure", 32, 0x1e7986226da66266ull},
    {&spade::compute::gen::kSpvVariants_airflow_plan_a_measure, "airflow_plan_a_measure", 64, 0x67eb4b87eadff906ull},
    {&spade::compute::gen::kSpvVariants_airflow_plan_a_measure, "airflow_plan_a_measure", 128, 0x2b480a4ac31c7446ull},
    {&spade::compute::gen::kSpvVariants_airflow_publish_fields, "airflow_publish_fields", 32, 0x166068f53adbbedbull},
    {&spade::compute::gen::kSpvVariants_airflow_publish_fields, "airflow_publish_fields", 64, 0xc3460a0efa17273bull},
    {&spade::compute::gen::kSpvVariants_airflow_publish_fields, "airflow_publish_fields", 128, 0xececff851ded63fbull},
    {&spade::compute::gen::kSpvVariants_airflow_region_mean, "airflow_region_mean", 32, 0x1ee84b6144653d83ull},
    {&spade::compute::gen::kSpvVariants_airflow_region_mean, "airflow_region_mean", 64, 0x6e20a10af7f70fe3ull},
    {&spade::compute::gen::kSpvVariants_airflow_region_mean, "airflow_region_mean", 128, 0x53a89b0cf30f1523ull},
    {&spade::compute::gen::kSpvVariants_airflow_remove_mean, "airflow_remove_mean", 32, 0x06648700235057b9ull},
    {&spade::compute::gen::kSpvVariants_airflow_remove_mean, "airflow_remove_mean", 64, 0x90adbd218f27bc59ull},
    {&spade::compute::gen::kSpvVariants_airflow_remove_mean, "airflow_remove_mean", 128, 0x550004dc2d60f819ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_divergence, "airflow_solid_divergence", 32, 0xddaf6cc8c27a8920ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_divergence, "airflow_solid_divergence", 64, 0xf4474fae409f5780ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_divergence, "airflow_solid_divergence", 128, 0x4cc12028dfacae40ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_gradient, "airflow_solid_gradient", 32, 0xd6ae23c2d405b139ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_gradient, "airflow_solid_gradient", 64, 0x393092ea87ddc599ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_gradient, "airflow_solid_gradient", 128, 0x8d1af5b4a55527d9ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_velocities, "airflow_solid_velocities", 32, 0xb5f42e4fa823b654ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_velocities, "airflow_solid_velocities", 64, 0xb3a5c610301a3434ull},
    {&spade::compute::gen::kSpvVariants_airflow_solid_velocities, "airflow_solid_velocities", 128, 0x19916df0a462fc74ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_dot, "airflow_tile_dot", 32, 0x8638a62cbe9a1623ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_dot, "airflow_tile_dot", 64, 0x14cdb2352941c403ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_dot, "airflow_tile_dot", 128, 0xfdb398c56853d1c3ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum, "airflow_tile_sum", 32, 0xb04c9c3d640d7ddbull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum, "airflow_tile_sum", 64, 0x43409d0b99f3e23bull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum, "airflow_tile_sum", 128, 0x4b7d0b5b16fc397bull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum_probe, "airflow_tile_sum_probe", 32, 0x2aff03562872d667ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum_probe, "airflow_tile_sum_probe", 64, 0xaeb76ba4cc08ab07ull},
    {&spade::compute::gen::kSpvVariants_airflow_tile_sum_probe, "airflow_tile_sum_probe", 128, 0x16540778f89ca247ull},
    {&spade::compute::gen::kSpvVariants_airflow_velocity_bc, "airflow_velocity_bc", 32, 0x2ac488dd74cd0f20ull},
    {&spade::compute::gen::kSpvVariants_airflow_velocity_bc, "airflow_velocity_bc", 64, 0x80dfdea5ee554f00ull},
    {&spade::compute::gen::kSpvVariants_airflow_velocity_bc, "airflow_velocity_bc", 128, 0x280201bc292a0e40ull},
    {&spade::compute::gen::kSpvVariants_airflow_viscous, "airflow_viscous", 32, 0x05ecc24794ebb3edull},
    {&spade::compute::gen::kSpvVariants_airflow_viscous, "airflow_viscous", 64, 0xd3d020721b22a8cdull},
    {&spade::compute::gen::kSpvVariants_airflow_viscous, "airflow_viscous", 128, 0xf8e92b6d34ea508dull},
    {&spade::compute::gen::kSpvVariants_airflow_wall_load, "airflow_wall_load", 32, 0x9e4bf20fc23c46ffull},
    {&spade::compute::gen::kSpvVariants_airflow_wall_load, "airflow_wall_load", 64, 0x10230fab97999b5full},
    {&spade::compute::gen::kSpvVariants_airflow_wall_load, "airflow_wall_load", 128, 0x15b20fe22b98011full},
    {&spade::compute::gen::kSpvVariants_collision_dynamic, "collision_dynamic", 32, 0x2528955c9c01cfc7ull},
    {&spade::compute::gen::kSpvVariants_collision_dynamic, "collision_dynamic", 64, 0x731966c7e0f4bde7ull},
    {&spade::compute::gen::kSpvVariants_collision_dynamic, "collision_dynamic", 128, 0x10e25901fc9e5b27ull},
    {&spade::compute::gen::kSpvVariants_collision_fill, "collision_fill", 32, 0x74f163f1e63005e6ull},
    {&spade::compute::gen::kSpvVariants_collision_fill, "collision_fill", 64, 0xdb5d7d5603c4e3c6ull},
    {&spade::compute::gen::kSpvVariants_collision_fill, "collision_fill", 128, 0x34589801169c8606ull},
    {&spade::compute::gen::kSpvVariants_collision_gather, "collision_gather", 32, 0xa316bb50f748c14cull},
    {&spade::compute::gen::kSpvVariants_collision_gather, "collision_gather", 64, 0x3153dd13b39836acull},
    {&spade::compute::gen::kSpvVariants_collision_gather, "collision_gather", 128, 0x642daffd15acd16cull},
    // L68: the rigid_contact module's kernel, recorded at the build that first compiled it (a new kernel, not a moved one).
    {&spade::compute::gen::kSpvVariants_collision_shape, "collision_shape", 32, 0x72fb9c94950178e3ull},
    {&spade::compute::gen::kSpvVariants_collision_shape, "collision_shape", 64, 0x7748f71981cb6643ull},
    {&spade::compute::gen::kSpvVariants_collision_shape, "collision_shape", 128, 0xa2a4af94ead8eb83ull},
    {&spade::compute::gen::kSpvVariants_collision_static, "collision_static", 32, 0xc91d4bdceeae0b0aull},
    {&spade::compute::gen::kSpvVariants_collision_static, "collision_static", 64, 0x15ecf658ddc8d4aaull},
    {&spade::compute::gen::kSpvVariants_collision_static, "collision_static", 128, 0xb9a2c7d112ff1feaull},
    {&spade::compute::gen::kSpvVariants_denorm_probe, "denorm_probe", 64, 0xaf6ac072a7fbe415ull},
    {&spade::compute::gen::kSpvVariants_field_dryden, "field_dryden", 32, 0xf2c2ec6302726040ull},
    {&spade::compute::gen::kSpvVariants_field_dryden, "field_dryden", 64, 0xe982a96ce7a9b420ull},
    {&spade::compute::gen::kSpvVariants_field_dryden, "field_dryden", 128, 0x2e9096f732588760ull},
    {&spade::compute::gen::kSpvVariants_field_environment, "field_environment", 32, 0x208a5dbb84c69ed2ull},
    {&spade::compute::gen::kSpvVariants_field_environment, "field_environment", 64, 0xe41e0695edc7aaf2ull},
    {&spade::compute::gen::kSpvVariants_field_environment, "field_environment", 128, 0xfe64539f0460f432ull},
    {&spade::compute::gen::kSpvVariants_forces_drag, "forces_drag", 32, 0x31d28a856b48d837ull},
    {&spade::compute::gen::kSpvVariants_forces_drag, "forces_drag", 64, 0x354f7cefc0845997ull},
    {&spade::compute::gen::kSpvVariants_forces_drag, "forces_drag", 128, 0x0db5a35d184dc3d7ull},
    // Stage 7 D1: the two kernels batch D adds, recorded at the build that first compiled them (a new kernel, not a moved one).
    {&spade::compute::gen::kSpvVariants_forces_drag_points, "forces_drag_points", 32, 0xd28b4685d6a66980ull},
    {&spade::compute::gen::kSpvVariants_forces_drag_points, "forces_drag_points", 64, 0xdac2f0a5b0d69820ull},
    {&spade::compute::gen::kSpvVariants_forces_drag_points, "forces_drag_points", 128, 0x2bbcb95b5064d260ull},
    {&spade::compute::gen::kSpvVariants_fp32_math_probe, "fp32_math_probe", 64, 0x7925132bb5e42de4ull},
    // L87: grid_build.slang skips a body flagged no_body_contact (one more bit test at the listing, matching grid.cpp);
    // the three variants changed for that reason alone, and no other kernel did.
    {&spade::compute::gen::kSpvVariants_grid_build, "grid_build", 32, 0x01018001b786ad12ull},
    {&spade::compute::gen::kSpvVariants_grid_build, "grid_build", 64, 0x6be53a52b43d7c32ull},
    {&spade::compute::gen::kSpvVariants_grid_build, "grid_build", 128, 0x37b3bf39d123ea72ull},
    {&spade::compute::gen::kSpvVariants_grid_sort, "grid_sort", 32, 0x642930fd030ae986ull},
    {&spade::compute::gen::kSpvVariants_grid_sort, "grid_sort", 64, 0x64e34942ac9d9de6ull},
    {&spade::compute::gen::kSpvVariants_grid_sort, "grid_sort", 128, 0x1908a33d8303d0a6ull},
    {&spade::compute::gen::kSpvVariants_integrate, "integrate", 32, 0x0d2b179f87365fd5ull},
    {&spade::compute::gen::kSpvVariants_integrate, "integrate", 64, 0x03108c92543260b5ull},
    {&spade::compute::gen::kSpvVariants_integrate, "integrate", 128, 0xacca70bc341634f5ull},
    {&spade::compute::gen::kSpvVariants_medium_update, "medium_update", 32, 0x6459a7d73b74cff8ull},
    {&spade::compute::gen::kSpvVariants_medium_update, "medium_update", 64, 0x184907d7ed7c4518ull},
    {&spade::compute::gen::kSpvVariants_medium_update, "medium_update", 128, 0x419284400c19a158ull},
    {&spade::compute::gen::kSpvVariants_points_positions, "points_positions", 32, 0x0f34ed07b2209ee8ull},
    {&spade::compute::gen::kSpvVariants_points_positions, "points_positions", 64, 0xd345cfee9c44e588ull},
    {&spade::compute::gen::kSpvVariants_points_positions, "points_positions", 128, 0x7e4a8a4a8e723348ull},
    {&spade::compute::gen::kSpvVariants_rotors, "rotors", 32, 0xf3676ff19419d457ull},
    {&spade::compute::gen::kSpvVariants_rotors, "rotors", 64, 0xeac4ba8bc96d9877ull},
    {&spade::compute::gen::kSpvVariants_rotors, "rotors", 128, 0x0943a21778636db7ull},
    // sensor_gnss and sensor_imu RE-RECORDED (physics/sensor-errors, O140 phase 1): layouts.slang renamed three IMU pads, `_reserved0` and one GNSS pad to
    // their new fields (range_a, range_g, adc_bits, turn_on_sigma_a/g, turn_on_bias) at the SAME offsets, and the struct member names are debug names in
    // the SPIR-V, so the six rows below moved while the arithmetic did not: no kernel reads a renamed field. The proof: the whole `-L gpu` (459 run, 0
    // failed) with the GpuParity bands and the device digests unchanged. Old rows: gnss 0x854c23616d09a025 / 0x5fb791a8bdf48005 / 0xc71797259f222145,
    // imu 0xadcc2664630f477b / 0xcc1780c9b753fedb / 0xe8868504fd6db51b.
    {&spade::compute::gen::kSpvVariants_sensor_gnss, "sensor_gnss", 32, 0x2aea467be50911dcull},
    {&spade::compute::gen::kSpvVariants_sensor_gnss, "sensor_gnss", 64, 0x47375a9d3fd6493cull},
    {&spade::compute::gen::kSpvVariants_sensor_gnss, "sensor_gnss", 128, 0xafd54560d157227cull},
    {&spade::compute::gen::kSpvVariants_sensor_imu, "sensor_imu", 32, 0xf12c72df6c441623ull},
    {&spade::compute::gen::kSpvVariants_sensor_imu, "sensor_imu", 64, 0x82072dedd3440703ull},
    {&spade::compute::gen::kSpvVariants_sensor_imu, "sensor_imu", 128, 0xca1600dd3df43dc3ull},
};

}  // namespace

TEST(SpirvPin, EveryExistingKernelVariantIsByteIdentical) {
    for (const Row& row : kRows) {
        const spade::compute::SpirvVariant* found = nullptr;
        for (std::size_t i = 0; i < row.set->count; ++i) {
            if (row.set->variants[i].workgroup_size == row.workgroup_size) found = &row.set->variants[i];
        }
        ASSERT_NE(found, nullptr) << row.name << " has no variant compiled for " << row.workgroup_size;
        EXPECT_EQ(fnv1a64_words(found->words, found->word_count), row.hash)
            << row.name << " at local size " << row.workgroup_size << " changed bytes";
    }
}

// The table is the whole set: a variant of a pinned kernel that the table does not name is a new compile this pin
// has not seen, and says so.
TEST(SpirvPin, TheTableNamesEveryVariantOfEveryPinnedKernel) {
    for (const Row& row : kRows) {
        std::size_t named = 0;
        for (const Row& other : kRows) {
            if (other.set == row.set) ++named;
        }
        EXPECT_EQ(named, row.set->count) << row.name;
    }
}
