// GlRenderer -- see the header for why this exists and what it deliberately is
// not.

#include "render_gl/gl_renderer.hpp"
#include "render_gl/pattern_glsl.hpp"
#include "render_gl/pbr_glsl.hpp"
#include "render/surface_pattern.hpp"
#include "render/pbr_lite.hpp"  // validate_material_surfaces(), the one validator the CPU draw uses

#include <bit>
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glad/glad.h>

// ⚠ THE VENDORED GLAD IS GENERATED UP TO GL 4.1, AND SSBOs ARE 4.3. Every
// FUNCTION this file calls is 4.1 or earlier and is present, but one (below);
// for SSBOs the only thing missing is the enum. Defined here behind an
// #ifndef, with the value from the GL registry, which has never changed.
//
// ⭐ THIRD INSTANCE TODAY OF THE SAME SPECIES: WHAT A LOADER DECLARES IS A
// PROPERTY OF HOW IT WAS GENERATED, NOT OF THE GL SPEC. ImGui's bundled loader
// is filtered to what ImGui uses (no GL_BGRA, no glTexSubImage2D); Windows'
// <GL/gl.h> stops at 1.1 (no GL_CLAMP_TO_EDGE); this glad stops at 4.1. v1 hit
// the identical wall and worked around it the same way -- Engine.cpp loads
// glDispatchCompute and friends by hand for exactly this reason.
#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#endif
#ifndef GL_MAX_SHADER_STORAGE_BLOCK_SIZE
#define GL_MAX_SHADER_STORAGE_BLOCK_SIZE 0x90DE
#endif

// One 4.3 FUNCTION too, since GL shadows: glCopyImageSubData, which seeds a
// frame's shadow map from the static one. Its type, from the registry's
// signature, under a name of our own so it cannot clash with a later glad.
// create() refuses a context below 4.3, so the entry point always exists.
typedef void(APIENTRYP SpadePfnGlCopyImageSubData)(GLuint src, GLenum src_target, GLint src_level, GLint src_x,
                                                   GLint src_y, GLint src_z, GLuint dst, GLenum dst_target,
                                                   GLint dst_level, GLint dst_x, GLint dst_y, GLint dst_z,
                                                   GLsizei width, GLsizei height, GLsizei depth);

// And three for the flow march's empty-space pass (airflow plan §7.2), a
// compute shader writing an image: 4.2's glBindImageTexture and
// glMemoryBarrier, 4.3's glDispatchCompute.
typedef void(APIENTRYP SpadePfnGlBindImageTexture)(GLuint unit, GLuint texture, GLint level, GLboolean layered,
                                                   GLint layer, GLenum access, GLenum format);
typedef void(APIENTRYP SpadePfnGlDispatchCompute)(GLuint groups_x, GLuint groups_y, GLuint groups_z);
typedef void(APIENTRYP SpadePfnGlMemoryBarrier)(GLbitfield barriers);
// KHR_parallel_shader_compile (and its ARB twin), optional: loaded only when
// the driver lists it, for the flow programs' background compile (7g).
typedef void(APIENTRYP SpadePfnGlMaxShaderCompilerThreads)(GLuint count);
#ifndef GL_COMPLETION_STATUS_KHR
#define GL_COMPLETION_STATUS_KHR 0x91B1
#endif
#ifndef GL_COMPUTE_SHADER
#define GL_COMPUTE_SHADER 0x91B9
#endif
#ifndef GL_TEXTURE_FETCH_BARRIER_BIT
#define GL_TEXTURE_FETCH_BARRIER_BIT 0x00000008
#endif

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include "core/error.hpp"
#include "render/raster_cpu.hpp"  // overlay_geometry(), kOverlayDepthBias
#include "render/segmentation.hpp"  // segment_colour(), item_segment_colour()
#include "render/layer_gate.hpp"  // layer_drawn (H4)
#include "render/raymarch.hpp"    // kRaymarchMaxSteps, kRaymarchSurfaceEpsilon
#include "render/shadow.hpp"      // kNoOccluder, kShadowDepthBias
#include "world/sdf.hpp"          // SdfNode, SdfTransform, kMaxSdfDepth

namespace spade::render_gl {
namespace {

// ---------------------------------------------------------------------------
// This renderer's own GL entry points, loaded through the caller's
// GlProcLoader into its Impl. glad's header gives the types and enums only:
// no glad_gl* pointer and no gladLoad* call is referenced, so an installed
// spade::render_gl exports no GL loader symbol to clash with a consumer's
// own (Interface's plan 513e1b8). It is also not static mutable state.
// ---------------------------------------------------------------------------
#define SPADE_GL_FUNCTIONS(X) \
    X(PFNGLGETSTRINGPROC, GetString) \
    X(PFNGLGETSTRINGIPROC, GetStringi) \
    X(PFNGLACTIVETEXTUREPROC, ActiveTexture) \
    X(PFNGLATTACHSHADERPROC, AttachShader) \
    X(PFNGLBINDBUFFERPROC, BindBuffer) \
    X(PFNGLBINDBUFFERBASEPROC, BindBufferBase) \
    X(PFNGLBINDFRAMEBUFFERPROC, BindFramebuffer) \
    X(SpadePfnGlBindImageTexture, BindImageTexture) \
    X(PFNGLBINDTEXTUREPROC, BindTexture) \
    X(PFNGLBINDVERTEXARRAYPROC, BindVertexArray) \
    X(PFNGLBLENDEQUATIONPROC, BlendEquation) \
    X(PFNGLBLENDFUNCPROC, BlendFunc) \
    X(PFNGLBLENDFUNCSEPARATEPROC, BlendFuncSeparate) \
    X(PFNGLBUFFERDATAPROC, BufferData) \
    X(PFNGLBUFFERSUBDATAPROC, BufferSubData) \
    X(PFNGLCHECKFRAMEBUFFERSTATUSPROC, CheckFramebufferStatus) \
    X(PFNGLCLEARPROC, Clear) \
    X(PFNGLCLEARBUFFERFVPROC, ClearBufferfv) \
    X(PFNGLCOMPILESHADERPROC, CompileShader) \
    X(SpadePfnGlCopyImageSubData, CopyImageSubData) \
    X(PFNGLCREATEPROGRAMPROC, CreateProgram) \
    X(PFNGLCREATESHADERPROC, CreateShader) \
    X(PFNGLCULLFACEPROC, CullFace) \
    X(PFNGLDELETEBUFFERSPROC, DeleteBuffers) \
    X(PFNGLDELETEFRAMEBUFFERSPROC, DeleteFramebuffers) \
    X(PFNGLDELETEPROGRAMPROC, DeleteProgram) \
    X(PFNGLDELETEQUERIESPROC, DeleteQueries) \
    X(PFNGLDELETESHADERPROC, DeleteShader) \
    X(PFNGLDELETETEXTURESPROC, DeleteTextures) \
    X(PFNGLDELETEVERTEXARRAYSPROC, DeleteVertexArrays) \
    X(PFNGLDEPTHFUNCPROC, DepthFunc) \
    X(PFNGLDEPTHMASKPROC, DepthMask) \
    X(PFNGLDEPTHRANGEPROC, DepthRange) \
    X(PFNGLCOLORMASKPROC, ColorMask) \
    X(PFNGLDISABLEPROC, Disable) \
    X(SpadePfnGlDispatchCompute, DispatchCompute) \
    X(PFNGLDRAWARRAYSPROC, DrawArrays) \
    X(PFNGLDRAWBUFFERPROC, DrawBuffer) \
    X(PFNGLDRAWBUFFERSPROC, DrawBuffers) \
    X(PFNGLDRAWARRAYSINSTANCEDPROC, DrawArraysInstanced) \
    X(PFNGLDRAWELEMENTSINSTANCEDPROC, DrawElementsInstanced) \
    X(PFNGLENABLEPROC, Enable) \
    X(PFNGLENABLEVERTEXATTRIBARRAYPROC, EnableVertexAttribArray) \
    X(PFNGLFRAMEBUFFERTEXTURE2DPROC, FramebufferTexture2D) \
    X(PFNGLFRONTFACEPROC, FrontFace) \
    X(PFNGLGENBUFFERSPROC, GenBuffers) \
    X(PFNGLGENFRAMEBUFFERSPROC, GenFramebuffers) \
    X(PFNGLGENQUERIESPROC, GenQueries) \
    X(PFNGLGENTEXTURESPROC, GenTextures) \
    X(PFNGLGENVERTEXARRAYSPROC, GenVertexArrays) \
    X(PFNGLGETINTEGERVPROC, GetIntegerv) \
    X(PFNGLGETPROGRAMINFOLOGPROC, GetProgramInfoLog) \
    X(PFNGLGETPROGRAMIVPROC, GetProgramiv) \
    X(PFNGLGETQUERYOBJECTIVPROC, GetQueryObjectiv) \
    X(PFNGLGETQUERYOBJECTUI64VPROC, GetQueryObjectui64v) \
    X(PFNGLBEGINQUERYPROC, BeginQuery) \
    X(PFNGLENDQUERYPROC, EndQuery) \
    X(PFNGLGETSHADERINFOLOGPROC, GetShaderInfoLog) \
    X(PFNGLGETSHADERIVPROC, GetShaderiv) \
    X(PFNGLGETUNIFORMLOCATIONPROC, GetUniformLocation) \
    X(PFNGLLINKPROGRAMPROC, LinkProgram) \
    X(SpadePfnGlMemoryBarrier, MemoryBarrier) \
    X(PFNGLPOLYGONMODEPROC, PolygonMode) \
    X(PFNGLREADBUFFERPROC, ReadBuffer) \
    X(PFNGLPOINTSIZEPROC, PointSize) \
    X(PFNGLSHADERSOURCEPROC, ShaderSource) \
    X(PFNGLTEXIMAGE2DPROC, TexImage2D) \
    X(PFNGLTEXIMAGE3DPROC, TexImage3D) \
    X(PFNGLTEXPARAMETERIPROC, TexParameteri) \
    X(PFNGLUNIFORM1FPROC, Uniform1f) \
    X(PFNGLUNIFORM1IPROC, Uniform1i) \
    X(PFNGLUNIFORM1UIPROC, Uniform1ui) \
    X(PFNGLUNIFORM2FPROC, Uniform2f) \
    X(PFNGLUNIFORM2UIPROC, Uniform2ui) \
    X(PFNGLUNIFORM3FVPROC, Uniform3fv) \
    X(PFNGLUNIFORM4FVPROC, Uniform4fv) \
    X(PFNGLUNIFORMMATRIX4FVPROC, UniformMatrix4fv) \
    X(PFNGLUSEPROGRAMPROC, UseProgram) \
    X(PFNGLVERTEXATTRIBPOINTERPROC, VertexAttribPointer) \
    X(PFNGLVIEWPORTPROC, Viewport)

struct GlApi {
#define SPADE_GL_MEMBER(type, name) type name = nullptr;
    SPADE_GL_FUNCTIONS(SPADE_GL_MEMBER)
#undef SPADE_GL_MEMBER
};

// The state draw() and upload_scene() rely on, SET on entry rather than
// assumed (the hosting contract, docs/design/rendering/render-gl-hosting.md;
// the lead, 2026-10-20). A host with an immediate-mode UI (ImGui, Qt)
// routinely leaves scissor on and sRGB in any state, and either would clip or
// re-encode the frame with no refusal. Set even when the call then refuses.
// glClipControl (GL 4.5) stays assumed at its default.
void set_assumed_state(const GlApi& gl) {
    gl.Disable(GL_SCISSOR_TEST);
    gl.Disable(GL_STENCIL_TEST);
    gl.Disable(GL_RASTERIZER_DISCARD);
    gl.Disable(GL_FRAMEBUFFER_SRGB);
    gl.ColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    gl.DepthRange(0.0, 1.0);
    gl.BindBuffer(GL_PIXEL_UNPACK_BUFFER, 0);
}

// A loader hands back void*; GL wants function pointers. memcpy rather than
// a cast between object and function pointers, which pedantic gcc flags.
template <class Fn>
[[nodiscard]] Fn as_function(void* p) {
    static_assert(sizeof(Fn) == sizeof(void*), "function and object pointers differ in size here");
    Fn fn = nullptr;
    std::memcpy(&fn, &p, sizeof fn);
    return fn;
}

// Fills `gl` from `loader`. Returns the first name the loader could not
// resolve, or nullptr when every entry point resolved.
[[nodiscard]] const char* load_gl(GlApi& gl, GlProcLoader loader) {
#define SPADE_GL_LOAD(type, name)                               \
    gl.name = as_function<type>(loader("gl" #name));            \
    if (gl.name == nullptr) return "gl" #name;
    SPADE_GL_FUNCTIONS(SPADE_GL_LOAD)
#undef SPADE_GL_LOAD
    return nullptr;
}

// ---------------------------------------------------------------------------
// The shaders, embedded. See the header: v1 loads these from a CWD-relative
// path and dies "with no window ever opening" when launched from elsewhere.
// A renderer whose correctness depends on the caller's working directory has a
// failure mode it does not need.
//
// std430 layouts are written out explicitly rather than trusted to match a C++
// struct by luck -- GpuMaterial below pads to 32 bytes on purpose, because
// vec4+uint is 20 bytes of data with 16-byte alignment and a silent mismatch
// here reads as "the colours are wrong" three files away.
// ---------------------------------------------------------------------------

constexpr const char* kGlslVersion = "#version 430 core\n";

// One GLSL port of render/scene.hpp's sky_gradient_color() and
// horizon_blend(), and of render/shadow.cpp's sample_shadow(), shared by the
// background and the mesh programs.
constexpr const char* kCommonSrc = R"GLSL(
uniform vec3 uSkyZenith;
uniform vec3 uSkyHorizon;
uniform float uHorizonStrength;  // 0 outside shaded mode, as raster_cpu passes it
uniform float uHorizonOnset;

// The sun's shadow maps. Unit 0: the CPU's static map (or, for a frame whose
// dynamic casters have no map of their own, this frame's copy with them added).
// Unit 8: the dynamic casters' own map, fitted to them and drawn each frame
// (rendering/soft-shadows, RND-10). uShadowEnabled is 0 unless shaded mode asks
// for shadows and the scene has a map, as raster_cpu decides.
layout(binding = 0) uniform sampler2D uShadowMap;
layout(binding = 8) uniform sampler2D uFocusMap;
uniform uint uShadowEnabled;
uniform mat4 uLightViewProj;
uniform uint uShadowSize;
uniform float uNoOccluder;    // shadow.hpp's kNoOccluder
uniform float uShadowBias;    // shadow.hpp's kShadowDepthBias
uniform float uFilterTexels;  // RenderOptions::shadow_filter_texels; 0 is the single texel
uniform float uStaticSlack;   // shadow.hpp's shadow_tap_slack() of the static map, metres
uniform uint uFocusEnabled;
uniform mat4 uFocusViewProj;
uniform uint uFocusSize;
uniform float uFocusBias;     // shadow.hpp's kFocusShadowDepthBias
uniform float uFocusSlack;

// One map's share of sample_shadow(), the GLSL port of shadow.cpp's: lit outside
// the map's footprint (SR-17 clause 6) and where no caster landed. 1 lit, 0
// shadowed. `n` is the receiver's unit normal, either sign: its plane, carried
// to a texel's centre, may lift it toward the sun, never sink it. With a filter,
// the area-weighted box `uFilterTexels` wide about the point, each texel with its
// own plane, rows first in increasing order; a tap away from the point's own
// texel carries `slack` more bias (a neighbouring face, at a convex edge); and
// where no texel under the box is nearer than the point, lit without the planes.
float lookup_shadow_map(sampler2D tex, mat4 vp, uint size_u, float bias, float slack, vec3 world, vec3 n) {
    vec4 p = vp * vec4(world, 1.0);
    if (p.x < -1.0 || p.x > 1.0 || p.y < -1.0 || p.y > 1.0) return 1.0;
    float size_f = float(size_u);
    int last = int(size_u) - 1;
    int tx = clamp(int((p.x * 0.5 + 0.5) * size_f), 0, last);
    int ty = clamp(int((p.y * 0.5 + 0.5) * size_f), 0, last);
    vec3 row0 = vec3(vp[0][0], vp[1][0], vp[2][0]);
    vec3 row1 = vec3(vp[0][1], vp[1][1], vp[2][1]);
    vec3 row2 = vec3(vp[0][2], vp[1][2], vp[2][2]);
    if (!(uFilterTexels > 0.0)) {
        float occluder = texelFetch(tex, ivec2(tx, ty), 0).r;
        if (occluder == uNoOccluder) return 1.0;
        float facing = dot(n, row2);
        if (abs(facing) < 0.05) facing = facing < 0.0 ? -0.05 : 0.05;
        float dx = (float(tx) + 0.5) / size_f * 2.0 - 1.0 - p.x;
        float dy = (float(ty) + 0.5) / size_f * 2.0 - 1.0 - p.y;
        float along = dx * dot(n, row0) / dot(row0, row0) + dy * dot(n, row1) / dot(row1, row1);
        return (max(p.z, p.z - along / facing) < occluder - bias) ? 0.0 : 1.0;
    }
    float half_w = 0.5 * uFilterTexels;
    float vx = (p.x * 0.5 + 0.5) * size_f;
    float vy = (p.y * 0.5 + 0.5) * size_f;
    int x0 = int(floor(vx - half_w)), x1 = int(floor(vx + half_w));
    int y0 = int(floor(vy - half_w)), y1 = int(floor(vy + half_w));
    float nearest = uNoOccluder;
    for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
            nearest = max(nearest, texelFetch(tex, ivec2(clamp(x, 0, last), clamp(y, 0, last)), 0).r);
        }
    }
    if (nearest - bias <= p.z) return 1.0;
    float facing = dot(n, row2);
    if (abs(facing) < 0.05) facing = facing < 0.0 ? -0.05 : 0.05;
    float lit_sum = 0.0;
    float weight_sum = 0.0;
    for (int y = y0; y <= y1; ++y) {
        float wy = min(float(y + 1), vy + half_w) - max(float(y), vy - half_w);
        if (!(wy > 0.0)) continue;
        int cy = clamp(y, 0, last);
        for (int x = x0; x <= x1; ++x) {
            float wx = min(float(x + 1), vx + half_w) - max(float(x), vx - half_w);
            if (!(wx > 0.0)) continue;
            int cx = clamp(x, 0, last);
            float w = wx * wy;
            float occluder = texelFetch(tex, ivec2(cx, cy), 0).r;
            float lit = 1.0;
            if (occluder != uNoOccluder) {
                float dx = (float(cx) + 0.5) / size_f * 2.0 - 1.0 - p.x;
                float dy = (float(cy) + 0.5) / size_f * 2.0 - 1.0 - p.y;
                float along = dx * dot(n, row0) / dot(row0, row0) + dy * dot(n, row1) / dot(row1, row1);
                float depth = max(p.z, p.z - along / facing);
                float b = bias + ((cx == tx && cy == ty) ? 0.0 : slack);
                lit = (depth < occluder - b) ? 0.0 : 1.0;
            }
            lit_sum += w * lit;
            weight_sum += w;
        }
    }
    return weight_sum > 0.0 ? lit_sum / weight_sum : 1.0;
}

// ShadowSet::sample(): lit by the product of the world's map and, when the
// dynamic casters have a map of their own, that one.
float sample_shadow(vec3 world, vec3 n) {
    if (uShadowEnabled == 0u) return 1.0;
    float lit = lookup_shadow_map(uShadowMap, uLightViewProj, uShadowSize, uShadowBias, uStaticSlack, world, n);
    if (uFocusEnabled != 0u && lit > 0.0) {
        lit *= lookup_shadow_map(uFocusMap, uFocusViewProj, uFocusSize, uFocusBias, uFocusSlack, world, n);
    }
    return lit;
}

vec3 sky_gradient_color(vec3 ray) {
    float len = sqrt(dot(ray, ray));
    float elevation = len > 0.0 ? ray.y / len : 1.0;
    float horizon_fraction = clamp(1.0 - elevation, 0.0, 1.0);
    return uSkyZenith + (uSkyHorizon - uSkyZenith) * horizon_fraction;
}

// SR-17a. Returns ground_color exactly at strength 0, by its form.
vec3 horizon_blend(vec3 ground_color, vec3 sky_color, float view_distance) {
    if (uHorizonStrength <= 0.0 || uHorizonOnset <= 0.0) return ground_color;
    float r = view_distance / uHorizonOnset;
    float t = (r * r) / (1.0 + r * r);
    return ground_color + (sky_color - ground_color) * (t * uHorizonStrength);
}
)GLSL";

constexpr const char* kVertexSrc = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNrm;

// THE MECHANISM. Per-instance transforms live here and the CPU never touches
// one at draw time; the shader indexes by gl_InstanceID plus the base this
// mesh's batch starts at -- v1's `instanceStartIndex`, same idea.
layout(std430, binding = 0) readonly buffer Transforms { mat4 uModel[]; };

uniform uint uInstanceBase;
uniform mat4 uViewProj;

out vec3 vNormal;
out vec3 vWorld;
flat out uint vInstance;

void main() {
    uint idx = uInstanceBase + uint(gl_InstanceID);
    mat4 m = uModel[idx];
    vec4 world = m * vec4(aPos, 1.0);
    // Use the inverse-transpose: mat3(m) tilts normals under a per-axis scale.
    // The cofactor matrix is det * inverse-transpose. Det's sign keeps a
    // mirrored normal outward, and the fragment shader normalizes.
    // render/scene.hpp's transform_normal() uses the same rule. It keeps
    // mat3(m) for conformal matrices so CPU goldens stay bit-identical.
    // GL has no goldens, so it does not need that branch.
    mat3 l = mat3(m);
    mat3 cofactor = mat3(cross(l[1], l[2]), cross(l[2], l[0]), cross(l[0], l[1]));
    vNormal = cofactor * aNrm * sign(dot(l[0], cofactor[0]));
    vWorld = world.xyz;
    vInstance = idx;
    gl_Position = uViewProj * world;
}
)GLSL";

// The flow volume on GL (airflow visualization plan §7.1), a port of
// render/flow_sample.cpp. V and S are GL_RGBA16UI 3D textures of raw halves.
// Trilinear is cell-centred, by nested lerps, and reads a corner only when
// its axis fraction is above 0. A read corner whose exponent bits are all
// ones (inf or NaN) is no-data. Bit tests and unpackHalf2x16 keep the
// driver's own half and NaN handling out of it. The colour maps are their 256
// stops, a row per ColourMapId, interpolated as colour_map_at() does.
constexpr const char* kFlowSampleSrc = R"GLSL(
layout(binding = 1) uniform usampler3D uFlowV;  // u, v, w, dye
layout(binding = 2) uniform usampler3D uFlowS;  // p, |omega|, q-hat, lambda2-hat
layout(binding = 3) uniform sampler2D uFlowColourTable;  // 256 x 3, a row per ColourMapId
uniform vec3 uFlowOrigin;
uniform float uFlowInvCell;  // 1 / cell, as the CPU's FlowSampler holds it

void flow_axis(float coordinate, float origin, int n, out int i0, out int i1, out float f) {
    float g = clamp((coordinate - origin) * uFlowInvCell - 0.5, 0.0, float(n - 1));
    float base = floor(g);
    i0 = int(base);
    i1 = min(i0 + 1, n - 1);
    f = g - base;
}

// False on no-data. `channel` is a FlowChannel: 0-3 in V, 4-7 in S.
bool flow_sample_channel(vec3 p, uint channel, out float value) {
    ivec3 n = textureSize(uFlowV, 0);
    int x0, x1, y0, y1, z0, z1;
    float fx, fy, fz;
    flow_axis(p.x, uFlowOrigin.x, n.x, x0, x1, fx);
    flow_axis(p.y, uFlowOrigin.y, n.y, y0, y1, fy);
    flow_axis(p.z, uFlowOrigin.z, n.z, z0, z1, fz);
    float c[8] = float[8](0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for (int dz = 0; dz <= (fz > 0.0 ? 1 : 0); ++dz) {
        for (int dy = 0; dy <= (fy > 0.0 ? 1 : 0); ++dy) {
            for (int dx = 0; dx <= (fx > 0.0 ? 1 : 0); ++dx) {
                ivec3 cell = ivec3(dx == 1 ? x1 : x0, dy == 1 ? y1 : y0, dz == 1 ? z1 : z0);
                uvec4 t = channel < 4u ? texelFetch(uFlowV, cell, 0) : texelFetch(uFlowS, cell, 0);
                uint h = t[int(channel & 3u)];
                if ((h & 0x7C00u) == 0x7C00u) {
                    value = 0.0;
                    return false;
                }
                c[dz * 4 + dy * 2 + dx] = unpackHalf2x16(h).x;
            }
        }
    }
    float a = c[0] + (c[1] - c[0]) * fx;
    float b = c[2] + (c[3] - c[2]) * fx;
    float d = c[4] + (c[5] - c[4]) * fx;
    float e = c[6] + (c[7] - c[6]) * fx;
    float lo = a + (b - a) * fy;
    float hi = d + (e - d) * fy;
    value = lo + (hi - lo) * fz;
    return true;
}

// `quantity` is a FlowQuantity: 0 speed, then u, v, w, dye, pressure,
// vorticity, q-hat and lambda2-hat, which are FlowChannel 0 to 7.
bool flow_sample_quantity(vec3 p, uint quantity, out float value) {
    if (quantity == 0u) {
        float u, v, w;
        if (!flow_sample_channel(p, 0u, u) || !flow_sample_channel(p, 1u, v) || !flow_sample_channel(p, 2u, w)) {
            value = 0.0;
            return false;
        }
        value = sqrt(u * u + v * v + w * w);
        return true;
    }
    return flow_sample_channel(p, quantity - 1u, value);
}

vec3 flow_colour_map(float t, uint map) {
    int row = int(map);
    float x = clamp(t, 0.0, 1.0) * 255.0;
    if (!(x < 255.0)) return texelFetch(uFlowColourTable, ivec2(255, row), 0).rgb;
    int i = int(x);
    float u = x - float(i);
    vec3 a = texelFetch(uFlowColourTable, ivec2(i, row), 0).rgb;
    vec3 b = texelFetch(uFlowColourTable, ivec2(i + 1, row), 0).rgb;
    return a + (b - a) * u;
}
)GLSL";

// Surface colouring (render/flow_field.hpp), for the mesh and CSG programs.
// A fragment inside the volume's box takes its quantity's colour at its own
// world point, unlit. raster_cpu's draw_flow_surface_colouring() colours the
// point it rebuilds from depth. No-data keeps the shaded colour. Off in a
// program that never sets uFlowColouring. Needs kFlowSampleSrc before it.
constexpr const char* kFlowSurfaceSrc = R"GLSL(
uniform uint uFlowColouring;
uniform uint uFlowQuantity;
uniform uint uFlowColourMap;
uniform vec3 uFlowBoxMin;
uniform vec3 uFlowBoxMax;
uniform float uFlowRangeMin;
uniform float uFlowInvSpan;
uniform uint uFlowConstant;
uniform vec3 uFlowConstantColour;
uniform uint uFlowWallsOnly;  // RND-8
uniform float uFlowOffset;    // metres: offset_cells times the volume's cell
uniform uint uFlowExtrapolate;  // the line through the read and the one an offset further out, to the wall (2 v(offset) - v(2 offset) with no search), as raster_cpu
uniform float uFlowSearch;      // metres: search_cells times the volume's cell; on past a no-data read, half a cell at a time, as raster_cpu
uniform float uFlowHalfCell;    // metres: half the volume's cell
uniform uint uFlowShade;        // lit for shape: the colour times floor + (1 - floor) max(N.L, 0), as raster_cpu
uniform vec3 uFlowSun;          // the scene's sun direction, toward the sun
uniform float uFlowShadeFloor;

// `normal` is the surface's, unit and turned toward the eye, or 0 where
// unknown; `wall` is DrawItem::flow_wall (RND-8) as 0, or the bits of its DrawItem::flow_gain (a float, never 0 as bits: 1.0 is 0x3F800000). The value is read off
// the wall along the normal, as raster_cpu reads it, and scaled about the map's centre by the gain.
vec3 flow_colour_surface(vec3 world, vec3 normal, uint wall, vec3 shaded) {
    if (uFlowColouring == 0u) return shaded;
    if (uFlowWallsOnly != 0u && wall == 0u) return shaded;
    if (any(lessThan(world, uFlowBoxMin)) || any(greaterThan(world, uFlowBoxMax))) return shaded;
    float value;
    float read_at = uFlowOffset;  // how far from the wall the value was read
    if (!flow_sample_quantity(world + normal * uFlowOffset, uFlowQuantity, value)) {
        bool found = false;
        if (uFlowSearch > 0.0) {
            for (float d = uFlowHalfCell; d <= uFlowSearch + 1e-6 * uFlowHalfCell && !found; d += uFlowHalfCell) {
                found = flow_sample_quantity(world + normal * (uFlowOffset + d), uFlowQuantity, value);
                if (found) read_at = uFlowOffset + d;
            }
        }
        if (!found) return shaded;
    }
    if (uFlowExtrapolate != 0u) {
        // the line through the read at read_at and the one an offset further out, taken to the wall, as raster_cpu
        float far_value;
        if (!flow_sample_quantity(world + normal * (read_at + uFlowOffset), uFlowQuantity, far_value)) return shaded;
        value = read_at == uFlowOffset ? 2.0 * value - far_value : value - (far_value - value) * (read_at / uFlowOffset);
    }
    if (uFlowConstant != 0u) return uFlowConstantColour;
    if (wall != 0u && uFlowInvSpan > 0.0) {  // this wall's own range: scaled about the map's centre, as raster_cpu
        float gain = uintBitsToFloat(wall);
        float centre = uFlowRangeMin + 0.5 / uFlowInvSpan;
        value = centre + (value - centre) * gain;
    }
    vec3 colour = flow_colour_map((value - uFlowRangeMin) * uFlowInvSpan, uFlowColourMap);
    if (uFlowShade != 0u) colour *= uFlowShadeFloor + (1.0 - uFlowShadeFloor) * max(dot(normal, uFlowSun), 0.0);
    return colour;
}

// The face's normal from screen derivatives, turned toward the eye, as
// raster_cpu takes the triangle's. Call it in uniform control flow.
vec3 flow_face_normal(vec3 world) {
    vec3 n = cross(dFdx(world), dFdy(world));
    float len = length(n);
    if (!(len > 0.0)) return vec3(0.0);
    n /= len;
    return dot(n, uCamPos - world) < 0.0 ? -n : n;
}
)GLSL";

// A flow layer's prepared transfers and isos as scalars (see draw()):
// transfer k at 36 k; iso k at 144 + 44 k, its colour_by transfer 8 later.
// Shared by the march and the brick pass. Needs kFlowSampleSrc before it.
constexpr const char* kFlowParamsSrc = R"GLSL(
uniform vec4 uFlowParams[80];

const int kIsoBase = 144;
const int kIsoFloats = 44;

float P(int i) { return uFlowParams[i >> 2][i & 3]; }

// A prepared transfer at `b`: quantity, map, constant?, range min, inverse
// span, point count, -, -, constant colour, -, then 8 (value, sigma) points
// and 7 inverse widths. apply_transfer()'s colour and extinction.
vec3 transfer_colour(int b, float value) {
    if (P(b + 2) != 0.0) return vec3(P(b + 8), P(b + 9), P(b + 10));
    return flow_colour_map((value - P(b + 3)) * P(b + 4), uint(P(b + 1)));
}

float transfer_sigma(int b, float value) {
    int last = int(P(b + 5)) - 1;
    if (!(value > P(b + 12))) return P(b + 13);
    if (!(value < P(b + 12 + 2 * last))) return P(b + 13 + 2 * last);
    int i = 0;
    while (!(value < P(b + 12 + 2 * (i + 1)))) ++i;
    float u = (value - P(b + 12 + 2 * i)) * P(b + 28 + i);
    return P(b + 13 + 2 * i) + (P(b + 15 + 2 * i) - P(b + 13 + 2 * i)) * u;
}
)GLSL";

// Empty space (airflow plan §7.2, step 7e): one invocation per 8^3 brick
// takes each channel's range over the brick and a one-cell apron (every
// cell a sample inside the brick can read). The brick is empty when every
// transfer's extinction is 0 over its quantity's range, and every iso's
// level lies strictly outside its quantity's range with no no-data. There a
// step can neither emit, absorb nor cross an iso. Ranges widen by a few
// ulps of their largest magnitude, as far as a trilinear sample can round
// past its corners. Needs kFlowSampleSrc and kFlowParamsSrc before it.
constexpr const char* kFlowBrickSrc = R"GLSL(
layout(local_size_x = 4, local_size_y = 4, local_size_z = 4) in;
layout(binding = 0, r8ui) uniform writeonly uimage3D uFlowEmptyOut;
uniform uint uTransferCount;
uniform uint uIsoCount;

// False when no cell holds a value for the quantity. Speed's range is
// bounded by the velocity channels' largest magnitudes.
bool quantity_range(uint q, float mn[8], float mx[8], out float lo, out float hi) {
    lo = 0.0;
    hi = 0.0;
    if (q == 0u) {
        float s2 = 0.0;
        for (int c = 0; c < 3; ++c) {
            if (mn[c] > mx[c]) return false;
            float m = max(abs(mn[c]), abs(mx[c]));
            s2 += m * m;
        }
        hi = sqrt(s2);
    } else {
        int c = int(q) - 1;
        if (mn[c] > mx[c]) return false;
        lo = mn[c];
        hi = mx[c];
    }
    // A nested lerp can round a few ulps of its largest corner past the
    // range, never more; a range of one value interpolates exactly.
    float w = max(abs(lo), abs(hi)) * 1e-5;
    lo -= w;
    hi += w;
    return true;
}

bool quantity_has_no_data(uint q, bool nd[8]) {
    return q == 0u ? (nd[0] || nd[1] || nd[2]) : nd[int(q) - 1];
}

void main() {
    ivec3 brick = ivec3(gl_GlobalInvocationID);
    if (any(greaterThanEqual(brick, imageSize(uFlowEmptyOut)))) return;
    ivec3 n = textureSize(uFlowV, 0);
    ivec3 c0 = max(brick * 8 - 1, ivec3(0));
    ivec3 c1 = min(brick * 8 + 8, n - 1);
    float mn[8];
    float mx[8];
    bool nd[8];
    for (int c = 0; c < 8; ++c) {
        mn[c] = 3.402823466e+38;
        mx[c] = -3.402823466e+38;
        nd[c] = false;
    }
    for (int z = c0.z; z <= c1.z; ++z) {
        for (int y = c0.y; y <= c1.y; ++y) {
            for (int x = c0.x; x <= c1.x; ++x) {
                uvec4 a = texelFetch(uFlowV, ivec3(x, y, z), 0);
                uvec4 b = texelFetch(uFlowS, ivec3(x, y, z), 0);
                for (int c = 0; c < 8; ++c) {
                    uint h = c < 4 ? a[c] : b[c - 4];
                    if ((h & 0x7C00u) == 0x7C00u) {
                        nd[c] = true;
                        continue;
                    }
                    float v = unpackHalf2x16(h).x;
                    mn[c] = min(mn[c], v);
                    mx[c] = max(mx[c], v);
                }
            }
        }
    }
    bool empty = true;
    for (int k = 0; k < int(uTransferCount) && empty; ++k) {
        int b = 36 * k;
        float lo, hi;
        if (!quantity_range(uint(P(b)), mn, mx, lo, hi)) continue;  // every step there is clear
        float m = max(transfer_sigma(b, lo), transfer_sigma(b, hi));
        for (int i = 0; i < int(P(b + 5)); ++i) {
            float e = P(b + 12 + 2 * i);
            if (e > lo && e < hi) m = max(m, P(b + 13 + 2 * i));
        }
        if (m > 0.0) empty = false;
    }
    for (int k = 0; k < int(uIsoCount) && empty; ++k) {
        int b = kIsoBase + k * kIsoFloats;
        uint q = uint(P(b));
        float lo, hi;
        if (quantity_has_no_data(q, nd) || !quantity_range(q, mn, mx, lo, hi)) {
            empty = false;
        } else {
            float level = P(b + 1);
            if (!(hi < level || lo >= level)) empty = false;
        }
    }
    imageStore(uFlowEmptyOut, brick, uvec4(empty ? 1u : 0u, 0u, 0u, 0u));
}
)GLSL";

// A flow layer, ray-marched (airflow visualization plan §7.1, step 7c): a
// port of render/flow_render.cpp's march_flow_ray(), drawn on the layer's
// box's back faces (kCsgVertexSrc) with depth clamp, so every pixel the box
// covers runs one march. The ray, the box clip and the near and far limits
// are the CSG pass's. The march stops at the frame's opaque depth, which a
// depth-only copy of the opaque passes leaves in uOpaqueDepth. Half-cell
// steps by multiplication, the last one partial; iso crossings refined by
// four bisections and a linear step, nearest first; emission and absorption
// with every transfer at once; out at T < 1/256. GLSL's exp() stands in for
// exp32(). The result blends as C + T * behind (ONE, SRC_ALPHA). An opaque
// iso writes its depth; any other pixel writes back the depth it had.
// With uSkip, a step in an empty brick (7e) runs, and so does the last step
// whose midpoint is still in that brick; the steps between change nothing,
// so the frame is the unskipped march's. With uHalf (7f) it marches a
// half-scale image into this renderer's own target: (C, T) and an opaque
// iso's depth, which kFlowCompositeSrc then lays over the frame. Needs
// kFlowSampleSrc and kFlowParamsSrc before it.
//
// Its loops are not unrolled (an NVIDIA pragma; other drivers ignore it).
// Unrolled, this one program was 9.0 s of a cold create()'s 10.4 s on the
// RTX 3060 Ti (572.83, GpuGlCreateCost, 2026-10-21); not, 3.3 s, and the
// march costs the same (FlowLayerCostAt128CubedAnd1080p: volume 62.9 ms
// against 64.9, iso 20.1 against 18.1, within run-to-run noise).
constexpr const char* kFlowVolumeFragmentSrc = R"GLSL(
#pragma optionNV(unroll none)
uniform mat4 uViewProj;
uniform vec3 uBoxMin;
uniform vec3 uBoxMax;
uniform vec3 uCamPos;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uForward;
uniform float uInvTanHalfFov;
uniform float uAspect;
uniform vec2 uViewport;
uniform float uNear;
uniform float uFar;
uniform float uProj22;  // the projection's depth terms, to undo window depth
uniform float uProj32;
layout(binding = 4) uniform sampler2D uOpaqueDepth;
uniform float uStep;
uniform float uInvStep;
uniform uint uTransferCount;
uniform uint uIsoCount;
uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uAmbient;
uniform float uSunIntensity;
layout(binding = 5) uniform usampler3D uFlowEmpty;  // 1 per empty 8^3 brick (7e)
uniform uint uSkip;
uniform uint uHalf;  // 1: a half-scale march into this renderer's own target (7f)

layout(location = 0) out vec4 fragColor;
layout(location = 1) out float fragIsoDepth;  // an opaque iso's window depth, else 2

bool iso_offset(int k, vec3 origin, vec3 dir, float t, out float f) {
    int b = kIsoBase + k * kIsoFloats;
    float v;
    if (!flow_sample_quantity(origin + dir * t, uint(P(b)), v)) {
        f = 0.0;
        return false;
    }
    f = v - P(b + 1);
    return true;
}

float refine_crossing(int k, vec3 origin, vec3 dir, float ta, float fa, float tb, float fb) {
    for (int i = 0; i < 4; ++i) {  // kIsoBisections
        float tm = 0.5 * (ta + tb);
        float fm;
        if (!iso_offset(k, origin, dir, tm, fm)) break;
        if ((fa < 0.0) != (fm < 0.0)) {
            tb = tm;
            fb = fm;
        } else {
            ta = tm;
            fa = fm;
        }
    }
    float span = fa - fb;
    return span != 0.0 ? ta + (tb - ta) * (fa / span) : 0.5 * (ta + tb);
}

// shade_iso(): its colour or colour_by's, lit about the field's gradient
// (central differences one cell apart), turned toward the eye.
vec3 shade_iso(int k, vec3 q, vec3 dir, inout bool crossed_no_data) {
    int b = kIsoBase + k * kIsoFloats;
    uint quantity = uint(P(b));
    vec3 base = vec3(P(b + 4), P(b + 5), P(b + 6));
    if (P(b + 3) != 0.0) {
        float v;
        if (!flow_sample_quantity(q, uint(P(b + 8)), v)) {
            crossed_no_data = true;
        } else {
            base = transfer_colour(b + 8, v);
        }
    }
    vec3 grad = vec3(0.0);
    bool ok = true;
    for (int a = 0; a < 3 && ok; ++a) {
        vec3 e = vec3(0.0);
        e[a] = uStep;
        float hi, lo;
        bool hi_ok = flow_sample_quantity(q + e, quantity, hi);
        bool lo_ok = flow_sample_quantity(q - e, quantity, lo);
        ok = hi_ok && lo_ok;
        grad[a] = hi - lo;
    }
    float len = sqrt(grad.x * grad.x + grad.y * grad.y + grad.z * grad.z);
    vec3 normal = ok && len > 0.0 ? grad / len : -dir;
    if (dot(normal, dir) > 0.0) normal = -normal;
    float ndl = max(dot(normal, uSunDir), 0.0);
    return base * (uSunColor * (uSunIntensity * ndl) + uAmbient);
}

void main() {
    float x_ndc = 2.0 * gl_FragCoord.x / uViewport.x - 1.0;
    float y_ndc = 2.0 * gl_FragCoord.y / uViewport.y - 1.0;
    vec3 ray = uForward + uRight * (x_ndc * uAspect / uInvTanHalfFov) + uUp * (y_ndc / uInvTanHalfFov);
    vec3 dir = normalize(ray);
    float cos_theta = dot(dir, uForward);

    float t_enter = -3.402823466e+38;
    float t_exit = 3.402823466e+38;
    for (int a = 0; a < 3; ++a) {
        if (dir[a] == 0.0) {
            if (uCamPos[a] < uBoxMin[a] || uCamPos[a] > uBoxMax[a]) discard;
            continue;
        }
        float inv = 1.0 / dir[a];
        float ta = (uBoxMin[a] - uCamPos[a]) * inv;
        float tb = (uBoxMax[a] - uCamPos[a]) * inv;
        t_enter = max(t_enter, min(ta, tb));
        t_exit = min(t_exit, max(ta, tb));
    }
    if (!(t_enter <= t_exit && t_exit >= 0.0)) discard;
    ivec2 depth_texel = ivec2(gl_FragCoord.xy) * (uHalf != 0u ? 2 : 1);
    float depth = texelFetch(uOpaqueDepth, min(depth_texel, textureSize(uOpaqueDepth, 0) - 1), 0).r;
    float t_end = min(uFar / cos_theta, t_exit);
    if (depth < 1.0) {
        // An opaque surface hides the air behind it.
        t_end = min(t_end, (uProj32 / ((2.0 * depth - 1.0) + uProj22)) / cos_theta);
    }
    float t_start = max(uNear / cos_theta, t_enter);

    vec3 colour = vec3(0.0);
    float transmittance = 1.0;
    bool crossed_no_data = false;
    float opaque_t = -1.0;
    if (t_start < t_end) {
        float length = t_end - t_start;
        float full = floor(length * uInvStep);
        uint n_full = uint(full);
        float last = max(0.0, length - full * uStep);
        uint n = n_full + (last > 0.0 ? 1u : 0u);
        int n_isos = int(uIsoCount);
        float prev_f[4] = float[4](0.0, 0.0, 0.0, 0.0);
        float prev_t[4] = float[4](0.0, 0.0, 0.0, 0.0);
        bool prev_valid[4] = bool[4](false, false, false, false);
        uint next = 0u;
        for (uint i = 0u; i < n && opaque_t < 0.0; i = next) {
            next = i + 1u;
            float t0 = t_start + float(i) * uStep;
            float dt = i < n_full ? uStep : last;
            float tm = t0 + 0.5 * dt;
            vec3 p = uCamPos + dir * tm;
            if (uSkip != 0u && i + 2u < n_full) {
                ivec3 nb = textureSize(uFlowEmpty, 0);
                ivec3 brick = clamp(ivec3(floor((p - uFlowOrigin) * uFlowInvCell * 0.125)), ivec3(0), nb - 1);
                if (texelFetch(uFlowEmpty, brick, 0).r != 0u) {
                    vec3 bmin = uFlowOrigin + vec3(brick) * (8.0 / uFlowInvCell);
                    vec3 bmax = bmin + vec3(8.0 / uFlowInvCell);
                    float t_out = 3.402823466e+38;
                    for (int a = 0; a < 3; ++a) {
                        if (dir[a] > 0.0) t_out = min(t_out, (bmax[a] - uCamPos[a]) / dir[a]);
                        if (dir[a] < 0.0) t_out = min(t_out, (bmin[a] - uCamPos[a]) / dir[a]);
                    }
                    // The last full step whose midpoint is still in the brick.
                    float j = min(floor((t_out - t_start) * uInvStep - 0.5), float(n_full - 1u));
                    if (j > float(i) + 1.0) next = uint(j);
                }
            }

            float hit_t[4];
            int hit_k[4];
            int n_hits = 0;
            for (int k = 0; k < n_isos; ++k) {
                float f;
                if (!iso_offset(k, uCamPos, dir, tm, f)) {
                    crossed_no_data = true;
                    prev_valid[k] = false;
                    continue;
                }
                if (prev_valid[k] && (prev_f[k] < 0.0) != (f < 0.0)) {
                    hit_t[n_hits] = refine_crossing(k, uCamPos, dir, prev_t[k], prev_f[k], tm, f);
                    hit_k[n_hits] = k;
                    ++n_hits;
                }
                prev_f[k] = f;
                prev_t[k] = tm;
                prev_valid[k] = true;
            }
            for (int a = 1; a < n_hits; ++a) {
                for (int b = a; b > 0 && hit_t[b] < hit_t[b - 1]; --b) {
                    float tt = hit_t[b];
                    hit_t[b] = hit_t[b - 1];
                    hit_t[b - 1] = tt;
                    int kk = hit_k[b];
                    hit_k[b] = hit_k[b - 1];
                    hit_k[b - 1] = kk;
                }
            }
            for (int h = 0; h < n_hits && opaque_t < 0.0; ++h) {
                int b = kIsoBase + hit_k[h] * kIsoFloats;
                float opacity = P(b + 2);
                vec3 shaded = shade_iso(hit_k[h], uCamPos + dir * hit_t[h], dir, crossed_no_data);
                colour += transmittance * opacity * shaded;
                if (opacity >= 1.0) {
                    transmittance = 0.0;
                    opaque_t = hit_t[h];
                } else {
                    transmittance *= 1.0 - opacity;
                }
            }
            if (opaque_t >= 0.0 || uTransferCount == 0u) continue;

            float sigma = 0.0;
            vec3 weighted = vec3(0.0);
            bool no_data = false;
            for (int k = 0; k < int(uTransferCount); ++k) {
                int b = 36 * k;
                float v;
                if (!flow_sample_quantity(p, uint(P(b)), v)) {
                    no_data = true;
                    break;
                }
                float sk = transfer_sigma(b, v);
                sigma += sk;
                weighted += sk * transfer_colour(b, v);
            }
            if (no_data) {
                crossed_no_data = true;
                continue;
            }
            if (!(sigma > 0.0)) continue;
            float tau = exp(-sigma * dt);
            colour += transmittance * (1.0 - tau) * (weighted / sigma);
            transmittance *= tau;
            if (transmittance < 1.0 / 256.0) break;  // kFlowEarlyExitTransmittance
        }
    }
    if (transmittance == 1.0 && colour == vec3(0.0)) discard;  // nothing absorbed or emitted
    fragColor = vec4(colour, transmittance);
    float hit_depth = 2.0;
    if (opaque_t >= 0.0) {
        vec4 clip = uViewProj * vec4(uCamPos + dir * opaque_t, 1.0);
        hit_depth = clamp((clip.z / clip.w) * 0.5 + 0.5, 0.0, 1.0);
    }
    gl_FragDepth = hit_depth <= 1.0 ? hit_depth : depth;
    fragIsoDepth = hit_depth;
}
)GLSL";

// The half-scale march laid over the frame (7f): (C, T) filtered up from
// the half image, blended as C + T * behind, with an opaque iso's depth
// where the nearest half pixel has one and the frame's own depth elsewhere.
// Drawn on kBackgroundVertexSrc's one triangle.
constexpr const char* kFlowCompositeSrc = R"GLSL(
layout(binding = 4) uniform sampler2D uOpaqueDepth;
layout(binding = 6) uniform sampler2D uHalfColour;    // linear
layout(binding = 7) uniform sampler2D uHalfIsoDepth;  // nearest
uniform vec2 uViewport;

out vec4 fragColor;

void main() {
    vec2 uv = gl_FragCoord.xy / uViewport;
    vec4 ct = texture(uHalfColour, uv);
    float iso = texture(uHalfIsoDepth, uv).r;
    if (ct.a == 1.0 && ct.rgb == vec3(0.0) && iso > 1.0) discard;
    fragColor = ct;
    gl_FragDepth = iso <= 1.0 ? iso : texelFetch(uOpaqueDepth, ivec2(gl_FragCoord.xy), 0).r;
}
)GLSL";

// The surface shading the mesh and CSG programs share: the material table,
// the sun, velocity's ramp, the shadow lookup and the SR-17a blend, as
// raster_cpu shades a mesh fragment. Needs kCommonSrc before it.
constexpr const char* kSurfaceSrc = R"GLSL(
struct GpuMaterial {
    vec4 base_color;
    uint shading;
    float metallic;    // realistic-materials slice C: pbr's metallic, 0 without pbr
    float roughness;   // pbr's roughness; 0 is NO pbr (a real roughness is 0.04 or more, validate_pbr)
    uint pad2;
};

layout(std430, binding = 2) readonly buffer MaterialSet { GpuMaterial uMaterials[]; };

uniform vec3 uSunDir;
uniform vec3 uSunColor;
uniform vec3 uAmbient;
uniform float uSunIntensity;
uniform uint uMode;            // render::DrawMode: 0 shaded, 1 wireframe, 3 velocity
uniform float uVelocityScale;  // RenderOptions::velocity_scale_mps
uniform vec3 uCamPos;

// raster_cpu's velocity_ramp(): blue at rest, red at the scale and above.
vec3 velocity_ramp(float speed, float scale) {
    if (!(scale > 0.0)) return vec3(1.0, 0.0, 0.0);
    float u = clamp(speed / scale, 0.0, 1.0);
    return vec3(u, 0.0, 1.0 - u);
}

// `n` is unit. Unlit and emissive keep `base`; lambert takes the sun and
// ambient, and a shadowed point loses the sun term and keeps the ambient,
// as raster_cpu's apply_shadow() does.
// `receiver_n` is the shadow's receiver plane (sample_shadow()): a mesh's
// triangle normal, a marched surface's gradient.
vec3 shade_surface(uint shading, vec3 base, vec3 n, vec3 world, vec3 receiver_n) {
    vec3 lit;
    if (shading == 1u || shading == 2u) {
        lit = base;                       // 1 = unlit, 2 = emissive
    } else {
        // uSunDir points FROM the scene TOWARD the sun (LightingDesc's
        // convention), so N.L is dot(n, +uSunDir) -- the same term as
        // render/scene.hpp's shade_vertex_color(). Negating it lit every
        // world-loaded scene from below on this path only.
        float ndl = max(dot(n, uSunDir), 0.0);
        lit = base * (uAmbient + uSunColor * uSunIntensity * ndl * sample_shadow(world, receiver_n));
    }
    // SR-17a, per pixel along this pixel's own ray, as raster_cpu does it.
    vec3 eye_to_surface = world - uCamPos;
    return horizon_blend(lit, sky_gradient_color(eye_to_surface), length(eye_to_surface));
}

// Realistic-materials slice C: a lambert material that carries pbr is shaded PER PIXEL by shade_pixel_pbr (pbr_glsl.hpp, the twin of render/pbr_lite.hpp), as raster_cpu's mesh, ground and marched-subtree paths do:
// the shadow removes the sun's two terms only (combined - sun * (1 - lit)), then the SR-17a blend. `to_eye` is the unit direction from the surface to the eye.
vec3 shade_surface_pbr(vec3 base, float metallic, float roughness, vec3 n, vec3 world, vec3 receiver_n, vec3 to_eye) {
    vec3 combined;
    vec3 sun_part;
    shade_pixel_pbr(base, metallic, roughness, uSunDir, uSunColor, uSunIntensity, uAmbient, n, to_eye, combined, sun_part);
    vec3 lit = combined - sun_part * (1.0 - sample_shadow(world, receiver_n));
    vec3 eye_to_surface = world - uCamPos;
    return horizon_blend(lit, sky_gradient_color(eye_to_surface), length(eye_to_surface));
}
)GLSL";

// The sensor modes (N13), raster_cpu's colour_sensor_frame(): a surface's
// colour as data, in the mesh, CSG and background programs. uSensorMode is 0
// outside them, else render::DrawMode's 4 (depth) or 5 (normals). Depth is the
// world point's view z, exact to float rather than the depth buffer
// linearised, through the colour table's row uDepthMap over [uDepthNear,
// uDepthFar], clamped; a normal n is (n + 1) / 2.
constexpr const char* kSensorSrc = R"GLSL(
uniform uint uSensorMode;
uniform vec3 uSensorEye;
uniform vec3 uSensorForward;
uniform float uDepthNear;
uniform float uDepthFar;
uniform uint uDepthMap;

vec3 sensor_colour(vec3 world, vec3 n, vec3 flat_colour) {
    if (uSensorMode == 6u) return flat_colour;  // segmentation: the label's colour, as the host packed it
    if (uSensorMode == 4u) {
        float z = dot(world - uSensorEye, uSensorForward);
        return flow_colour_map(clamp((z - uDepthNear) / (uDepthFar - uDepthNear), 0.0, 1.0), uDepthMap);
    }
    return 0.5 * (normalize(n) + 1.0);
}
)GLSL";

constexpr const char* kFragmentSrc = R"GLSL(
in vec3 vNormal;
in vec3 vWorld;
flat in uint vInstance;

layout(std430, binding = 1) readonly buffer Overrides  { uint uOverride[]; };
layout(std430, binding = 4) readonly buffer Speeds { float uSpeed[]; };
layout(std430, binding = 5) readonly buffer FlowWalls { uint uFlowWall[]; };  // DrawItem::flow_wall as 0, or its flow_gain's float bits
layout(std430, binding = 8) readonly buffer Segments { uint uSegment[]; };    // segmentation's colour, RGBA8
layout(std430, binding = 12) readonly buffer PlanarFlags { uint uPlanar[]; };  // DrawItem::planar_textured, 1 or 0 (SP-4)
// O168: a material's procedural pattern, one record a material (kind 0: none). pattern_albedo() is pattern_glsl.hpp's, which tests/test_gpu_pattern_glsl.cpp holds to the CPU module.
layout(std430, binding = 13) readonly buffer PatternSet { PatternParams uPatterns[]; };
uniform vec3 uPatternStepX;  // what a ray of planar depth 1 changes by one pixel right (surface_pattern.hpp's pattern_footprint)
uniform vec3 uPatternStepY;  // ... and by one pixel down

// SP-4: the scene's planar texture, RGBA8 on unit 9, read by texelFetch with the CPU's own convention (render/planar_texture.hpp's sample_planar_texture): texel centres half a texel in from
// the extent's edges, a bilinear blend of the four around the point, each index clamped. No GL filter and no sRGB decode, so the two renderers cannot disagree on the sampler.
layout(binding = 9) uniform sampler2D uPlanarTex;
uniform uint uPlanarOn;       // a texture was uploaded and this is the shaded mode
uniform vec4 uPlanarExtent;   // x_min, x_max, z_min, z_max

vec3 planar_albedo(vec3 world) {
    ivec2 size = textureSize(uPlanarTex, 0);
    float u = (world.x - uPlanarExtent.x) / (uPlanarExtent.y - uPlanarExtent.x) * float(size.x) - 0.5;
    float v = (world.z - uPlanarExtent.z) / (uPlanarExtent.w - uPlanarExtent.z) * float(size.y) - 0.5;
    float fu = floor(u);
    float fv = floor(v);
    float tx = u - fu;
    float ty = v - fv;
    ivec2 hi = size - ivec2(1);
    ivec2 i0 = ivec2(clamp(fu, -1.0, float(size.x)), clamp(fv, -1.0, float(size.y)));
    ivec2 a = clamp(i0, ivec2(0), hi);
    ivec2 b = clamp(i0 + ivec2(1), ivec2(0), hi);
    vec3 c00 = texelFetch(uPlanarTex, ivec2(a.x, a.y), 0).rgb;
    vec3 c10 = texelFetch(uPlanarTex, ivec2(b.x, a.y), 0).rgb;
    vec3 c01 = texelFetch(uPlanarTex, ivec2(a.x, b.y), 0).rgb;
    vec3 c11 = texelFetch(uPlanarTex, ivec2(b.x, b.y), 0).rgb;
    return mix(mix(c00, c10, tx), mix(c01, c11, tx), ty);
}

uniform uint uSubmeshMaterial;
uniform uint uNoMaterial;
uniform uint uSeeThrough;  // 1 in the see-through pass (RND-11): the shaded colour with the material's alpha

out vec4 fragColor;

void main() {
    if (uSensorMode != 0u) {  // geometry as data: no material, light or flow colouring
        fragColor = vec4(sensor_colour(vWorld, vNormal, unpackUnorm4x8(uSegment[vInstance]).rgb), 1.0);
        return;
    }
    // DrawItem::material_override wins when set, else the submesh's own
    // material -- the same precedence raster_cpu applies, stated once here.
    uint mi = uOverride[vInstance];
    if (mi == uNoMaterial) { mi = uSubmeshMaterial; }
    GpuMaterial m = uMaterials[mi];

    vec3 base = m.base_color.rgb;
    uint wall = uFlowWall[vInstance];
    // Wireframe edges take the unlit material colour, as raster_cpu draws them.
    if (uMode == 1u) {
        fragColor = vec4(flow_colour_surface(vWorld, vec3(0.0), wall, base), 1.0);
        return;
    }
    // Velocity swaps the colour and keeps the material's shading, as raster_cpu does.
    if (uMode == 3u) { base = velocity_ramp(uSpeed[vInstance], uVelocityScale); }
    // SP-4: an item that asks for the planar texture is lit with the albedo at this pixel's world point as its colour: the CPU's white material times the albedo, because
    // shade_surface is linear in `base` and applies the haze after. Shaded mode, opaque pass only, as raster_cpu.
    bool planar_applied = false;
    if (uPlanarOn != 0u && uPlanar[vInstance] != 0u && uSeeThrough == 0u) { base = planar_albedo(vWorld); planar_applied = true; }
    // O168: a lambert material that carries a pattern (and no planar texture: that wins) is lit as a white material and takes its albedo from the pattern at this pixel's
    // world point, filtered over the pixel's footprint on the triangle's own plane (the geometric normal from the world position's derivatives, taken in uniform flow; the depth is 1 / gl_FragCoord.w).
    // Shaded mode, opaque pass only, as raster_cpu.
    vec3 pattern_normal = cross(dFdx(vWorld), dFdy(vWorld));
    if (uMode == 0u && uSeeThrough == 0u && !planar_applied && m.shading == 0u) {
        PatternParams pattern = uPatterns[mi];
        if (pattern.kind != 0u) {
            float pattern_depth = 1.0 / gl_FragCoord.w;
            base = pattern_albedo(pattern, vWorld, pattern_footprint(pattern_depth, (vWorld - uCamPos) / pattern_depth, uPatternStepX, uPatternStepY, pattern_normal));
        }
    }
    vec3 face = flow_face_normal(vWorld);  // in uniform control flow, as it asks
    vec3 shaded;
    if (uMode == 0u && !planar_applied && m.shading == 0u && m.roughness > 0.0) {
        // slice C: the albedo is the pattern's at this pixel when the material has one (above), else the material's colour; the eye is this pixel's own
        shaded = shade_surface_pbr(base, m.metallic, m.roughness, normalize(vNormal), vWorld, face, normalize(uCamPos - vWorld));
    } else {
        shaded = shade_surface(m.shading, base, normalize(vNormal), vWorld, face);
    }
    if (uSeeThrough != 0u) {  // blended over the frame, no flow colouring (raster_cpu's see-through pass)
        fragColor = vec4(shaded, clamp(m.base_color.a, 0.0, 1.0));
        return;
    }
    fragColor = vec4(flow_colour_surface(vWorld, face, wall, shaded), 1.0);
}
)GLSL";

// One triangle that covers the viewport, from gl_VertexID; no vertex buffer.
constexpr const char* kBackgroundVertexSrc = R"GLSL(
void main() {
    vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2)) * 2.0 - 1.0;
    gl_Position = vec4(p, 0.0, 1.0);
}
)GLSL";

// The background: a port of raster_cpu's draw_sky_and_ground_background(),
// by way of shaders/kernels/raster_background.slang. Sky in every mode; the
// analytic ground, grid and horizon term in shaded mode only (SR-17, SR-22).
// fp32, so it agrees with the fp64 CPU to a band, not to the bit.
constexpr const char* kBackgroundFragmentSrc = R"GLSL(
// 80 bytes. The colour is shaded once per plane on the host: `color` is
// shade_vertex_color()'s combined term and `sun` its sun term, which a
// shadowed pixel loses.
struct GroundPlaneGpu {
    vec3 normal;
    float offset;    // dot(p, normal) <= offset is solid
    vec3 color;
    uint is_front;   // the camera is above the plane, decided on the host in double
    vec3 grid_u;     // ground_plane_basis()
    uint pattern_slot;  // the material's index in the pattern set when the ground takes a pattern, else 0xFFFFFFFF
    vec3 grid_v;
    float metallic;   // slice C: a pbr ground's metallic
    vec3 sun;
    float roughness;  // a pbr ground's roughness; 0 is no pbr. `color` is then the material's own colour (the shader lights it), `sun` unused
};
layout(std430, binding = 3) readonly buffer GroundPlanes { GroundPlaneGpu uPlanes[]; };
// O168 on the ground: the same per-material pattern set the mesh pass reads (binding 13).
layout(std430, binding = 13) readonly buffer PatternSet { PatternParams uPatterns[]; };

uniform vec3 uCamPos;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uForward;
uniform float uInvTanHalfFov;
uniform float uAspect;
uniform vec2 uViewport;
uniform uint uPlaneCount;  // 0 outside shaded mode (SR-22) and the sensor modes
uniform vec3 uSunDir;      // slice C: the sun and the ambient, for a pbr ground's per-pixel shading
uniform vec3 uSunColor;
uniform vec3 uAmbient;
uniform float uSunIntensity;
uniform mat4 uSensorViewProj;  // the sensor modes: the ground's depth
uniform uint uGridEnabled;
uniform vec3 uGridColor;
uniform float uGridSpacing;
uniform float uGridHalfWidth;
uniform float uGridWidthGrowth;
uniform float uGridFadeDistance;

out vec4 fragColor;

float distance_to_nearest_line(float c, float spacing) {
    float k = floor(c / spacing + 0.5);
    return abs(c - k * spacing);
}

// render/scene.hpp's ground_grid_tent_area(), ground_grid_axis_coverage() and ground_grid_coverage(), with the basis
// precomputed: one family of lines box-filtered over the pixel's footprint (the tent's exact area function), fading
// into the mean once the lines are denser than a pixel, then the two families, then the rational fade.
float ground_grid_tent_area(float x, float hw) {
    if (x <= -hw) return 0.0;
    if (x >= hw) return hw;
    if (x <= 0.0) return (x + hw) * (x + hw) / (2.0 * hw);
    return hw - (hw - x) * (hw - x) / (2.0 * hw);
}

float ground_grid_axis_coverage(float c, float spacing, float hw, float fw) {
    if (!(fw < 1.0e9)) fw = 1.0e9;
    float k_line = floor(c / spacing + 0.5);
    float s = c - k_line * spacing;
    float line;
    if (fw < 1.0e-5) {
        float d = abs(s);
        line = d < hw ? 1.0 - d / hw : 0.0;
    } else {
        line = (ground_grid_tent_area(s + 0.5 * fw, hw) - ground_grid_tent_area(s - 0.5 * fw, hw)) / fw;
    }
    float half_spacing = 0.5 * spacing;
    float k = (fw - half_spacing) / half_spacing;
    k = k < 0.0 ? 0.0 : (k > 1.0 ? 1.0 : k);
    float mean = hw / spacing < 1.0 ? hw / spacing : 1.0;
    return line + (mean - line) * k;
}

float ground_grid_coverage(vec3 hit, vec3 n, vec3 u, vec3 v, vec3 ray, vec3 step_x, vec3 step_y, float t, float view_distance) {
    float hw = uGridHalfWidth * (1.0 + view_distance * uGridWidthGrowth);
    float denom = dot(n, ray);
    float kx = dot(n, step_x) / denom;
    float ky = dot(n, step_y) / denom;
    vec3 dx = (step_x - ray * kx) * t;
    vec3 dy = (step_y - ray * ky) * t;
    float fu = abs(dot(u, dx)) + abs(dot(u, dy));
    float fv = abs(dot(v, dx)) + abs(dot(v, dy));
    float cov_u = ground_grid_axis_coverage(dot(hit, u), uGridSpacing, hw, fu);
    float cov_v = ground_grid_axis_coverage(dot(hit, v), uGridSpacing, hw, fv);
    float edge = cov_u + cov_v - cov_u * cov_v;
    if (edge == 0.0) return 0.0;
    float r = view_distance / uGridFadeDistance;
    return edge * (1.0 / (1.0 + r * r));
}

void main() {
    // gl_FragCoord is the pixel centre with y up. For the CPU's row y, top
    // first, its y_ndc = 1 - 2 (y + 0.5) / h is this same value.
    float x_ndc = 2.0 * gl_FragCoord.x / uViewport.x - 1.0;
    float y_ndc = 2.0 * gl_FragCoord.y / uViewport.y - 1.0;
    vec3 ray = uForward + uRight * (x_ndc * uAspect / uInvTanHalfFov) + uUp * (y_ndc / uInvTanHalfFov);
    vec3 sky = sky_gradient_color(ray);

    float best_t = -1.0;
    uint best = 0u;
    for (uint i = 0u; i < uPlaneCount; ++i) {
        if (uPlanes[i].is_front == 0u) continue;  // camera at or below this plane
        float denom = dot(uPlanes[i].normal, ray);
        if (denom >= 0.0) continue;               // moving away from its front
        float t = (uPlanes[i].offset - dot(uPlanes[i].normal, uCamPos)) / denom;
        if (t > 0.0 && (best_t < 0.0 || t < best_t)) {
            best_t = t;
            best = i;
        }
    }

    // The sensor modes: the ground as data, at its own depth, so a nearer
    // surface wins over it as on the CPU; black, at the far plane, elsewhere.
    if (uSensorMode != 0u) {
        if (best_t > 0.0) {
            vec3 hit = uCamPos + ray * best_t;
            vec4 clip = uSensorViewProj * vec4(hit, 1.0);
            gl_FragDepth = min((clip.z / clip.w) * 0.5 + 0.5, 1.0);
            fragColor = vec4(sensor_colour(hit, uPlanes[best].normal, uPlanes[best].color), 1.0);
        } else {
            gl_FragDepth = 1.0;
            fragColor = vec4(0.0, 0.0, 0.0, 1.0);
        }
        return;
    }
    gl_FragDepth = 1.0;  // written on every path, as GLSL asks; the pass masks it off outside the sensor modes

    vec3 color = sky;
    if (best_t > 0.0) {
        vec3 hit = uCamPos + ray * best_t;
        float view_distance = sqrt(dot(ray, ray)) * best_t;
        // Shaded, then shadowed, then gridded, then blended: raster_cpu's order.
        float lit = sample_shadow(hit, uPlanes[best].normal);
        color = uPlanes[best].color - uPlanes[best].sun * (1.0 - lit);
        // What the ray changes by one pixel (right, down): the same terms the ray itself is built from.
        vec3 step_x = uRight * (2.0 * uAspect / (uInvTanHalfFov * uViewport.x));
        vec3 step_y = uUp * (-2.0 / (uInvTanHalfFov * uViewport.y));
        if (uPlanes[best].roughness > 0.0) {
            // Slice C, a pbr ground, as raster_cpu's: shade_pixel_pbr at this pixel's own hit and eye ray, the albedo the pattern's at the hit (the same footprint) or the material's colour, and the shadow
            // taking the sun's two terms only. This replaces the colour above; the grid and the haze below act on it as on any ground colour.
            vec3 base = uPlanes[best].color;
            if (uPlanes[best].pattern_slot != 0xFFFFFFFFu) {
                base = pattern_albedo(uPatterns[uPlanes[best].pattern_slot], hit, pattern_footprint(best_t, ray, step_x, step_y, uPlanes[best].normal));
            }
            vec3 combined;
            vec3 sun_part;
            shade_pixel_pbr(base, uPlanes[best].metallic, uPlanes[best].roughness, uSunDir, uSunColor, uSunIntensity, uAmbient, uPlanes[best].normal, -ray / sqrt(dot(ray, ray)), combined, sun_part);
            color = combined - sun_part * (1.0 - lit);
        } else if (uPlanes[best].pattern_slot != 0xFFFFFFFFu) {
            // a patterned ground was lit as a white material on the host: the albedo at the hit, after the shadow, as raster_cpu does
            color *= pattern_albedo(uPatterns[uPlanes[best].pattern_slot], hit, pattern_footprint(best_t, ray, step_x, step_y, uPlanes[best].normal));
        }
        if (uGridEnabled != 0u) {
            float cov = ground_grid_coverage(hit, uPlanes[best].normal, uPlanes[best].grid_u, uPlanes[best].grid_v, ray, step_x, step_y, best_t, view_distance);
            color = color + (uGridColor - color) * cov;
        }
        color = horizon_blend(color, sky, view_distance);
    }
    fragColor = vec4(color, 1.0);
}
)GLSL";

// Field layers (render/field_layer.hpp): one instance per cell, six vertices
// per cell, no vertex buffer. Corners use field_cell_corner()'s expression,
// so neighbouring cells meet without cracks, as on the CPU.
constexpr const char* kFieldVertexSrc = R"GLSL(
layout(std430, binding = 5) readonly buffer FieldColours { vec4 uCellColour[]; };

uniform mat4 uViewProj;
uniform vec3 uCenter;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec2 uSize;      // width and height, metres
uniform uvec2 uCells;    // cells_u, cells_v
uniform uint uCellBase;  // this layer's first entry in uCellColour

flat out vec3 vColour;

const uvec2 kCorner[6] = uvec2[6](uvec2(0u, 0u), uvec2(1u, 0u), uvec2(1u, 1u),
                                  uvec2(0u, 0u), uvec2(1u, 1u), uvec2(0u, 1u));

void main() {
    uint cell = uint(gl_InstanceID);
    uvec2 ij = uvec2(cell % uCells.x, cell / uCells.x) + kCorner[gl_VertexID];
    float u = float(ij.x) / float(uCells.x) - 0.5;
    float v = float(ij.y) / float(uCells.y) - 0.5;
    vec3 p = uCenter + uRight * (u * uSize.x) + uUp * (v * uSize.y);
    vColour = uCellColour[uCellBase + cell].rgb;
    gl_Position = uViewProj * vec4(p, 1.0);
}
)GLSL";

// Data, not appearance: the bin colour as it is, with no light or atmosphere.
constexpr const char* kFieldFragmentSrc = R"GLSL(
flat in vec3 vColour;
out vec4 fragColor;

void main() {
    fragColor = vec4(vColour, 1.0);
}
)GLSL";

// Overlays (render::overlay_geometry(), the CPU's own lists): flat, unlit,
// depth-tested. Each vertex moves along its view ray to the depth whose
// inverse is 1/d + uDepthBias, which is raster_cpu's overlay bias with the
// screen position unchanged. glPolygonOffset would not reach GL_LINES.
constexpr const char* kOverlayVertexSrc = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aColour;

uniform mat4 uView;  // world to camera
uniform mat4 uProj;
uniform float uDepthBias;

out vec3 vColour;

void main() {
    vec4 pc = uView * vec4(aPos, 1.0);
    float d = -pc.z;
    if (d > 0.0) {
        pc.xyz *= 1.0 / (1.0 + uDepthBias * d);  // d' = 1 / (1/d + bias)
    }
    vColour = aColour;
    gl_Position = uProj * pc;
}
)GLSL";

constexpr const char* kOverlayFragmentSrc = R"GLSL(
in vec3 vColour;
out vec4 fragColor;

void main() {
    fragColor = vec4(vColour, 1.0);
}
)GLSL";

// D182 S3: the sprites, each rasterised on the host into a tile of its own (render/raster_cpu.hpp's rasterize_sprite_tiles: a premultiplied R, G, B, A
// rectangle clipped to the frame), drawn here as one quad a tile, one instance a tile, from two SSBOs: the tiles (five uints each: x, y, w, h, and the pixel
// index of the tile's first pixel) and the pixels (one uint each, R in the low byte). The tile's rows run top first; the frame's y is up. Blended over the
// frame with (ONE, ONE_MINUS_SRC_ALPHA), in submission order.
constexpr const char* kSpriteVertexSrc = R"GLSL(
layout(std430, binding = 10) readonly buffer SpriteTiles { uint uTile[]; };
uniform vec2 uViewport;
flat out uint vTile;

void main() {
    const uint t = uint(gl_InstanceID) * 5u;
    const vec2 origin = vec2(float(uTile[t]), float(uTile[t + 1u]));
    const vec2 size = vec2(float(uTile[t + 2u]), float(uTile[t + 3u]));
    const vec2 corner = vec2(float((gl_VertexID == 1) || (gl_VertexID == 4) || (gl_VertexID == 5)),
                             float((gl_VertexID == 2) || (gl_VertexID == 3) || (gl_VertexID == 5)));
    const vec2 p = origin + corner * size;  // frame px, y down
    gl_Position = vec4(2.0 * p.x / uViewport.x - 1.0, 1.0 - 2.0 * p.y / uViewport.y, 0.0, 1.0);
    vTile = uint(gl_InstanceID);
}
)GLSL";

constexpr const char* kSpriteFragmentSrc = R"GLSL(
layout(std430, binding = 10) readonly buffer SpriteTiles { uint uTile[]; };
layout(std430, binding = 11) readonly buffer SpritePixels { uint uPixel[]; };
uniform vec2 uViewport;
flat in uint vTile;
out vec4 fragColor;

void main() {
    const uint t = vTile * 5u;
    const int x = int(gl_FragCoord.x) - int(uTile[t]);
    const int y = (int(uViewport.y) - 1 - int(gl_FragCoord.y)) - int(uTile[t + 1u]);
    fragColor = unpackUnorm4x8(uPixel[uTile[t + 4u] + uint(y) * uTile[t + 2u] + uint(x)]);
}
)GLSL";

// STYLED STREAMLINES (render/flow_lines.hpp's FlowLineStyle): each segment is a quad of six vertices, one
// instance a segment from an SSBO (a and b in world, then the mean colour), grown in pixels by the capsule's
// half width, the glow and a pixel, so the fragment shader can take the exact distance to the segment. The
// segment is clipped to the near and far planes in camera space, as raster_cpu's clipSegmentToHalfSpace() does.
// The segment's width is its colour's w: the polyline's own, else the scene's (times RenderOptions::ui_scale, on the host).
// D182 S1: a segment is four vec4s, the fourth the colour at the b end (the gradient) and the segment's flags as bits in its w:
// 1 gradient, 2 flat cap at the a end, 4 flat cap at the b end, 8 hard edge (aa off), 16 no depth test, 32 no glow. A flat end stops
// square at its point and grows by one pixel only (the pixel of anti-aliasing). The host has already dropped the polylines whose
// slot mask misses this render's slot. uPass 2 draws the no-depth-test segments (the host turns the depth test off), passes 0 and 1
// the rest.
// The fragment computes raster_cpu's draw_styled_flow_lines() per pixel: the distance from the pixel's centre
// to the segment, the coverage and the glow, and the depth at the nearest point of the segment (window depth is
// affine in 1/d, so it is linear in screen space, as the CPU's inverse depth is). Two passes: uPass 0 draws the
// pixels under half coverage and writes no depth (the host turns the depth mask off), uPass 1 those with half
// or more, which write it.
constexpr const char* kFlowLineVertexSrc = R"GLSL(
struct FlowSeg { vec4 a; vec4 b; vec4 colour; vec4 colour_b; };
layout(std430, binding = 9) readonly buffer FlowSegs { FlowSeg uSeg[]; };

uniform mat4 uView;  // world to camera
uniform mat4 uProj;
uniform vec2 uViewport;
uniform float uGlow;  // pixels
uniform float uNear;
uniform float uFar;
uniform uint uPass;

flat out vec2 fA;     // the ends in window pixels, y up, as gl_FragCoord
flat out vec2 fB;
flat out vec3 fColour;
flat out vec3 fColourB;
flat out uint fFlags;
flat out float fGlow; // this segment's glow, pixels (0 for a hard edge or a flat cap)
flat out vec2 fZ;     // window depth at the ends
flat out vec2 fAlpha; // the alpha at the ends (1, 1 for a polyline with none)
flat out float fHalf; // half the segment's width, pixels

// Clips the camera-space segment to the depths [uNear, uFar] (d = -z), in place; false if none of it is inside.
bool clip_depth(inout vec3 a, inout vec3 b) {
    float da = -a.z, db = -b.z;
    if (da < uNear && db < uNear) return false;
    if (da > uFar && db > uFar) return false;
    vec3 a0 = a, b0 = b;
    if (da < uNear) a = a0 + (b0 - a0) * ((uNear - da) / (db - da));
    else if (da > uFar) a = a0 + (b0 - a0) * ((uFar - da) / (db - da));
    if (db < uNear) b = b0 + (a0 - b0) * ((uNear - db) / (da - db));
    else if (db > uFar) b = b0 + (a0 - b0) * ((uFar - db) / (da - db));
    return true;
}

void main() {
    FlowSeg s = uSeg[gl_InstanceID];
    uint flags = floatBitsToUint(s.colour_b.w);
    if (((flags & 16u) != 0u) != (uPass == 2u)) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // a no-depth-test segment draws in pass 2 only, the rest in 0 and 1
        return;
    }
    vec3 a = (uView * vec4(s.a.xyz, 1.0)).xyz;
    vec3 b = (uView * vec4(s.b.xyz, 1.0)).xyz;
    if (!clip_depth(a, b)) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // all six vertices there: nothing is drawn
        return;
    }
    vec4 ca = uProj * vec4(a, 1.0);
    vec4 cb = uProj * vec4(b, 1.0);
    vec2 sa = (ca.xy / ca.w * 0.5 + 0.5) * uViewport;
    vec2 sb = (cb.xy / cb.w * 0.5 + 0.5) * uViewport;
    vec2 dir = sb - sa;
    float len = length(dir);
    if ((flags & 6u) != 0u && !(len > 1.0e-6)) {
        gl_Position = vec4(2.0, 2.0, 2.0, 1.0);  // a flat end of no length has no direction to be square to
        return;
    }
    dir = len > 1.0e-6 ? dir / len : vec2(1.0, 0.0);
    vec2 n = vec2(-dir.y, dir.x);
    // Two triangles over the corners 0 (a, -n), 1 (a, +n), 2 (b, -n), 3 (b, +n).
    int corner;
    switch (gl_VertexID % 6) {
        case 0: corner = 0; break;
        case 1: corner = 1; break;
        case 2: corner = 2; break;
        case 3: corner = 2; break;
        case 4: corner = 1; break;
        default: corner = 3; break;
    }
    float end = float(corner >> 1);
    float side = (corner & 1) == 1 ? 1.0 : -1.0;
    float half_width = 0.5 * s.colour.w;
    float glow = (flags & 32u) != 0u ? 0.0 : uGlow;
    float pad = half_width + glow + 1.0;
    bool flat_end = (end > 0.5 ? (flags & 4u) : (flags & 2u)) != 0u;
    float along = flat_end ? 1.0 : pad;
    vec2 p = mix(sa, sb, end) + dir * ((end > 0.5 ? 1.0 : -1.0) * along) + n * (side * pad);
    vec4 cc = mix(ca, cb, end);
    gl_Position = vec4((p / uViewport * 2.0 - 1.0) * cc.w, cc.z, cc.w);
    fA = sa;
    fB = sb;
    fColour = s.colour.rgb;
    fColourB = s.colour_b.rgb;
    fFlags = flags;
    fGlow = glow;
    fZ = vec2(ca.z / ca.w, cb.z / cb.w) * 0.5 + 0.5;
    fAlpha = vec2(s.a.w, s.b.w);
    fHalf = half_width;
}
)GLSL";

constexpr const char* kFlowLineFragmentSrc = R"GLSL(
flat in vec2 fA;
flat in vec2 fB;
flat in vec3 fColour;
flat in vec3 fColourB;
flat in uint fFlags;
flat in float fGlow;
flat in vec2 fZ;
flat in vec2 fAlpha;
flat in float fHalf;

uniform float uStrength;  // the halo's alpha at the edge
uniform uint uPass;       // 0: coverage under one half, no depth write; 1: one half or more; 2: the no-depth-test segments, everything
uniform uint uAdditive;   // 1: light: one pass, everything, added (the host blends src alpha, one) and no depth write

out vec4 fragColor;

void main() {
    vec2 p = gl_FragCoord.xy;
    vec2 ab = fB - fA;
    float l2 = dot(ab, ab);
    float tu = l2 > 1.0e-12 ? dot(p - fA, ab) / l2 : 0.0;
    float t = clamp(tu, 0.0, 1.0);
    float td = t;  // where the distance is measured from: a flat end is a line, not a point
    float end_cov = 1.0;
    float len = sqrt(l2);
    if ((fFlags & 2u) != 0u) {
        if (tu < 0.0) td = tu;
        end_cov = min(end_cov, clamp(0.5 + tu * len, 0.0, 1.0));
    }
    if ((fFlags & 4u) != 0u) {
        if (tu > 1.0) td = tu;
        end_cov = min(end_cov, clamp(0.5 + (1.0 - tu) * len, 0.0, 1.0));
    }
    vec2 d = p - (fA + ab * td);
    float dist = sqrt(dot(d, d));
    float cov = clamp(fHalf + 0.5 - dist, 0.0, 1.0) * end_cov;
    if ((fFlags & 8u) != 0u) cov = cov >= 0.5 ? 1.0 : 0.0;
    float g = 0.0;
    if (fGlow > 0.0) {
        float u = clamp(1.0 - max(dist - fHalf, 0.0) / fGlow, 0.0, 1.0);
        g = uStrength * u * u;
    }
    // The alpha along the segment: equal ends are exactly that value (mix of equal ends is not always exact in float).
    float ta = (fAlpha.x == fAlpha.y) ? fAlpha.x : mix(fAlpha.x, fAlpha.y, t);
    float alpha = (cov + (1.0 - cov) * g) * ta;
    bool core = cov * ta >= 0.5;
    if (alpha <= 0.0) discard;
    if (uAdditive != 0u) {
        if (uPass == 1u) discard;
    } else if (uPass < 2u && core != (uPass == 1u)) discard;
    gl_FragDepth = mix(fZ.x, fZ.y, t);
    vec3 colour = (fFlags & 1u) != 0u ? mix(fColour, fColourB, t) : fColour;
    fragColor = vec4(colour, alpha);
}
)GLSL";

// Dynamic shadow casters, drawn from the sun into this frame's copy of the
// static map (render/shadow.cpp's rasterize_shadow_casters()). Each fragment
// writes its light-clip z, and GL_MAX blending keeps the larger: the CPU's
// "closer to the sun wins". Nothing is culled, and depth clamp stands in for
// the CPU's rasterizer, which clips nothing in z.
constexpr const char* kCasterVertexSrc = R"GLSL(
layout(location = 0) in vec3 aPos;
layout(std430, binding = 0) readonly buffer Transforms { mat4 uModel[]; };

uniform uint uInstanceBase;
uniform mat4 uLightViewProj;

out float vLightZ;

void main() {
    vec4 p = uLightViewProj * (uModel[uInstanceBase + uint(gl_InstanceID)] * vec4(aPos, 1.0));
    vLightZ = p.z;
    gl_Position = p;
}
)GLSL";

constexpr const char* kCasterFragmentSrc = R"GLSL(
in float vLightZ;
out vec4 fragColor;

void main() {
    fragColor = vec4(vLightZ, 0.0, 0.0, 1.0);
}
)GLSL";

// CSG subtrees, ray-marched (RS3, replacement signed 2026-10-05;
// rendering/plans/2026-10-04-b2-raymarched-csg-plan.md, step 3). Each
// subtree draws its box's back faces as a proxy: one fragment for every
// pixel the box covers, whether the camera is outside it or in. The
// fragment shader marches the subtree from the box entry, as raster_cpu's
// draw_csg_subtrees() does, and writes its own depth.
constexpr const char* kCsgVertexSrc = R"GLSL(
uniform mat4 uViewProj;
uniform vec3 uBoxMin;
uniform vec3 uBoxMax;

// The box's 12 triangles, wound counter-clockwise seen from outside. A
// corner's bits are x, y, z: 0 for the min side, 1 for the max.
const int kBoxCorner[36] = int[36](0, 4, 6, 0, 6, 2,  1, 3, 7, 1, 7, 5,  0, 1, 5, 0, 5, 4,
                                   2, 6, 7, 2, 7, 3,  0, 2, 3, 0, 3, 1,  4, 5, 7, 4, 7, 6);

void main() {
    int c = kBoxCorner[gl_VertexID];
    vec3 f = vec3(float(c & 1), float((c >> 1) & 1), float((c >> 2) & 1));
    gl_Position = uViewProj * vec4(mix(uBoxMin, uBoxMax, f), 1.0);
}
)GLSL";

// A hand port of world/sdf.cpp's eval() and sample() gradient (Q3, the
// lead's call of 2026-10-05), the same expressions in the same order.
// Banded against the CPU, not bit-exact (RND-3). The program is the
// subtree's own (csg_subtree_program()); its nodes and transforms sit in
// two buffers shared by every subtree, from uNodeBase and uTransformBase.
constexpr const char* kSdfSrc = R"GLSL(
// world/sdf.hpp's SdfNode and SdfTransform, byte for byte.
struct GpuSdfNode {
    uint kind;
    uint op;
    uint transform;
    uint pad;
    vec4 params;
};
struct GpuSdfTransform {
    mat4 world_to_local;
    float scale;
    float pad0;
    float pad1;
    float pad2;
};
layout(std430, binding = 6) readonly buffer SdfNodes { GpuSdfNode uNodes[]; };
layout(std430, binding = 7) readonly buffer SdfTransforms { GpuSdfTransform uTransforms[]; };

uniform uint uNodeBase;
uniform uint uNodeCount;
uniform uint uTransformBase;
uniform float uGradientStep;  // world/sdf.hpp's kSdfGradientStep

const int kMaxSdfDepth = 32;  // world/sdf.hpp's; gl_renderer.cpp asserts they agree
const float kSdfEmptyDistance = 3.402823466e+38;

float sgn(float x) { return x < 0.0 ? -1.0 : 1.0; }

float primitive_distance(uint kind, vec4 prm, vec3 p) {
    switch (kind) {
        case 0u:  // plane
            return dot(p, prm.xyz) - prm.w;
        case 1u:  // sphere
            return length(p) - prm.x;
        case 2u: {  // box
            vec3 q = abs(p) - prm.xyz;
            return length(max(q, 0.0)) + min(max(q.x, max(q.y, q.z)), 0.0);
        }
        case 3u: {  // cylinder
            vec2 d = vec2(length(p.xz) - prm.x, abs(p.y) - prm.y);
            return min(max(d.x, d.y), 0.0) + length(max(d, 0.0));
        }
        case 4u: {  // capsule
            vec3 q = p;
            q.y -= clamp(q.y, -prm.y, prm.y);
            return length(q) - prm.x;
        }
        case 5u: {  // torus
            vec2 q = vec2(length(p.xz) - prm.x, p.y);
            return length(q) - prm.y;
        }
        case 6u: {  // heightfield. The driver's sin, where the CPU has sin32, which also reads
                   // flat beyond |f x| >= 2^24; this one does not. Banded, not bit-exact (RND-3).
            float h = prm.w + prm.x * sin(prm.y * p.x) * sin(prm.z * p.z);
            float slope = abs(prm.x) * max(abs(prm.y), abs(prm.z));
            return (p.y - h) / sqrt(1.0 + slope * slope);
        }
    }
    return kSdfEmptyDistance;
}

vec3 central_difference(uint kind, vec4 prm, vec3 p) {
    float h = uGradientStep;
    float inv_2h = 0.5 / h;
    float dx = primitive_distance(kind, prm, vec3(p.x + h, p.y, p.z)) - primitive_distance(kind, prm, vec3(p.x - h, p.y, p.z));
    float dy = primitive_distance(kind, prm, vec3(p.x, p.y + h, p.z)) - primitive_distance(kind, prm, vec3(p.x, p.y - h, p.z));
    float dz = primitive_distance(kind, prm, vec3(p.x, p.y, p.z + h)) - primitive_distance(kind, prm, vec3(p.x, p.y, p.z - h));
    return vec3(dx * inv_2h, dy * inv_2h, dz * inv_2h);
}

vec3 primitive_gradient(uint kind, vec4 prm, vec3 p) {
    switch (kind) {
        case 0u:
            return prm.xyz;
        case 1u: {
            float len = length(p);
            return len > 0.0 ? p / len : vec3(0.0);
        }
        case 2u: {
            vec3 q = abs(p) - prm.xyz;
            float qmax = max(q.x, max(q.y, q.z));
            if (qmax > 0.0) {
                vec3 e = max(q, 0.0);
                float len = length(e);
                if (len <= 0.0) return vec3(0.0);
                return vec3(sgn(p.x), sgn(p.y), sgn(p.z)) * (e / len);
            }
            if (q.x >= q.y && q.x >= q.z) return vec3(sgn(p.x), 0.0, 0.0);
            if (q.y >= q.z) return vec3(0.0, sgn(p.y), 0.0);
            return vec3(0.0, 0.0, sgn(p.z));
        }
    }
    return central_difference(kind, prm, p);  // cylinder, capsule, torus, heightfield
}

float smooth_union_weight(float k, float a, float b) {
    return clamp(0.5 + 0.5 * (b - a) / k, 0.0, 1.0);
}

float combine_distance(uint op, vec4 prm, float a, float b) {
    switch (op) {
        case 1u: return a <= b ? a : b;    // union
        case 2u: return a >= b ? a : b;    // intersect
        case 3u: return a >= -b ? a : -b;  // subtract: a minus b
        case 4u: {                         // smooth_union
            float k = prm.x;
            if (!(k > 0.0)) return a <= b ? a : b;
            float h = smooth_union_weight(k, a, b);
            return (b + (a - b) * h) - k * h * (1.0 - h);
        }
    }
    return a;
}

vec3 combine_gradient(uint op, vec4 prm, float a, float b, vec3 ga, vec3 gb) {
    switch (op) {
        case 1u: return a <= b ? ga : gb;
        case 2u: return a >= b ? ga : gb;
        case 3u: return a >= -b ? ga : -gb;
        case 4u: {
            float k = prm.x;
            if (!(k > 0.0)) return a <= b ? ga : gb;
            float h = smooth_union_weight(k, a, b);
            return gb + (ga - gb) * h;
        }
    }
    return ga;
}

float sdf_eval(vec3 p) {
    float stack[kMaxSdfDepth];
    int sp = 0;
    for (uint i = 0u; i < uNodeCount; ++i) {
        GpuSdfNode node = uNodes[uNodeBase + i];
        if (node.op == 0u) {
            GpuSdfTransform t = uTransforms[uTransformBase + node.transform];
            vec3 local = (t.world_to_local * vec4(p, 1.0)).xyz;
            stack[sp++] = primitive_distance(node.kind, node.params, local) * t.scale;
        } else {
            float b = stack[--sp];
            float a = stack[--sp];
            stack[sp++] = combine_distance(node.op, node.params, a, b);
        }
    }
    return sp == 1 ? stack[0] : kSdfEmptyDistance;
}

// sample()'s gradient: distances and gradients on one stack.
vec3 sdf_gradient(vec3 p) {
    float dist[kMaxSdfDepth];
    vec3 grad[kMaxSdfDepth];
    int sp = 0;
    for (uint i = 0u; i < uNodeCount; ++i) {
        GpuSdfNode node = uNodes[uNodeBase + i];
        if (node.op == 0u) {
            GpuSdfTransform t = uTransforms[uTransformBase + node.transform];
            vec3 local = (t.world_to_local * vec4(p, 1.0)).xyz;
            dist[sp] = primitive_distance(node.kind, node.params, local) * t.scale;
            grad[sp] = (transpose(mat3(t.world_to_local)) * primitive_gradient(node.kind, node.params, local)) * t.scale;
            ++sp;
        } else {
            --sp;
            float b = dist[sp];
            vec3 gb = grad[sp];
            --sp;
            float a = dist[sp];
            vec3 ga = grad[sp];
            dist[sp] = combine_distance(node.op, node.params, a, b);
            grad[sp] = combine_gradient(node.op, node.params, a, b, ga, gb);
            ++sp;
        }
    }
    return sp == 1 ? grad[0] : vec3(0.0);
}
)GLSL";

// render/raymarch.cpp's sphere_trace(), marching past the solid a ray
// starts in, then raster_cpu's draw_csg_subtrees(): the ray through this
// pixel's centre, clipped to the box and to near and far, the hit's depth
// in the mesh pass's convention, and the mesh pass's shading with the SDF
// gradient as the normal. Needs kCommonSrc, kSurfaceSrc and kSdfSrc.
constexpr const char* kCsgFragmentSrc = R"GLSL(
uniform mat4 uViewProj;
uniform vec3 uBoxMin;
uniform vec3 uBoxMax;
uniform vec3 uRight;
uniform vec3 uUp;
uniform vec3 uForward;
uniform float uInvTanHalfFov;
uniform float uAspect;
uniform vec2 uViewport;
uniform float uNear;
uniform float uFar;
uniform uint uMarchMaxSteps;     // render/raymarch.hpp's kRaymarchMaxSteps
uniform float uMarchEpsilon;     // kRaymarchSurfaceEpsilon (SR-28)
uniform uint uSubtreeMaterial;   // the draw item's material
uniform uint uSubtreeFlowWall;   // its DrawItem::flow_wall (RND-8) as 0, or its flow_gain's float bits
uniform float uSubtreeSpeed;     // the draw item's speed, for velocity mode
uniform uint uSubtreeSegment;    // the draw item's segmentation colour, RGBA8

out vec4 fragColor;

bool sphere_trace(vec3 origin, vec3 dir, float t_start, float t_end, out vec3 hit) {
    float t = t_start;
    vec3 p = origin + dir * t;
    float d = sdf_eval(p);
    bool cleared_start_solid = d > 0.0;
    for (uint step = 0u; step < uMarchMaxSteps; ++step) {
        if (!cleared_start_solid && d > uMarchEpsilon) cleared_start_solid = true;
        if (cleared_start_solid) {
            if (d <= uMarchEpsilon) {
                hit = p;
                return true;
            }
            t += d;
        } else {
            t += max(abs(d), uMarchEpsilon);  // march past the solid the ray starts in
        }
        if (t > t_end) break;
        p = origin + dir * t;
        d = sdf_eval(p);
    }
    hit = p;
    return false;
}

void main() {
    // The background pass's ray, normalised, as render/raymarch's camera_ray().
    float x_ndc = 2.0 * gl_FragCoord.x / uViewport.x - 1.0;
    float y_ndc = 2.0 * gl_FragCoord.y / uViewport.y - 1.0;
    vec3 ray = uForward + uRight * (x_ndc * uAspect / uInvTanHalfFov) + uUp * (y_ndc / uInvTanHalfFov);
    vec3 dir = normalize(ray);
    float cos_theta = dot(dir, uForward);

    // The slab test, as raster_cpu's clip_ray_to_box().
    float t_enter = -3.402823466e+38;
    float t_exit = 3.402823466e+38;
    for (int a = 0; a < 3; ++a) {
        if (dir[a] == 0.0) {
            if (uCamPos[a] < uBoxMin[a] || uCamPos[a] > uBoxMax[a]) discard;
            continue;
        }
        float inv = 1.0 / dir[a];
        float ta = (uBoxMin[a] - uCamPos[a]) * inv;
        float tb = (uBoxMax[a] - uCamPos[a]) * inv;
        t_enter = max(t_enter, min(ta, tb));
        t_exit = min(t_exit, max(ta, tb));
    }
    if (!(t_enter <= t_exit && t_exit >= 0.0)) discard;
    float t_start = max(uNear / cos_theta, t_enter);
    float t_end = min(uFar / cos_theta, t_exit);
    if (!(t_start <= t_end)) discard;

    vec3 p;
    if (!sphere_trace(uCamPos, dir, t_start, t_end, p)) discard;

    vec4 clip = uViewProj * vec4(p, 1.0);
    gl_FragDepth = (clip.z / clip.w) * 0.5 + 0.5;

    GpuMaterial m = uMaterials[uSubtreeMaterial];
    vec3 base = uMode == 3u ? velocity_ramp(uSubtreeSpeed, uVelocityScale) : m.base_color.rgb;
    vec3 g = sdf_gradient(p);
    float g_len = length(g);
    vec3 n = g_len > 0.0 ? g / g_len : vec3(0.0, 1.0, 0.0);
    if (uSensorMode != 0u) {  // the hit's depth and outward gradient, as data
        fragColor = vec4(sensor_colour(p, n, unpackUnorm4x8(uSubtreeSegment).rgb), 1.0);
        return;
    }
    vec3 n_eye = dot(n, uCamPos - p) < 0.0 ? -n : n;
    vec3 shaded;
    if (uMode == 0u && m.shading == 0u && m.roughness > 0.0) {
        shaded = shade_surface_pbr(base, m.metallic, m.roughness, n, p, n, -dir);  // slice C: raster_cpu's marcher uses -ray.dir_world for the eye
    } else {
        shaded = shade_surface(m.shading, base, n, p, n);
    }
    fragColor = vec4(flow_colour_surface(p, n_eye, uSubtreeFlowWall, shaded), 1.0);
}
)GLSL";

// 32 bytes, explicitly padded. See the shader comment above.
struct GpuMaterial {
    glm::vec4 base_color{0.72f, 0.72f, 0.74f, 1.0f};
    uint32_t shading = 0;
    float metallic = 0.0f;   // slice C: pbr, as the shader's GpuMaterial; roughness 0 is no pbr
    float roughness = 0.0f;
    uint32_t pad2 = 0;
};
static_assert(sizeof(GpuMaterial) == 32, "std430 layout must match the shader's GpuMaterial");

// O168: one material's pattern, 64 bytes, the shader's PatternParams (pattern_glsl.hpp). kind 0 is none.
struct GpuPattern {
    glm::vec4 colour_a{0.0f};
    glm::vec4 colour_b{1.0f};
    uint32_t kind = 0, seed = 0, axis = 0;
    float inv_scale = 1.0f, scale = 1.0f, contrast = 1.0f;
    uint32_t pad0 = 0, pad1 = 0;
};
static_assert(sizeof(GpuPattern) == 64, "std430 layout must match the shader's PatternParams");

// 80 bytes: std430 packs each vec3 with the scalar after it into 16.
struct GpuGroundPlane {
    glm::vec3 normal{0.0f};
    float offset = 0.0f;
    glm::vec3 color{0.0f};
    uint32_t is_front = 0;
    glm::vec3 grid_u{0.0f};
    uint32_t pattern_slot = 0xFFFFFFFFu;
    glm::vec3 grid_v{0.0f};
    float metallic = 0.0f;  // slice C: a pbr ground (see the shader); roughness 0 is no pbr
    glm::vec3 sun{0.0f};    // the sun term a shadowed ground pixel loses
    float roughness = 0.0f;
};
static_assert(sizeof(GpuGroundPlane) == 80, "std430 layout must match the shader's GroundPlaneGpu");

// kSdfSrc uploads SdfNode and SdfTransform as they are, and sizes its stacks
// by a literal; these hold the two sides together.
static_assert(sizeof(SdfNode) == 32, "kSdfSrc's GpuSdfNode is 32 bytes");
static_assert(sizeof(SdfTransform) == 80, "kSdfSrc's GpuSdfTransform is 80 bytes");
static_assert(kMaxSdfDepth == 32, "kSdfSrc's kMaxSdfDepth must match world/sdf.hpp's");

// A segmentation colour as the shaders unpack it (unpackUnorm4x8): r, g, b,
// then an opaque alpha, a byte each, so GL writes the very bytes the CPU does.
[[nodiscard]] uint32_t pack_rgb8(const render::Rgb8& c) noexcept {
    return static_cast<uint32_t>(c[0]) | (static_cast<uint32_t>(c[1]) << 8u) | (static_cast<uint32_t>(c[2]) << 16u) |
           (0xFFu << 24u);
}

// One CSG subtree's place in the shared node and transform buffers, and the
// box it was uploaded with.
struct GpuCsgSubtree {
    uint32_t node_base = 0, node_count = 0, transform_base = 0, transform_count = 0;
    render::Aabb bounds{};
};

// Appends `sub`'s nodes, and the transforms its leaves use, to the shared
// buffers, those renumbered from its own transform base: a subtree's program
// carries the whole world's table (csg_subtree_program()), and copying it per
// subtree would grow the buffer as subtrees x transforms. upload_scene()
// packs with it, and draw() packs the scene's subtree again to compare it with
// what was uploaded, so it reads nothing out of range: a leaf naming a
// transform past the table returns nullopt (upload_scene() validated the
// program first; draw() has not). `renumbered` is scratch.
[[nodiscard]] std::optional<GpuCsgSubtree> pack_csg_subtree(const render::CsgSubtree& sub, std::vector<SdfNode>& nodes,
                                                            std::vector<SdfTransform>& transforms,
                                                            std::vector<uint32_t>& renumbered) {
    GpuCsgSubtree g{.node_base = static_cast<uint32_t>(nodes.size()),
                    .node_count = static_cast<uint32_t>(sub.program.nodes.size()),
                    .transform_base = static_cast<uint32_t>(transforms.size()),
                    .bounds = sub.bounds};
    constexpr uint32_t kUnused = std::numeric_limits<uint32_t>::max();
    renumbered.assign(sub.program.transforms.size(), kUnused);
    for (SdfNode node : sub.program.nodes) {
        if (node.op == static_cast<uint32_t>(SdfOp::none)) {
            if (node.transform >= renumbered.size()) return std::nullopt;
            uint32_t& local = renumbered[node.transform];
            if (local == kUnused) {
                local = static_cast<uint32_t>(transforms.size()) - g.transform_base;
                transforms.push_back(sub.program.transforms[node.transform]);
            }
            node.transform = local;
        }
        nodes.push_back(node);
    }
    g.transform_count = static_cast<uint32_t>(transforms.size()) - g.transform_base;
    return g;
}

// Whether `now` is, byte for byte, `uploaded` from `base` on. SdfNode and
// SdfTransform are padding-free PODs (their own static_asserts), the bytes
// the buffers hold.
template <class T>
[[nodiscard]] bool same_as_uploaded(const std::vector<T>& now, const std::vector<T>& uploaded, uint32_t base) {
    return base <= uploaded.size() && now.size() <= uploaded.size() - base &&
           (now.empty() || std::memcmp(now.data(), uploaded.data() + base, now.size() * sizeof(T)) == 0);
}

// The checks upload_scene() and update_csg_subtrees() make on scene.csg_subtrees[i], in the one place so the two cannot disagree; `who` names the caller
// in the message. Either would vanish from the frame in silence, or overrun the shader's fixed stack.
[[nodiscard]] Result<void> check_csg_subtree(const render::RenderScene& scene, size_t i, const char* who) {
    const render::CsgSubtree& sub = scene.csg_subtrees[i];
    const std::string which = std::string(who) + ": CSG subtree " + std::to_string(i);
    if (sub.program.empty()) {
        return std::unexpected(Error{Code::invalid_argument, which + " has no program"});
    }
    if (sub.draw_item >= scene.statics.size()) {
        return std::unexpected(Error{Code::invalid_argument,
                                     which + " names draw item " + std::to_string(sub.draw_item) + ", past the " +
                                         std::to_string(scene.statics.size()) + " statics"});
    }
    if (scene.statics[sub.draw_item].see_through) {
        return std::unexpected(Error{Code::invalid_argument,
                                     which + " marches draw item " + std::to_string(sub.draw_item) +
                                         ", which is see-through (DrawItem::see_through): a marched surface "
                                         "cannot blend"});
    }
    // validate()'s own code comes through: capacity_exceeded past kMaxSdfDepth.
    if (const Result<uint32_t> valid = sub.program.validate(); !valid) {
        return std::unexpected(Error{valid.error().code, which + ": " + valid.error().context});
    }
    if (sub.program.nodes.size() > GlRenderer::kMaxCsgSubtreeNodes) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     which + " has " + std::to_string(sub.program.nodes.size()) +
                                         " nodes; GL marches at most " + std::to_string(GlRenderer::kMaxCsgSubtreeNodes) +
                                         " (GlRenderer::kMaxCsgSubtreeNodes); draw it with render::render()"});
    }
    return {};
}

struct GpuMesh {
    GLuint vao = 0, vbo_pos = 0, vbo_nrm = 0, ebo = 0;
    uint32_t index_count = 0;
    std::vector<uint32_t> submesh_first_index;
    std::vector<uint32_t> submesh_index_count;
    std::vector<uint32_t> submesh_material;
};

// `parts` are concatenated in order, so one GLSL helper serves two programs.
// `parts` as GL takes them, with `salt` (a line, or null) after the first
// part, which is the #version line and must stay first.
[[nodiscard]] std::vector<const char*> salted(std::initializer_list<const char*> parts, const char* salt) {
    std::vector<const char*> out(parts.begin(), parts.end());
    if (salt != nullptr && !out.empty()) out.insert(out.begin() + 1, salt);
    return out;
}

[[nodiscard]] Result<GLuint> compile(const GlApi& gl, GLenum stage, std::initializer_list<const char*> parts,
                                     const char* what, const char* salt = nullptr) {
    const GLuint sh = gl.CreateShader(stage);
    const std::vector<const char*> sources = salted(parts, salt);
    gl.ShaderSource(sh, static_cast<GLsizei>(sources.size()), sources.data(), nullptr);
    gl.CompileShader(sh);
    GLint ok = GL_FALSE;
    gl.GetShaderiv(sh, GL_COMPILE_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        gl.GetShaderiv(sh, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        gl.GetShaderInfoLog(sh, len, nullptr, log.data());
        gl.DeleteShader(sh);
        // The driver's own log, forwarded verbatim. A shader failure reported
        // as "compile failed" sends the reader to guess; the log names a line.
        // `parts` are separate source strings, so a line is counted within
        // its own part on drivers that prefix the string index.
        const char* kind = stage == GL_VERTEX_SHADER    ? " vertex"
                           : stage == GL_COMPUTE_SHADER ? " compute"
                                                        : " fragment";
        return std::unexpected(Error{Code::internal, std::string(what) + kind + " shader: " + log});
    }
    return sh;
}

// A shader compiled without asking how it went, so a driver that compiles
// in parallel is not made to wait; linked() asks later.
[[nodiscard]] GLuint start_shader(const GlApi& gl, GLenum stage, std::initializer_list<const char*> parts,
                                  const char* salt) {
    const GLuint sh = gl.CreateShader(stage);
    const std::vector<const char*> sources = salted(parts, salt);
    gl.ShaderSource(sh, static_cast<GLsizei>(sources.size()), sources.data(), nullptr);
    gl.CompileShader(sh);
    return sh;
}

// A program linked without asking how it went (see start_shader()). Its
// shaders are released now; GL keeps them until the program is done.
[[nodiscard]] GLuint start_link(const GlApi& gl, std::initializer_list<const char*> vertex,
                                std::initializer_list<const char*> fragment, const char* salt) {
    const GLuint vs = start_shader(gl, GL_VERTEX_SHADER, vertex, salt);
    const GLuint fs = start_shader(gl, GL_FRAGMENT_SHADER, fragment, salt);
    const GLuint program = gl.CreateProgram();
    gl.AttachShader(program, vs);
    gl.AttachShader(program, fs);
    gl.LinkProgram(program);
    gl.DeleteShader(vs);
    gl.DeleteShader(fs);
    return program;
}

[[nodiscard]] GLuint start_link_compute(const GlApi& gl, std::initializer_list<const char*> compute,
                                        const char* salt) {
    const GLuint cs = start_shader(gl, GL_COMPUTE_SHADER, compute, salt);
    const GLuint program = gl.CreateProgram();
    gl.AttachShader(program, cs);
    gl.LinkProgram(program);
    gl.DeleteShader(cs);
    return program;
}

// `program` if it linked, else the driver's log, and the program deleted.
[[nodiscard]] Result<GLuint> linked(const GlApi& gl, GLuint program, const char* what) {
    GLint ok = GL_FALSE;
    gl.GetProgramiv(program, GL_LINK_STATUS, &ok);
    if (ok != GL_TRUE) {
        GLint len = 0;
        gl.GetProgramiv(program, GL_INFO_LOG_LENGTH, &len);
        std::string log(static_cast<size_t>(len > 0 ? len : 1), '\0');
        gl.GetProgramInfoLog(program, len, nullptr, log.data());
        gl.DeleteProgram(program);
        return std::unexpected(Error{Code::internal, std::string("GlRenderer::create: link ") + what + ": " + log});
    }
    return program;
}

[[nodiscard]] Result<GLuint> link(const GlApi& gl, std::initializer_list<const char*> vertex,
                                  std::initializer_list<const char*> fragment, const char* what,
                                  const char* salt = nullptr) {
    const Result<GLuint> vs = compile(gl, GL_VERTEX_SHADER, vertex, what, salt);
    if (!vs) return std::unexpected(vs.error());
    const Result<GLuint> fs = compile(gl, GL_FRAGMENT_SHADER, fragment, what, salt);
    if (!fs) {
        gl.DeleteShader(*vs);
        return std::unexpected(fs.error());
    }
    const GLuint program = gl.CreateProgram();
    gl.AttachShader(program, *vs);
    gl.AttachShader(program, *fs);
    gl.LinkProgram(program);
    gl.DeleteShader(*vs);
    gl.DeleteShader(*fs);
    return linked(gl, program, what);
}

// Grows `buffer` only when `data` outgrows it, else writes in place (v1's
// contract, and the reason a steady-state frame does no reallocation).
template <class T>
void upload_in_place(const GlApi& gl, GLuint buffer, size_t& capacity, const std::vector<T>& data) {
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, buffer);
    if (data.size() > capacity) {
        gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(T)), data.data(),
                     GL_DYNAMIC_DRAW);
        capacity = data.size();
    } else if (!data.empty()) {
        gl.BufferSubData(GL_SHADER_STORAGE_BUFFER, 0, static_cast<GLsizeiptr>(data.size() * sizeof(T)), data.data());
    }
}

}  // namespace

// ---------------------------------------------------------------------------

struct GlRenderer::Impl {
    // This renderer's own GL entry points; see GlApi.
    GlApi gl;
    GLuint program = 0;
    std::vector<GpuMesh> meshes;

    GLuint ssbo_transforms = 0;
    GLuint ssbo_overrides = 0;
    GLuint ssbo_materials = 0;
    GLuint ssbo_patterns = 0;  // one GpuPattern per material (O168)
    GLuint ssbo_speeds = 0;
    GLuint ssbo_walls = 0;
    GLuint ssbo_planar = 0;  // DrawItem::planar_textured per instance (SP-4)
    GLuint planar_tex = 0;   // the scene's planar texture, RGBA8, unit 9
    GLuint ssbo_segments = 0;
    GLuint ssbo_planes = 0;
    size_t transforms_capacity = 0;  // in instances, so growth is in place after the first
    size_t overrides_capacity = 0;
    size_t materials_capacity = 0;
    size_t speeds_capacity = 0;
    size_t walls_capacity = 0;
    size_t planar_capacity = 0;
    size_t segments_capacity = 0;
    size_t planes_capacity = 0;

    // The background program draws one triangle from gl_VertexID. A core
    // profile still needs a vertex array bound, so it gets an empty one.
    GLuint background_program = 0;
    GLuint empty_vao = 0;

    // Field layers: their own program, and one colour per cell, all layers
    // end to end in one buffer.
    GLuint field_program = 0;
    GLuint ssbo_field_colours = 0;
    size_t field_colours_capacity = 0;

    // Overlays: their own program, and one vertex buffer of position and
    // colour, refilled each frame from render::overlay_geometry().
    GLuint overlay_program = 0;
    GLuint overlay_vao = 0;
    GLuint overlay_vbo = 0;
    size_t overlay_capacity = 0;  // in floats
    std::vector<float> overlay_vertices;

    // Styled streamlines (FlowLineStyle): their own program, and an SSBO of three vec4 a segment, a, b, colour.
    GLuint flow_line_program = 0;
    GLuint sprite_program = 0, ssbo_sprite_tiles = 0, ssbo_sprite_pixels = 0;
    GLint sprite_uniform_viewport = -1;
    size_t sprite_tiles_capacity = 0, sprite_pixels_capacity = 0;  // in elements
    render::SpriteTiles sprite_tiles;                              // reused every frame
    render::SpriteTiles hud_tiles;                                 // H1: the HUD list's, likewise
    GLuint ssbo_flow_lines = 0;
    size_t flow_lines_capacity = 0;  // in vec4s
    std::vector<glm::vec4> flow_line_segments;

    // The sun's shadow map (render/shadow.hpp): the CPU's static map,
    // uploaded with the scene, and a working copy that a frame with dynamic
    // casters draws them into, through `shadow_fbo`.
    GLuint shadow_static_tex = 0;
    GLuint shadow_work_tex = 0;
    GLuint shadow_fbo = 0;
    // The dynamic casters' own map (RND-10): an R32F texture of options.dynamic_shadow_size texels a side, drawn
    // each frame through `focus_fbo` and read on unit 8.
    GLuint focus_tex = 0;
    GLuint focus_fbo = 0;
    uint32_t focus_size = 0;
    float shadow_slack = 0.0f;  // shadow_tap_slack() of the static map

    // Surface colouring's volume (V and S, raw halves) on units 1 and 2, and
    // its colour table on unit 3. The march reads the same two textures.
    GLuint flow_v_tex = 0;
    GLuint flow_s_tex = 0;
    GLuint flow_colour_tex = 0;
    // What flow_v_tex and flow_s_tex hold: the generation and size uploaded
    // last (generation 0, unnamed, is never reused), and when verifying, a
    // copy of the halves each reuse is checked against.
    uint64_t flow_tex_generation = 0;
    uint32_t flow_tex_nx = 0, flow_tex_ny = 0, flow_tex_nz = 0;
    bool verify_cached_volumes = false;
    std::vector<uint16_t> flow_tex_v_copy, flow_tex_s_copy;
    uint64_t flow_volume_uploads = 0;

    // Whether the flow textures hold `volume` already: its generation, named
    // and uploaded last, at its size.
    [[nodiscard]] bool flow_textures_hold(const FlowVolume& volume) const {
        const FlowVolumeHeader& h = volume.header;
        return volume.generation != 0u && volume.generation == flow_tex_generation && h.nx == flow_tex_nx &&
               h.ny == flow_tex_ny && h.nz == flow_tex_nz;
    }
    // Binds `volume`'s halves on units 1 (V) and 2 (S), uploading them unless
    // the textures hold them already. Leaves unit 2 active.
    void bind_flow_volume(const FlowVolume& volume) {
        const FlowVolumeHeader& h = volume.header;
        if (flow_textures_hold(volume)) {
            gl.ActiveTexture(GL_TEXTURE1);
            gl.BindTexture(GL_TEXTURE_3D, flow_v_tex);
            gl.ActiveTexture(GL_TEXTURE2);
            gl.BindTexture(GL_TEXTURE_3D, flow_s_tex);
            return;
        }
        const auto upload_halves = [this, &h](GLuint tex, const std::vector<uint16_t>& halves) {
            gl.BindTexture(GL_TEXTURE_3D, tex);
            gl.TexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            gl.TexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            gl.TexImage3D(GL_TEXTURE_3D, 0, GL_RGBA16UI, static_cast<GLsizei>(h.nx), static_cast<GLsizei>(h.ny),
                          static_cast<GLsizei>(h.nz), 0, GL_RGBA_INTEGER, GL_UNSIGNED_SHORT, halves.data());
        };
        gl.ActiveTexture(GL_TEXTURE1);
        upload_halves(flow_v_tex, volume.v);
        gl.ActiveTexture(GL_TEXTURE2);
        upload_halves(flow_s_tex, volume.s);
        flow_tex_generation = volume.generation;
        flow_tex_nx = h.nx;
        flow_tex_ny = h.ny;
        flow_tex_nz = h.nz;
        ++flow_volume_uploads;
        if (verify_cached_volumes && volume.generation != 0u) {
            flow_tex_v_copy = volume.v;
            flow_tex_s_copy = volume.s;
        } else {
            flow_tex_v_copy.clear();
            flow_tex_s_copy.clear();
        }
    }

    // A flow layer's march (step 7c), and the frame's opaque depth it stops
    // at: a depth-only copy of the opaque passes, sized to the frame.
    GLuint flow_program = 0;
    GLuint flow_brick_program = 0;
    GLuint flow_empty_tex = 0;  // R8UI, one texel per 8^3 brick (7e)
    // The half-scale march's target and composite (7f), and automatic's
    // clock: the march's GPU time, read a frame later, never waited on.
    GLuint flow_composite_program = 0;
    GLint flow_composite_viewport = -1;
    GLuint flow_half_fbo = 0;
    GLuint flow_half_colour_tex = 0;
    GLuint flow_half_depth_tex = 0;
    uint32_t flow_half_width = 0;
    uint32_t flow_half_height = 0;
    GLuint flow_timer = 0;
    bool flow_timer_pending = false;
    double flow_last_march_ms = -1.0;  // none yet
    bool flow_auto_half = false;
    // The flow programs' compile (7g): started by create(), finished there
    // or, in the background, by flow_ready(). A failure is kept for draw().
    bool flow_pending = false;
    bool flow_failed = false;
    Error flow_error;
    std::function<void(std::string_view)> on_program;  // CreateProbe::on_program
    GLuint flow_depth_tex = 0;
    GLuint flow_depth_fbo = 0;
    uint32_t flow_depth_width = 0;
    uint32_t flow_depth_height = 0;
    uint32_t shadow_size = 0;  // 0: the scene has no map, so nothing is shadowed
    bool r32f_renderable = false;  // create() asks the driver once
    glm::mat4 shadow_light_view_proj{1.0f};
    GLuint caster_program = 0;

    // CSG subtrees, ray-marched: their own program, and every subtree's SDF
    // program end to end in two buffers, uploaded with the scene.
    GLuint csg_program = 0;
    GLuint ssbo_csg_nodes = 0;
    GLuint ssbo_csg_transforms = 0;
    std::vector<GpuCsgSubtree> csg_subtrees;  // parallel to RenderScene::csg_subtrees
    // What the two buffers hold, kept so draw() can refuse a subtree moved or
    // edited since its upload (L6).
    std::vector<SdfNode> csg_nodes_uploaded;
    std::vector<SdfTransform> csg_transforms_uploaded;
    size_t max_storage_block_bytes = 0;       // GL_MAX_SHADER_STORAGE_BLOCK_SIZE

    // Scratch, reused every frame so a frame allocates nothing steady-state.
    std::vector<glm::mat4> instance_transforms;
    std::vector<SdfNode> csg_nodes_now;  // draw()'s repack of each subtree
    std::vector<SdfTransform> csg_transforms_now;
    std::vector<uint32_t> csg_renumbered;
    std::vector<uint32_t> instance_overrides;
    std::vector<float> instance_speeds;
    std::vector<uint32_t> instance_walls;  // DrawItem::flow_wall, 1 or 0 (RND-8)
    std::vector<uint32_t> instance_planar;  // DrawItem::planar_textured, 1 or 0 (SP-4)
    bool planar_loaded = false;             // upload_scene() took a planar texture
    glm::vec4 planar_extent{0.0f};          // its x_min, x_max, z_min, z_max
    std::vector<uint32_t> instance_segments;  // segmentation's colour per instance, RGBA8 (N13)
    std::vector<uint32_t> batch_base;    // per mesh: where its instances start
    std::vector<uint32_t> batch_count;   // per mesh: how many
    std::vector<uint32_t> batch_static;  // per mesh: how many of those are statics, which come first
    std::vector<uint8_t> static_marched; // per static: 1 when a CSG subtree draws it this frame
    std::vector<GpuMaterial> gpu_materials;
    std::vector<GpuPattern> gpu_patterns;  // parallel to gpu_materials
    std::vector<GpuGroundPlane> gpu_planes;
    std::vector<glm::vec4> field_colours;

    uint32_t last_draw_calls = 0;
    GlRenderer::FlowQuality flow_quality;
    float last_flow_scale = 0.0f;
    uint32_t last_instances = 0;

    std::string renderer_name;
    std::string version_string;

    GLint u_instance_base = -1, u_view_proj = -1, u_submesh_material = -1, u_no_material = -1, u_see_through = -1;
    GLint u_sun_dir = -1, u_sun_color = -1, u_ambient = -1, u_sun_intensity = -1;
    GLint u_mode = -1, u_velocity_scale = -1, u_cam_pos = -1;
    GLint u_planar_on = -1, u_planar_extent = -1;
    GLint u_pattern_step_x = -1, u_pattern_step_y = -1;
    GLint u_sky_zenith = -1, u_sky_horizon = -1, u_horizon_strength = -1, u_horizon_onset = -1;

    struct BackgroundUniforms {
        GLint cam_pos = -1, right = -1, up = -1, forward = -1, inv_tan_half_fov = -1, aspect = -1, viewport = -1;
        GLint plane_count = -1, grid_enabled = -1, grid_color = -1, grid_spacing = -1, grid_half_width = -1;
        GLint grid_width_growth = -1, grid_fade_distance = -1;
        GLint sky_zenith = -1, sky_horizon = -1, horizon_strength = -1, horizon_onset = -1;
        GLint sun_dir = -1, sun_color = -1, ambient = -1, sun_intensity = -1;  // slice C: a pbr ground is lit in the shader
    } bg;

    struct FieldUniforms {
        GLint view_proj = -1, center = -1, right = -1, up = -1, size = -1, cells = -1, cell_base = -1;
    } field;

    struct OverlayUniforms {
        GLint view = -1, proj = -1, depth_bias = -1;
    } overlay;

    struct FlowLineUniforms {
        GLint view = -1, proj = -1, viewport = -1, near_plane = -1, far_plane = -1, glow = -1, strength = -1,
              pass = -1, additive = -1;
    } flow_line;

    struct CasterUniforms {
        GLint instance_base = -1, light_view_proj = -1;
    } caster;

    struct CsgUniforms {
        GLint view_proj = -1, box_min = -1, box_max = -1, node_base = -1, node_count = -1, transform_base = -1;
        GLint gradient_step = -1, right = -1, up = -1, forward = -1, inv_tan_half_fov = -1, aspect = -1;
        GLint viewport = -1, near_plane = -1, far_plane = -1, march_max_steps = -1, march_epsilon = -1;
        GLint segment = -1;
        GLint material = -1, speed = -1, sun_dir = -1, sun_color = -1, ambient = -1, sun_intensity = -1;
        GLint mode = -1, velocity_scale = -1, cam_pos = -1, flow_wall = -1;
        GLint sky_zenith = -1, sky_horizon = -1, horizon_strength = -1, horizon_onset = -1;
    } csg;

    // kCommonSrc's shadow lookup, once per program that includes it.
    struct ShadowUniforms {
        GLint enabled = -1, light_view_proj = -1, size = -1, no_occluder = -1, bias = -1;
        GLint filter_texels = -1, static_slack = -1;
        GLint focus_enabled = -1, focus_view_proj = -1, focus_size = -1, focus_bias = -1, focus_slack = -1;
    } mesh_shadow, bg_shadow, csg_shadow;

    // kSensorSrc's, in the mesh, CSG and background programs (N13).
    struct SensorUniforms {
        GLint mode = -1, eye = -1, forward = -1, near_m = -1, far_m = -1, map = -1;
    } mesh_sensor, bg_sensor, csg_sensor;
    GLint bg_sensor_view_proj = -1;

    // kFlowSampleSrc's and kFlowSurfaceSrc's, in the mesh and CSG programs.
    struct FlowSurfaceUniforms {
        GLint on = -1, quantity = -1, box_min = -1, box_max = -1, origin = -1, inv_cell = -1, range_min = -1,
              inv_span = -1, constant = -1, constant_colour = -1, colour_map = -1, walls_only = -1, offset = -1,
              extrapolate = -1, search = -1, half_cell = -1, shade = -1, sun = -1, shade_floor = -1;
    } mesh_flow, csg_flow;

    struct FlowLayerUniforms {
        GLint view_proj = -1, box_min = -1, box_max = -1, cam_pos = -1, right = -1, up = -1, forward = -1,
              inv_tan_half_fov = -1, aspect = -1, viewport = -1, near_plane = -1, far_plane = -1, proj22 = -1,
              proj32 = -1, step = -1, inv_step = -1, transfer_count = -1, iso_count = -1, sun_dir = -1,
              sun_color = -1, ambient = -1, sun_intensity = -1, params = -1, origin = -1, inv_cell = -1,
              skip = -1, half = -1;
    } flow_layer;
    struct FlowBrickUniforms {
        GLint transfer_count = -1, iso_count = -1, params = -1;
    } flow_brick;

    // The flow programs' link results and uniforms, once compiled.
    Result<void> finish_flow_programs() {
        flow_pending = false;
        const std::pair<GLuint*, const char*> programs[3] = {
            {&flow_program, "flow volume"}, {&flow_brick_program, "flow bricks"},
            {&flow_composite_program, "flow composite"}};
        for (const auto& [slot, what] : programs) {
            if (Result<GLuint> ok = linked(gl, *slot, what); !ok) {
                *slot = 0;  // linked() deleted it
                flow_failed = true;
                flow_error = ok.error();
                return std::unexpected(flow_error);
            }
            if (on_program) on_program(what);
        }
        FlowLayerUniforms& u = flow_layer;
        const GLuint fp = flow_program;
        u.view_proj = gl.GetUniformLocation(fp, "uViewProj");
        u.box_min = gl.GetUniformLocation(fp, "uBoxMin");
        u.box_max = gl.GetUniformLocation(fp, "uBoxMax");
        u.cam_pos = gl.GetUniformLocation(fp, "uCamPos");
        u.right = gl.GetUniformLocation(fp, "uRight");
        u.up = gl.GetUniformLocation(fp, "uUp");
        u.forward = gl.GetUniformLocation(fp, "uForward");
        u.inv_tan_half_fov = gl.GetUniformLocation(fp, "uInvTanHalfFov");
        u.aspect = gl.GetUniformLocation(fp, "uAspect");
        u.viewport = gl.GetUniformLocation(fp, "uViewport");
        u.near_plane = gl.GetUniformLocation(fp, "uNear");
        u.far_plane = gl.GetUniformLocation(fp, "uFar");
        u.proj22 = gl.GetUniformLocation(fp, "uProj22");
        u.proj32 = gl.GetUniformLocation(fp, "uProj32");
        u.step = gl.GetUniformLocation(fp, "uStep");
        u.inv_step = gl.GetUniformLocation(fp, "uInvStep");
        u.transfer_count = gl.GetUniformLocation(fp, "uTransferCount");
        u.iso_count = gl.GetUniformLocation(fp, "uIsoCount");
        u.sun_dir = gl.GetUniformLocation(fp, "uSunDir");
        u.sun_color = gl.GetUniformLocation(fp, "uSunColor");
        u.ambient = gl.GetUniformLocation(fp, "uAmbient");
        u.sun_intensity = gl.GetUniformLocation(fp, "uSunIntensity");
        u.params = gl.GetUniformLocation(fp, "uFlowParams");
        u.origin = gl.GetUniformLocation(fp, "uFlowOrigin");
        u.inv_cell = gl.GetUniformLocation(fp, "uFlowInvCell");
        u.skip = gl.GetUniformLocation(fp, "uSkip");
        u.half = gl.GetUniformLocation(fp, "uHalf");
        flow_composite_viewport = gl.GetUniformLocation(flow_composite_program, "uViewport");
        FlowBrickUniforms& bu = flow_brick;
        const GLuint bp = flow_brick_program;
        bu.transfer_count = gl.GetUniformLocation(bp, "uTransferCount");
        bu.iso_count = gl.GetUniformLocation(bp, "uIsoCount");
        bu.params = gl.GetUniformLocation(bp, "uFlowParams");
        return {};
    }

    ~Impl() {
        for (GpuMesh& m : meshes) {
            if (m.ebo != 0) gl.DeleteBuffers(1, &m.ebo);
            if (m.vbo_nrm != 0) gl.DeleteBuffers(1, &m.vbo_nrm);
            if (m.vbo_pos != 0) gl.DeleteBuffers(1, &m.vbo_pos);
            if (m.vao != 0) gl.DeleteVertexArrays(1, &m.vao);
        }
        if (shadow_fbo != 0) gl.DeleteFramebuffers(1, &shadow_fbo);
        if (focus_fbo != 0) gl.DeleteFramebuffers(1, &focus_fbo);
        if (focus_tex != 0) gl.DeleteTextures(1, &focus_tex);
        if (shadow_work_tex != 0) gl.DeleteTextures(1, &shadow_work_tex);
        if (shadow_static_tex != 0) gl.DeleteTextures(1, &shadow_static_tex);
        if (flow_colour_tex != 0) gl.DeleteTextures(1, &flow_colour_tex);
        if (flow_s_tex != 0) gl.DeleteTextures(1, &flow_s_tex);
        if (flow_v_tex != 0) gl.DeleteTextures(1, &flow_v_tex);
        if (flow_depth_fbo != 0) gl.DeleteFramebuffers(1, &flow_depth_fbo);
        if (flow_depth_tex != 0) gl.DeleteTextures(1, &flow_depth_tex);
        if (flow_program != 0) gl.DeleteProgram(flow_program);
        if (flow_brick_program != 0) gl.DeleteProgram(flow_brick_program);
        if (flow_composite_program != 0) gl.DeleteProgram(flow_composite_program);
        if (flow_half_fbo != 0) gl.DeleteFramebuffers(1, &flow_half_fbo);
        if (flow_half_colour_tex != 0) gl.DeleteTextures(1, &flow_half_colour_tex);
        if (flow_half_depth_tex != 0) gl.DeleteTextures(1, &flow_half_depth_tex);
        if (flow_timer != 0) gl.DeleteQueries(1, &flow_timer);
        if (flow_empty_tex != 0) gl.DeleteTextures(1, &flow_empty_tex);
        if (caster_program != 0) gl.DeleteProgram(caster_program);
        if (ssbo_csg_transforms != 0) gl.DeleteBuffers(1, &ssbo_csg_transforms);
        if (ssbo_csg_nodes != 0) gl.DeleteBuffers(1, &ssbo_csg_nodes);
        if (csg_program != 0) gl.DeleteProgram(csg_program);
        if (overlay_vbo != 0) gl.DeleteBuffers(1, &overlay_vbo);
        if (overlay_vao != 0) gl.DeleteVertexArrays(1, &overlay_vao);
        if (overlay_program != 0) gl.DeleteProgram(overlay_program);
        if (ssbo_flow_lines != 0) gl.DeleteBuffers(1, &ssbo_flow_lines);
        if (flow_line_program != 0) gl.DeleteProgram(flow_line_program);
        if (sprite_program != 0) gl.DeleteProgram(sprite_program);
        if (ssbo_sprite_tiles != 0) gl.DeleteBuffers(1, &ssbo_sprite_tiles);
        if (ssbo_sprite_pixels != 0) gl.DeleteBuffers(1, &ssbo_sprite_pixels);
        if (ssbo_field_colours != 0) gl.DeleteBuffers(1, &ssbo_field_colours);
        if (ssbo_planes != 0) gl.DeleteBuffers(1, &ssbo_planes);
        if (ssbo_speeds != 0) gl.DeleteBuffers(1, &ssbo_speeds);
        if (ssbo_segments != 0) gl.DeleteBuffers(1, &ssbo_segments);
        if (ssbo_walls != 0) gl.DeleteBuffers(1, &ssbo_walls);
        if (ssbo_planar != 0) gl.DeleteBuffers(1, &ssbo_planar);
        if (planar_tex != 0) gl.DeleteTextures(1, &planar_tex);
        if (ssbo_materials != 0) gl.DeleteBuffers(1, &ssbo_materials);
        if (ssbo_patterns != 0) gl.DeleteBuffers(1, &ssbo_patterns);
        if (ssbo_overrides != 0) gl.DeleteBuffers(1, &ssbo_overrides);
        if (ssbo_transforms != 0) gl.DeleteBuffers(1, &ssbo_transforms);
        if (empty_vao != 0) gl.DeleteVertexArrays(1, &empty_vao);
        if (field_program != 0) gl.DeleteProgram(field_program);
        if (background_program != 0) gl.DeleteProgram(background_program);
        if (program != 0) gl.DeleteProgram(program);
    }
};

GlRenderer::GlRenderer(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
GlRenderer::~GlRenderer() = default;

Result<std::unique_ptr<GlRenderer>> GlRenderer::create(GlProcLoader loader) {
    return create(loader, CreateOptions{}, CreateProbe{});
}

Result<std::unique_ptr<GlRenderer>> GlRenderer::create(GlProcLoader loader, const CreateOptions& options) {
    return create(loader, options, CreateProbe{});
}

Result<std::unique_ptr<GlRenderer>> GlRenderer::create(GlProcLoader loader, const CreateOptions& options,
                                                       const CreateProbe& probe) {
    if (loader == nullptr) {
        return std::unexpected(Error{Code::invalid_argument, "GlRenderer::create: null proc loader"});
    }
    auto impl = std::make_unique<Impl>();
    // Refused before any GL call: every pointer is checked first, and a
    // null one would crash on use.
    if (const char* missing = load_gl(impl->gl, loader); missing != nullptr) {
        return std::unexpected(Error{Code::unavailable,
                                     std::string("GlRenderer::create: the loader found no ") + missing +
                                         " -- is a GL 4.3 context current on this thread?"});
    }
    const GlApi& gl = impl->gl;
    const auto* rend = reinterpret_cast<const char*>(gl.GetString(GL_RENDERER));
    const auto* vers = reinterpret_cast<const char*>(gl.GetString(GL_VERSION));
    impl->renderer_name = rend != nullptr ? rend : "(unknown)";
    impl->version_string = vers != nullptr ? vers : "(unknown)";

    // ⚠ REFUSED, NOT DEGRADED. The entire mechanism rests on SSBOs; without
    // them this class cannot do the thing it exists for, and a renderer that
    // quietly substitutes something slower is indistinguishable from the defect
    // it was written to fix. Code::unavailable specifically, so a caller can
    // fall back to raster_cpu by switching on it -- which is exactly what the
    // user's "GPU default, CPU fallback" ruling asks of a caller.
    GLint major = 0, minor = 0;
    gl.GetIntegerv(GL_MAJOR_VERSION, &major);
    gl.GetIntegerv(GL_MINOR_VERSION, &minor);
    if (major < 4 || (major == 4 && minor < 3)) {
        return std::unexpected(Error{
            Code::unavailable, "GlRenderer::create: needs OpenGL 4.3 for shader storage buffers; "
                               "this context reports " +
                                   impl->version_string + " on " + impl->renderer_name});
    }

    // The measurement hooks (CreateProbe): a salt defines a macro, so its
    // name must be one.
    const bool salt_ok = std::all_of(probe.source_salt.begin(), probe.source_salt.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
    });
    if (!salt_ok) {
        return std::unexpected(Error{Code::invalid_argument, "GlRenderer::create: source_salt '" +
                                                                 probe.source_salt +
                                                                 "' must be letters, digits or '_' only"});
    }
    const std::string salt_line =
        probe.source_salt.empty() ? std::string() : "#define SPADE_SHADER_SALT_" + probe.source_salt + "\n";
    const char* salt = salt_line.empty() ? nullptr : salt_line.c_str();
    impl->on_program = probe.on_program;
    const auto linked_one = [&probe](std::string_view what) {
        if (probe.on_program) probe.on_program(what);
    };

    // Every program starts compiling before any is waited for, the long flow
    // march first, and each is then finished in order; one that fails is
    // built again on its own, so the refusal carries its shader's own log.
    // Where the host asks for the flow programs in the background and the
    // driver compiles in parallel (KHR_parallel_shader_compile), the nine
    // build side by side and create() waits for six. Only then: on the RTX
    // 3060 Ti (GpuGlCreateCost, 2026-10-21), parallel compile took a cold
    // create() from 4.4 s to 0.8 s, the flow programs ready at 3.0 s, but
    // a warm one (the driver's cache has them, every launch after the first)
    // from 19 ms to about 240 ms. Building the six one after another first
    // and only the flow programs in parallel kept the 240 ms and made the
    // cold create() 1.6 s.
    impl->verify_cached_volumes = options.verify_cached_volumes;
    bool background = false;
    GLint extensions = 0;
    if (options.flow_programs_in_background) gl.GetIntegerv(GL_NUM_EXTENSIONS, &extensions);
    for (GLint e = 0; e < extensions && !background; ++e) {
        const auto* name = reinterpret_cast<const char*>(gl.GetStringi(GL_EXTENSIONS, static_cast<GLuint>(e)));
        const std::string_view ext = name != nullptr ? name : "";
        const char* entry = ext == "GL_KHR_parallel_shader_compile"   ? "glMaxShaderCompilerThreadsKHR"
                            : ext == "GL_ARB_parallel_shader_compile" ? "glMaxShaderCompilerThreadsARB"
                                                                      : nullptr;
        if (entry == nullptr) continue;
        const auto threads = reinterpret_cast<SpadePfnGlMaxShaderCompilerThreads>(loader(entry));
        if (threads != nullptr) {
            threads(0xFFFFFFFFu);  // as many as the driver likes
            background = true;
        }
    }
    impl->flow_program = start_link(gl, {kGlslVersion, kCsgVertexSrc},
                                    {kGlslVersion, kFlowSampleSrc, kFlowParamsSrc, kFlowVolumeFragmentSrc}, salt);
    impl->flow_brick_program =
        start_link_compute(gl, {kGlslVersion, kFlowSampleSrc, kFlowParamsSrc, kFlowBrickSrc}, salt);
    impl->flow_composite_program =
        start_link(gl, {kGlslVersion, kBackgroundVertexSrc}, {kGlslVersion, kFlowCompositeSrc}, salt);
    impl->flow_pending = true;

    struct Program {
        const char* what;
        std::initializer_list<const char*> vertex;
        std::initializer_list<const char*> fragment;
        GLuint* slot;
        GLuint started = 0;
    };
    Program programs[] = {
        {"mesh",
         {kGlslVersion, kCommonSrc, kVertexSrc},
         {kGlslVersion, kCommonSrc, spade::render_gl::kPbrGlsl, kSurfaceSrc, kFlowSampleSrc, kSensorSrc, kFlowSurfaceSrc, spade::render_gl::kPatternGlsl, kFragmentSrc},
         &impl->program},
        {"background",
         {kGlslVersion, kBackgroundVertexSrc},
         {kGlslVersion, kCommonSrc, spade::render_gl::kPbrGlsl, kFlowSampleSrc, kSensorSrc, spade::render_gl::kPatternGlsl, kBackgroundFragmentSrc},
         &impl->background_program},
        {"field", {kGlslVersion, kFieldVertexSrc}, {kGlslVersion, kFieldFragmentSrc}, &impl->field_program},
        {"overlay", {kGlslVersion, kOverlayVertexSrc}, {kGlslVersion, kOverlayFragmentSrc}, &impl->overlay_program},
        {"flow lines",
         {kGlslVersion, kFlowLineVertexSrc},
         {kGlslVersion, kFlowLineFragmentSrc},
         &impl->flow_line_program},
        {"sprites", {kGlslVersion, kSpriteVertexSrc}, {kGlslVersion, kSpriteFragmentSrc}, &impl->sprite_program},
        {"shadow caster",
         {kGlslVersion, kCasterVertexSrc},
         {kGlslVersion, kCasterFragmentSrc},
         &impl->caster_program},
        {"csg",
         {kGlslVersion, kCsgVertexSrc},
         {kGlslVersion, kCommonSrc, spade::render_gl::kPbrGlsl, kSurfaceSrc, kSdfSrc, kFlowSampleSrc, kSensorSrc, kFlowSurfaceSrc,
          kCsgFragmentSrc},
         &impl->csg_program},
    };
    for (Program& program : programs) program.started = start_link(gl, program.vertex, program.fragment, salt);
    for (Program& program : programs) {
        if (Result<GLuint> done = linked(gl, program.started, program.what); done) {
            *program.slot = *done;
        } else if (Result<GLuint> again = link(gl, program.vertex, program.fragment, program.what, salt); again) {
            *program.slot = *again;  // a driver that failed once and not twice: keep the working one
        } else {
            for (Program& rest : programs) {
                if (&rest > &program && rest.started != 0) gl.DeleteProgram(rest.started);
            }
            return std::unexpected(again.error());
        }
        linked_one(program.what);
    }
    // The flow programs (7g): in the background when asked and the driver
    // compiles in parallel, so flow_ready() reports them; otherwise finished
    // here, as every other program is.
    if (!background) {
        if (Result<void> done = impl->finish_flow_programs(); !done) return std::unexpected(done.error());
    }

    const GLuint p = impl->program;
    impl->u_instance_base = gl.GetUniformLocation(p, "uInstanceBase");
    impl->u_view_proj = gl.GetUniformLocation(p, "uViewProj");
    impl->u_submesh_material = gl.GetUniformLocation(p, "uSubmeshMaterial");
    impl->u_no_material = gl.GetUniformLocation(p, "uNoMaterial");
    impl->u_see_through = gl.GetUniformLocation(p, "uSeeThrough");
    impl->u_sun_dir = gl.GetUniformLocation(p, "uSunDir");
    impl->u_sun_color = gl.GetUniformLocation(p, "uSunColor");
    impl->u_ambient = gl.GetUniformLocation(p, "uAmbient");
    impl->u_sun_intensity = gl.GetUniformLocation(p, "uSunIntensity");
    impl->u_mode = gl.GetUniformLocation(p, "uMode");
    impl->u_planar_on = gl.GetUniformLocation(p, "uPlanarOn");
    impl->u_pattern_step_x = gl.GetUniformLocation(p, "uPatternStepX");
    impl->u_pattern_step_y = gl.GetUniformLocation(p, "uPatternStepY");
    impl->u_planar_extent = gl.GetUniformLocation(p, "uPlanarExtent");
    impl->u_velocity_scale = gl.GetUniformLocation(p, "uVelocityScale");
    impl->u_cam_pos = gl.GetUniformLocation(p, "uCamPos");
    impl->u_sky_zenith = gl.GetUniformLocation(p, "uSkyZenith");
    impl->u_sky_horizon = gl.GetUniformLocation(p, "uSkyHorizon");
    impl->u_horizon_strength = gl.GetUniformLocation(p, "uHorizonStrength");
    impl->u_horizon_onset = gl.GetUniformLocation(p, "uHorizonOnset");

    const GLuint b = impl->background_program;
    Impl::BackgroundUniforms& bg = impl->bg;
    bg.cam_pos = gl.GetUniformLocation(b, "uCamPos");
    bg.right = gl.GetUniformLocation(b, "uRight");
    bg.up = gl.GetUniformLocation(b, "uUp");
    bg.forward = gl.GetUniformLocation(b, "uForward");
    bg.inv_tan_half_fov = gl.GetUniformLocation(b, "uInvTanHalfFov");
    bg.aspect = gl.GetUniformLocation(b, "uAspect");
    bg.viewport = gl.GetUniformLocation(b, "uViewport");
    bg.plane_count = gl.GetUniformLocation(b, "uPlaneCount");
    bg.grid_enabled = gl.GetUniformLocation(b, "uGridEnabled");
    bg.grid_color = gl.GetUniformLocation(b, "uGridColor");
    bg.grid_spacing = gl.GetUniformLocation(b, "uGridSpacing");
    bg.grid_half_width = gl.GetUniformLocation(b, "uGridHalfWidth");
    bg.grid_width_growth = gl.GetUniformLocation(b, "uGridWidthGrowth");
    bg.grid_fade_distance = gl.GetUniformLocation(b, "uGridFadeDistance");
    bg.sky_zenith = gl.GetUniformLocation(b, "uSkyZenith");
    bg.sky_horizon = gl.GetUniformLocation(b, "uSkyHorizon");
    bg.horizon_strength = gl.GetUniformLocation(b, "uHorizonStrength");
    bg.horizon_onset = gl.GetUniformLocation(b, "uHorizonOnset");
    bg.sun_dir = gl.GetUniformLocation(b, "uSunDir");
    bg.sun_color = gl.GetUniformLocation(b, "uSunColor");
    bg.ambient = gl.GetUniformLocation(b, "uAmbient");
    bg.sun_intensity = gl.GetUniformLocation(b, "uSunIntensity");

    gl.GenBuffers(1, &impl->ssbo_transforms);
    gl.GenBuffers(1, &impl->ssbo_overrides);
    gl.GenBuffers(1, &impl->ssbo_materials);
    gl.GenBuffers(1, &impl->ssbo_patterns);
    gl.GenBuffers(1, &impl->ssbo_speeds);
    gl.GenBuffers(1, &impl->ssbo_segments);
    gl.GenBuffers(1, &impl->ssbo_walls);
    gl.GenBuffers(1, &impl->ssbo_planar);
    gl.GenTextures(1, &impl->planar_tex);
    gl.GenBuffers(1, &impl->ssbo_planes);
    gl.GenVertexArrays(1, &impl->empty_vao);

    const GLuint f = impl->field_program;
    Impl::FieldUniforms& fu = impl->field;
    fu.view_proj = gl.GetUniformLocation(f, "uViewProj");
    fu.center = gl.GetUniformLocation(f, "uCenter");
    fu.right = gl.GetUniformLocation(f, "uRight");
    fu.up = gl.GetUniformLocation(f, "uUp");
    fu.size = gl.GetUniformLocation(f, "uSize");
    fu.cells = gl.GetUniformLocation(f, "uCells");
    fu.cell_base = gl.GetUniformLocation(f, "uCellBase");
    gl.GenBuffers(1, &impl->ssbo_field_colours);

    const GLuint o = impl->overlay_program;
    impl->overlay.view = gl.GetUniformLocation(o, "uView");
    impl->overlay.proj = gl.GetUniformLocation(o, "uProj");
    impl->overlay.depth_bias = gl.GetUniformLocation(o, "uDepthBias");
    impl->sprite_uniform_viewport = gl.GetUniformLocation(impl->sprite_program, "uViewport");
    gl.GenBuffers(1, &impl->ssbo_sprite_tiles);
    gl.GenBuffers(1, &impl->ssbo_sprite_pixels);
    const GLuint fl = impl->flow_line_program;
    impl->flow_line.view = gl.GetUniformLocation(fl, "uView");
    impl->flow_line.proj = gl.GetUniformLocation(fl, "uProj");
    impl->flow_line.viewport = gl.GetUniformLocation(fl, "uViewport");
    impl->flow_line.near_plane = gl.GetUniformLocation(fl, "uNear");
    impl->flow_line.far_plane = gl.GetUniformLocation(fl, "uFar");
    impl->flow_line.glow = gl.GetUniformLocation(fl, "uGlow");
    impl->flow_line.strength = gl.GetUniformLocation(fl, "uStrength");
    impl->flow_line.pass = gl.GetUniformLocation(fl, "uPass");
    impl->flow_line.additive = gl.GetUniformLocation(fl, "uAdditive");
    gl.GenBuffers(1, &impl->ssbo_flow_lines);
    // Position then colour, six floats a vertex. The array records the
    // buffer object, so a later BufferData that grows it needs no re-setup.
    gl.GenVertexArrays(1, &impl->overlay_vao);
    gl.GenBuffers(1, &impl->overlay_vbo);
    gl.BindVertexArray(impl->overlay_vao);
    gl.BindBuffer(GL_ARRAY_BUFFER, impl->overlay_vbo);
    constexpr GLsizei kOverlayStride = 6 * sizeof(float);
    gl.EnableVertexAttribArray(0);
    gl.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, kOverlayStride, nullptr);
    gl.EnableVertexAttribArray(1);
    gl.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, kOverlayStride, reinterpret_cast<const void*>(3 * sizeof(float)));
    gl.BindVertexArray(0);
    gl.BindBuffer(GL_ARRAY_BUFFER, 0);

    impl->caster.instance_base = gl.GetUniformLocation(impl->caster_program, "uInstanceBase");
    impl->caster.light_view_proj = gl.GetUniformLocation(impl->caster_program, "uLightViewProj");
    const auto shadow_uniforms = [&gl](GLuint program, Impl::ShadowUniforms& u) {
        u.enabled = gl.GetUniformLocation(program, "uShadowEnabled");
        u.light_view_proj = gl.GetUniformLocation(program, "uLightViewProj");
        u.size = gl.GetUniformLocation(program, "uShadowSize");
        u.no_occluder = gl.GetUniformLocation(program, "uNoOccluder");
        u.bias = gl.GetUniformLocation(program, "uShadowBias");
        u.filter_texels = gl.GetUniformLocation(program, "uFilterTexels");
        u.static_slack = gl.GetUniformLocation(program, "uStaticSlack");
        u.focus_enabled = gl.GetUniformLocation(program, "uFocusEnabled");
        u.focus_view_proj = gl.GetUniformLocation(program, "uFocusViewProj");
        u.focus_size = gl.GetUniformLocation(program, "uFocusSize");
        u.focus_bias = gl.GetUniformLocation(program, "uFocusBias");
        u.focus_slack = gl.GetUniformLocation(program, "uFocusSlack");
    };
    shadow_uniforms(impl->program, impl->mesh_shadow);
    shadow_uniforms(impl->background_program, impl->bg_shadow);
    shadow_uniforms(impl->csg_program, impl->csg_shadow);
    const auto sensor_uniforms = [&gl](GLuint program, Impl::SensorUniforms& u) {
        u.mode = gl.GetUniformLocation(program, "uSensorMode");
        u.eye = gl.GetUniformLocation(program, "uSensorEye");
        u.forward = gl.GetUniformLocation(program, "uSensorForward");
        u.near_m = gl.GetUniformLocation(program, "uDepthNear");
        u.far_m = gl.GetUniformLocation(program, "uDepthFar");
        u.map = gl.GetUniformLocation(program, "uDepthMap");
    };
    sensor_uniforms(impl->program, impl->mesh_sensor);
    sensor_uniforms(impl->background_program, impl->bg_sensor);
    sensor_uniforms(impl->csg_program, impl->csg_sensor);
    impl->bg_sensor_view_proj = gl.GetUniformLocation(impl->background_program, "uSensorViewProj");
    const auto flow_uniforms = [&gl](GLuint program, Impl::FlowSurfaceUniforms& u) {
        u.on = gl.GetUniformLocation(program, "uFlowColouring");
        u.quantity = gl.GetUniformLocation(program, "uFlowQuantity");
        u.box_min = gl.GetUniformLocation(program, "uFlowBoxMin");
        u.box_max = gl.GetUniformLocation(program, "uFlowBoxMax");
        u.origin = gl.GetUniformLocation(program, "uFlowOrigin");
        u.inv_cell = gl.GetUniformLocation(program, "uFlowInvCell");
        u.range_min = gl.GetUniformLocation(program, "uFlowRangeMin");
        u.inv_span = gl.GetUniformLocation(program, "uFlowInvSpan");
        u.constant = gl.GetUniformLocation(program, "uFlowConstant");
        u.constant_colour = gl.GetUniformLocation(program, "uFlowConstantColour");
        u.colour_map = gl.GetUniformLocation(program, "uFlowColourMap");
        u.walls_only = gl.GetUniformLocation(program, "uFlowWallsOnly");
        u.offset = gl.GetUniformLocation(program, "uFlowOffset");
        u.extrapolate = gl.GetUniformLocation(program, "uFlowExtrapolate");
        u.search = gl.GetUniformLocation(program, "uFlowSearch");
        u.half_cell = gl.GetUniformLocation(program, "uFlowHalfCell");
        u.shade = gl.GetUniformLocation(program, "uFlowShade");
        u.sun = gl.GetUniformLocation(program, "uFlowSun");
        u.shade_floor = gl.GetUniformLocation(program, "uFlowShadeFloor");
    };
    flow_uniforms(impl->program, impl->mesh_flow);
    flow_uniforms(impl->csg_program, impl->csg_flow);
    gl.GenTextures(1, &impl->flow_empty_tex);
    gl.GenTextures(1, &impl->flow_half_colour_tex);
    gl.GenTextures(1, &impl->flow_half_depth_tex);
    gl.GenFramebuffers(1, &impl->flow_half_fbo);
    gl.GenQueries(1, &impl->flow_timer);
    gl.GenTextures(1, &impl->flow_v_tex);
    gl.GenTextures(1, &impl->flow_s_tex);
    gl.GenTextures(1, &impl->flow_colour_tex);
    gl.GenTextures(1, &impl->flow_depth_tex);
    gl.GenFramebuffers(1, &impl->flow_depth_fbo);
    {
        // Every colour map's stops, a row per ColourMapId, once.
        static_assert(static_cast<uint32_t>(render::ColourMapId::viridis) == 0u &&
                      static_cast<uint32_t>(render::ColourMapId::inferno) == 1u &&
                      static_cast<uint32_t>(render::ColourMapId::cool_warm) == 2u &&
                      static_cast<uint32_t>(render::ColourMapId::blue_magenta) == 3u && render::kColourMapCount == 4u);
        static_assert(render::kColourMapEntries == 256 && sizeof(glm::vec3) == 3 * sizeof(float));
        std::vector<glm::vec3> rows;
        for (const render::ColourMapId id :
             {render::ColourMapId::viridis, render::ColourMapId::inferno, render::ColourMapId::cool_warm,
              render::ColourMapId::blue_magenta}) {
            const auto& table = render::colour_map_table(id);
            rows.insert(rows.end(), table.begin(), table.end());
        }
        gl.BindTexture(GL_TEXTURE_2D, impl->flow_colour_tex);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        gl.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, static_cast<GLsizei>(render::kColourMapEntries), 4, 0, GL_RGB,
                      GL_FLOAT, rows.data());
        gl.BindTexture(GL_TEXTURE_2D, 0);
    }
    gl.GenTextures(1, &impl->shadow_static_tex);
    gl.GenTextures(1, &impl->shadow_work_tex);
    gl.GenFramebuffers(1, &impl->shadow_fbo);
    gl.GenTextures(1, &impl->focus_tex);
    gl.GenFramebuffers(1, &impl->focus_fbo);
    // The working shadow map stays attached to `shadow_fbo`; upload_scene()
    // only resizes it. Whether the driver renders to R32F is asked here,
    // once, so upload_scene() can refuse before it changes anything.
    {
        gl.BindTexture(GL_TEXTURE_2D, impl->shadow_work_tex);
        gl.TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, 1, 1, 0, GL_RED, GL_FLOAT, nullptr);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        gl.BindTexture(GL_TEXTURE_2D, 0);
        GLint prev_draw = 0, prev_read = 0;
        gl.GetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prev_draw);
        gl.GetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prev_read);
        gl.BindFramebuffer(GL_FRAMEBUFFER, impl->shadow_fbo);
        gl.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, impl->shadow_work_tex, 0);
        impl->r32f_renderable = gl.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
        gl.BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prev_draw));
        gl.BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prev_read));
    }

    const GLuint c = impl->csg_program;
    Impl::CsgUniforms& cu = impl->csg;
    cu.view_proj = gl.GetUniformLocation(c, "uViewProj");
    cu.box_min = gl.GetUniformLocation(c, "uBoxMin");
    cu.box_max = gl.GetUniformLocation(c, "uBoxMax");
    cu.node_base = gl.GetUniformLocation(c, "uNodeBase");
    cu.node_count = gl.GetUniformLocation(c, "uNodeCount");
    cu.transform_base = gl.GetUniformLocation(c, "uTransformBase");
    cu.gradient_step = gl.GetUniformLocation(c, "uGradientStep");
    cu.right = gl.GetUniformLocation(c, "uRight");
    cu.up = gl.GetUniformLocation(c, "uUp");
    cu.forward = gl.GetUniformLocation(c, "uForward");
    cu.inv_tan_half_fov = gl.GetUniformLocation(c, "uInvTanHalfFov");
    cu.aspect = gl.GetUniformLocation(c, "uAspect");
    cu.viewport = gl.GetUniformLocation(c, "uViewport");
    cu.near_plane = gl.GetUniformLocation(c, "uNear");
    cu.far_plane = gl.GetUniformLocation(c, "uFar");
    cu.march_max_steps = gl.GetUniformLocation(c, "uMarchMaxSteps");
    cu.march_epsilon = gl.GetUniformLocation(c, "uMarchEpsilon");
    cu.material = gl.GetUniformLocation(c, "uSubtreeMaterial");
    cu.speed = gl.GetUniformLocation(c, "uSubtreeSpeed");
    cu.segment = gl.GetUniformLocation(c, "uSubtreeSegment");
    cu.flow_wall = gl.GetUniformLocation(c, "uSubtreeFlowWall");
    cu.sun_dir = gl.GetUniformLocation(c, "uSunDir");
    cu.sun_color = gl.GetUniformLocation(c, "uSunColor");
    cu.ambient = gl.GetUniformLocation(c, "uAmbient");
    cu.sun_intensity = gl.GetUniformLocation(c, "uSunIntensity");
    cu.mode = gl.GetUniformLocation(c, "uMode");
    cu.velocity_scale = gl.GetUniformLocation(c, "uVelocityScale");
    cu.cam_pos = gl.GetUniformLocation(c, "uCamPos");
    cu.sky_zenith = gl.GetUniformLocation(c, "uSkyZenith");
    cu.sky_horizon = gl.GetUniformLocation(c, "uSkyHorizon");
    cu.horizon_strength = gl.GetUniformLocation(c, "uHorizonStrength");
    cu.horizon_onset = gl.GetUniformLocation(c, "uHorizonOnset");
    gl.GenBuffers(1, &impl->ssbo_csg_nodes);
    gl.GenBuffers(1, &impl->ssbo_csg_transforms);
    // GL 4.3 guarantees 2^24 bytes; a driver reporting nothing usable gets that.
    GLint max_block = 0;
    gl.GetIntegerv(GL_MAX_SHADER_STORAGE_BLOCK_SIZE, &max_block);
    impl->max_storage_block_bytes = max_block > 0 ? static_cast<size_t>(max_block) : size_t{1} << 24u;

    return std::unique_ptr<GlRenderer>(new GlRenderer(std::move(impl)));
}

// The prop layer: a draw item whose layer is 0 or 32 and more is refused by name, with H4's words and the CPU's field names, before anything changes, whatever the mask.
[[nodiscard]] static Result<void> check_item_layers(const render::RenderScene& scene, const char* who) {
    for (const std::vector<render::DrawItem>* items : {&scene.statics, &scene.dynamics}) {
        for (size_t i = 0; i < items->size(); ++i) {
            if (const std::string why = render::layer_refusal((*items)[i].layer); !why.empty()) {
                return std::unexpected(Error{Code::invalid_argument, std::string(who) + ": " + (items == &scene.statics ? "statics[" : "dynamics[") + std::to_string(i) + "].layer: " + why});
            }
        }
    }
    return {};
}

Result<void> GlRenderer::upload_scene(const render::RenderScene& scene) {
    Impl& s = *impl_;
    set_assumed_state(s.gl);
    const GlApi& gl = s.gl;

    // --- validate everything first: a refusal changes nothing (L6) ------------
    // The scene uploaded before still draws after a refused one.
    for (size_t i = 0; i < scene.meshes.size(); ++i) {
        const render::MeshData& src = scene.meshes[i];
        if (src.positions.size() != src.normals.size()) {
            return std::unexpected(Error{Code::invalid_argument,
                                         "GlRenderer::upload_scene: mesh " + std::to_string(i) +
                                             " has " + std::to_string(src.positions.size()) +
                                             " positions and " + std::to_string(src.normals.size()) +
                                             " normals"});
        }
    }
    // O168 and slice C: every material held to what the renderers can draw by the ONE validator the CPU's draw calls (a pattern kind or field, a pbr outside its range), refused by name before anything is uploaded;
    // the words are the CPU's own after this renderer's prefix.
    if (Result<void> valid = render::validate_material_surfaces(scene.materials); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::upload_scene: " + valid.error().context});
    }
    if (scene.planar_texture.has_value()) {
        if (Result<void> valid = render::validate_planar_texture(*scene.planar_texture); !valid) {
            return std::unexpected(Error{valid.error().code, "GlRenderer::upload_scene: " + valid.error().context});
        }
    } else {
        for (const std::vector<render::DrawItem>* items : {&scene.statics, &scene.dynamics}) {
            for (size_t i = 0; i < items->size(); ++i) {
                if ((*items)[i].planar_textured) {
                    return std::unexpected(Error{Code::invalid_argument, std::string("GlRenderer::upload_scene: ") + (items == &scene.statics ? "statics[" : "dynamics[") +
                                                                             std::to_string(i) + "] asks for the planar texture, which the scene does not have"});
                }
            }
        }
    }
    if (Result<void> layers = check_item_layers(scene, "GlRenderer::upload_scene"); !layers) {
        return layers;
    }
    if (scene.static_shadow.has_value()) {
        // A map whose depth array is not size x size cannot be sampled (the
        // CPU would read past it). Refused, never drawn unshadowed in
        // silence. A size-0 map is a valid empty one: the CPU leaves every
        // pixel lit, and so does GL.
        const render::ShadowMap& map = *scene.static_shadow;
        if (map.depth.size() != static_cast<size_t>(map.size) * map.size) {
            return std::unexpected(Error{Code::invalid_argument,
                                         "GlRenderer::upload_scene: the static shadow map has " +
                                             std::to_string(map.depth.size()) + " texels for size " +
                                             std::to_string(map.size) + ", not size x size"});
        }
        // Refused, not degraded: dynamic shadows draw into R32F.
        if (map.size > 0u && !s.r32f_renderable) {
            return std::unexpected(Error{Code::unavailable,
                                         "GlRenderer::upload_scene: this driver cannot render to an R32F texture, "
                                         "which the shadows of dynamic bodies need"});
        }
    }

    // CSG subtrees' SDF programs, every one end to end, each with only the
    // transforms its leaves use (pack_csg_subtree()).
    std::vector<SdfNode> nodes;
    std::vector<SdfTransform> transforms;
    std::vector<GpuCsgSubtree> subtrees;
    std::vector<uint32_t> renumbered;
    subtrees.reserve(scene.csg_subtrees.size());
    for (size_t i = 0; i < scene.csg_subtrees.size(); ++i) {
        const render::CsgSubtree& sub = scene.csg_subtrees[i];
        const std::string which = "GlRenderer::upload_scene: CSG subtree " + std::to_string(i);
        if (Result<void> ok = check_csg_subtree(scene, i, "GlRenderer::upload_scene"); !ok) {
            return std::unexpected(ok.error());
        }
        const std::optional<GpuCsgSubtree> g = pack_csg_subtree(sub, nodes, transforms, renumbered);
        if (!g) {  // validate() checked every leaf's transform, so this is not reached
            return std::unexpected(Error{Code::invalid_argument, which + " names a transform past its table"});
        }
        subtrees.push_back(*g);
    }
    if (nodes.empty()) nodes.emplace_back();  // a bound buffer always has storage
    if (transforms.empty()) transforms.emplace_back();
    const size_t node_bytes = nodes.size() * sizeof(SdfNode);
    const size_t transform_bytes = transforms.size() * sizeof(SdfTransform);
    if (node_bytes > s.max_storage_block_bytes || transform_bytes > s.max_storage_block_bytes) {
        return std::unexpected(Error{Code::capacity_exceeded,
                                     "GlRenderer::upload_scene: the CSG programs need " +
                                         std::to_string(std::max(node_bytes, transform_bytes)) +
                                         " bytes in one storage block; this driver's limit is " +
                                         std::to_string(s.max_storage_block_bytes) +
                                         " (GL_MAX_SHADER_STORAGE_BLOCK_SIZE)"});
    }

    // --- then upload -------------------------------------------------------------
    // Geometry uploads ONCE per mesh and lives until the mesh set changes --
    // v1's `if (meshComponent.VAO == 0)` branch, and the reason a frame costs
    // nothing per vertex.
    for (GpuMesh& m : s.meshes) {
        if (m.ebo != 0) gl.DeleteBuffers(1, &m.ebo);
        if (m.vbo_nrm != 0) gl.DeleteBuffers(1, &m.vbo_nrm);
        if (m.vbo_pos != 0) gl.DeleteBuffers(1, &m.vbo_pos);
        if (m.vao != 0) gl.DeleteVertexArrays(1, &m.vao);
    }
    s.meshes.clear();
    s.meshes.resize(scene.meshes.size());

    for (size_t i = 0; i < scene.meshes.size(); ++i) {
        const render::MeshData& src = scene.meshes[i];
        GpuMesh& dst = s.meshes[i];

        gl.GenVertexArrays(1, &dst.vao);
        gl.BindVertexArray(dst.vao);

        gl.GenBuffers(1, &dst.vbo_pos);
        gl.BindBuffer(GL_ARRAY_BUFFER, dst.vbo_pos);
        gl.BufferData(GL_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(src.positions.size() * sizeof(glm::vec3)),
                     src.positions.data(), GL_STATIC_DRAW);
        gl.EnableVertexAttribArray(0);
        gl.VertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);

        gl.GenBuffers(1, &dst.vbo_nrm);
        gl.BindBuffer(GL_ARRAY_BUFFER, dst.vbo_nrm);
        gl.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(src.normals.size() * sizeof(glm::vec3)),
                     src.normals.data(), GL_STATIC_DRAW);
        gl.EnableVertexAttribArray(1);
        gl.VertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(glm::vec3), nullptr);

        gl.GenBuffers(1, &dst.ebo);
        gl.BindBuffer(GL_ELEMENT_ARRAY_BUFFER, dst.ebo);
        gl.BufferData(GL_ELEMENT_ARRAY_BUFFER,
                     static_cast<GLsizeiptr>(src.indices.size() * sizeof(uint32_t)),
                     src.indices.data(), GL_STATIC_DRAW);

        gl.BindVertexArray(0);

        dst.index_count = static_cast<uint32_t>(src.indices.size());
        dst.submesh_first_index = src.submesh_first_index;
        dst.submesh_index_count = src.submesh_index_count;
        dst.submesh_material = src.submesh_material;

        // A mesh with no declared submeshes is ONE submesh covering everything,
        // material 0. Stated here rather than special-cased at draw time, so
        // the draw loop has exactly one shape.
        if (dst.submesh_first_index.empty()) {
            dst.submesh_first_index = {0u};
            dst.submesh_index_count = {dst.index_count};
            dst.submesh_material = {0u};
        }
    }

    // The scene's palette, uploaded with the geometry: it changes with the
    // scene, not with the frame.
    s.gpu_materials.clear();
    s.gpu_materials.reserve(scene.materials.empty() ? 1u : scene.materials.size());
    s.gpu_patterns.clear();
    for (const render::Material& m : scene.materials) {
        GpuMaterial g;
        g.base_color = m.base_color;
        g.shading = m.shading;
        if (m.pbr) {
            g.metallic = m.pbr->metallic;
            g.roughness = m.pbr->roughness;
        }
        s.gpu_materials.push_back(g);
        GpuPattern pattern;
        if (m.pattern) {
            pattern.colour_a = glm::vec4(m.pattern->colour_a, 1.0f);
            pattern.colour_b = glm::vec4(m.pattern->colour_b, 1.0f);
            pattern.kind = static_cast<uint32_t>(m.pattern->kind);
            pattern.seed = m.pattern->seed;
            pattern.axis = m.pattern->axis;
            pattern.inv_scale = 1.0f / m.pattern->scale_m;  // the CPU's own division: the same float on both sides
            pattern.scale = m.pattern->scale_m;
            pattern.contrast = m.pattern->contrast;
        }
        s.gpu_patterns.push_back(pattern);
    }
    if (s.gpu_materials.empty()) {
        s.gpu_materials.push_back(GpuMaterial{});  // index 0 is always valid
        s.gpu_patterns.push_back(GpuPattern{});
    }
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_patterns);
    gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(s.gpu_patterns.size() * sizeof(GpuPattern)), s.gpu_patterns.data(), GL_STATIC_DRAW);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_materials);
    gl.BufferData(GL_SHADER_STORAGE_BUFFER,
                 static_cast<GLsizeiptr>(s.gpu_materials.size() * sizeof(GpuMaterial)),
                 s.gpu_materials.data(), GL_STATIC_DRAW);
    s.materials_capacity = s.gpu_materials.size();

    // SP-4: the planar texture, RGB8 as the CPU holds it, widened to RGBA8 (an RGB8 row is not 4-byte aligned in general). Its absence clears the flag the draw reads.
    s.planar_loaded = scene.planar_texture.has_value();
    if (s.planar_loaded) {
        const render::PlanarTexture& t = *scene.planar_texture;
        std::vector<uint8_t> rgba(static_cast<size_t>(t.width) * t.height * 4u, 255u);
        for (size_t p = 0; p < static_cast<size_t>(t.width) * t.height; ++p) {
            rgba[p * 4u] = t.rgb[p * 3u];
            rgba[p * 4u + 1u] = t.rgb[p * 3u + 1u];
            rgba[p * 4u + 2u] = t.rgb[p * 3u + 2u];
        }
        gl.BindTexture(GL_TEXTURE_2D, s.planar_tex);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        gl.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, static_cast<GLsizei>(t.width), static_cast<GLsizei>(t.height), 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
        gl.BindTexture(GL_TEXTURE_2D, 0);
        s.planar_extent = glm::vec4(t.x_min, t.x_max, t.z_min, t.z_max);
    }

    s.csg_subtrees = std::move(subtrees);
    s.csg_nodes_uploaded = nodes;
    s.csg_transforms_uploaded = transforms;
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_csg_nodes);
    gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(node_bytes), nodes.data(), GL_STATIC_DRAW);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_csg_transforms);
    gl.BufferData(GL_SHADER_STORAGE_BUFFER, static_cast<GLsizeiptr>(transform_bytes), transforms.data(),
                  GL_STATIC_DRAW);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    // The sun's shadow map, as the CPU built it: static shadows then come
    // from the same data on both paths. The working copy stays attached to
    // `shadow_fbo` (create()), for the frames that add dynamic casters.
    s.shadow_size = 0;
    if (scene.static_shadow.has_value() && scene.static_shadow->size > 0u) {
        const render::ShadowMap& map = *scene.static_shadow;
        const auto size = static_cast<GLsizei>(map.size);
        for (const GLuint tex : {s.shadow_static_tex, s.shadow_work_tex}) {
            gl.BindTexture(GL_TEXTURE_2D, tex);
            gl.TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, size, size, 0, GL_RED, GL_FLOAT,
                          tex == s.shadow_static_tex ? map.depth.data() : nullptr);
            // One level, so the minifying filter must not ask for mipmaps.
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        }
        gl.BindTexture(GL_TEXTURE_2D, 0);
        s.shadow_size = map.size;
        s.shadow_light_view_proj = map.light_view_proj;
        s.shadow_slack = render::shadow_tap_slack(map);
    }

    return {};
}

Result<GlRenderer::CsgUpdateReport> GlRenderer::update_csg_subtrees(const render::RenderScene& scene) {
    Impl& s = *impl_;
    const GlApi& gl = s.gl;
    constexpr const char* kWho = "GlRenderer::update_csg_subtrees";
    const auto layout = [&](const std::string& what) {
        return std::unexpected(Error{Code::invalid_argument, std::string(kWho) + ": " + what +
                                                                 ": the uploaded layout would change -- call upload_scene()"});
    };
    // --- validate and pack everything first: a refusal changes nothing (L6) ---------
    if (scene.meshes.size() != s.meshes.size()) {
        return layout("this scene has " + std::to_string(scene.meshes.size()) + " meshes but " + std::to_string(s.meshes.size()) + " are uploaded");
    }
    if (std::max<size_t>(scene.materials.size(), 1u) != s.gpu_materials.size()) {
        return layout("this scene has " + std::to_string(scene.materials.size()) + " materials but " + std::to_string(s.gpu_materials.size()) +
                      " are uploaded");
    }
    if (scene.csg_subtrees.size() != s.csg_subtrees.size()) {
        return layout("this scene has " + std::to_string(scene.csg_subtrees.size()) + " CSG subtrees but " + std::to_string(s.csg_subtrees.size()) +
                      " are uploaded");
    }
    std::vector<SdfNode> nodes;
    std::vector<SdfTransform> transforms;
    std::vector<GpuCsgSubtree> subtrees;
    std::vector<uint32_t> renumbered;
    subtrees.reserve(scene.csg_subtrees.size());
    for (size_t i = 0; i < scene.csg_subtrees.size(); ++i) {
        const render::CsgSubtree& sub = scene.csg_subtrees[i];
        const GpuCsgSubtree& up = s.csg_subtrees[i];
        if (sub.program.nodes.size() != up.node_count) {
            return layout("CSG subtree " + std::to_string(i) + " has " + std::to_string(sub.program.nodes.size()) + " nodes but " +
                          std::to_string(up.node_count) + " are uploaded");
        }
        if (Result<void> ok = check_csg_subtree(scene, i, kWho); !ok) {
            return std::unexpected(ok.error());
        }
        const std::optional<GpuCsgSubtree> g = pack_csg_subtree(sub, nodes, transforms, renumbered);
        if (!g) {  // check_csg_subtree() validated every leaf's transform, so this is not reached
            return std::unexpected(Error{Code::invalid_argument, std::string(kWho) + ": CSG subtree " + std::to_string(i) + " names a transform past its table"});
        }
        if (g->node_base != up.node_base || g->transform_base != up.transform_base || g->transform_count != up.transform_count) {
            return layout("CSG subtree " + std::to_string(i) + " marches " + std::to_string(g->transform_count) + " transforms but " +
                          std::to_string(up.transform_count) + " are uploaded");
        }
        subtrees.push_back(*g);
    }
    if (nodes.empty()) nodes.emplace_back();  // as upload_scene(): a bound buffer always has storage
    if (transforms.empty()) transforms.emplace_back();
    if (nodes.size() != s.csg_nodes_uploaded.size() || transforms.size() != s.csg_transforms_uploaded.size()) {
        return layout("the tables' sizes differ from the uploaded ones");
    }

    // --- then compare with the host copy of the upload and write what changed -------
    CsgUpdateReport report;
    const auto changed_range = [](const auto& now, const auto& uploaded, uint32_t& count) {
        size_t first = now.size(), last = 0;
        count = 0;
        for (size_t k = 0; k < now.size(); ++k) {
            if (std::memcmp(&now[k], &uploaded[k], sizeof(now[k])) == 0) continue;
            ++count;
            first = std::min(first, k);
            last = k;
        }
        return std::pair<size_t, size_t>{first, last};
    };
    const auto [node_first, node_last] = changed_range(nodes, s.csg_nodes_uploaded, report.nodes_written);
    const auto [transform_first, transform_last] = changed_range(transforms, s.csg_transforms_uploaded, report.transforms_written);
    for (size_t i = 0; i < subtrees.size(); ++i) {
        const bool same_box = std::memcmp(&subtrees[i].bounds.min, &s.csg_subtrees[i].bounds.min, sizeof(glm::vec3)) == 0 &&
                              std::memcmp(&subtrees[i].bounds.max, &s.csg_subtrees[i].bounds.max, sizeof(glm::vec3)) == 0;
        if (!same_box) ++report.boxes_changed;
    }
    if (report.nodes_written > 0u) {
        gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_csg_nodes);
        gl.BufferSubData(GL_SHADER_STORAGE_BUFFER, static_cast<GLintptr>(node_first * sizeof(SdfNode)),
                         static_cast<GLsizeiptr>((node_last - node_first + 1u) * sizeof(SdfNode)), nodes.data() + node_first);
    }
    if (report.transforms_written > 0u) {
        gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, s.ssbo_csg_transforms);
        gl.BufferSubData(GL_SHADER_STORAGE_BUFFER, static_cast<GLintptr>(transform_first * sizeof(SdfTransform)),
                         static_cast<GLsizeiptr>((transform_last - transform_first + 1u) * sizeof(SdfTransform)), transforms.data() + transform_first);
    }
    if (report.nodes_written > 0u || report.transforms_written > 0u) gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
    s.csg_subtrees = std::move(subtrees);
    s.csg_nodes_uploaded = std::move(nodes);
    s.csg_transforms_uploaded = std::move(transforms);
    return report;
}

Result<void> GlRenderer::draw(const render::RenderScene& scene, const render::Camera& camera,
                              const render::RenderOptions& options, uint32_t width,
                              uint32_t height) {
    Impl& s = *impl_;
    const GlApi& gl = s.gl;
    set_assumed_state(gl);

    // L6: GL has no ray-marcher, and drawing a raster frame instead would be
    // a different technique under the same name.
    if (options.mode == render::DrawMode::raymarch) {
        return std::unexpected(Error{Code::unavailable,
                                     "GlRenderer::draw: raymarch is a CPU technique (render/raymarch.hpp); "
                                     "draw it with render::render()"});
    }
    // L6: a sensor mode draws the geometry as data (N13), refused as the CPU
    // refuses it (sensor_mode_refusal(), one rule). And a multisampled target
    // would blend its values at every edge into values no surface has.
    const bool sensor = render::is_sensor_mode(options.mode);
    if (sensor) {
        if (Result<void> valid = render::sensor_mode_refusal(scene, options); !valid) {
            return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
        }
        GLint samples = 0;
        gl.GetIntegerv(GL_SAMPLES, &samples);
        if (samples > 1) {
            return std::unexpected(Error{
                Code::invalid_argument,
                "GlRenderer::draw: " + std::string(render::sensor_mode_name(options.mode)) +
                    " draws data, which a multisampled target (" + std::to_string(samples) +
                    " samples) would blend at every edge; draw it into a single-sample target"});
        }
    }
    // L6: GL marches one flow layer per frame; a frame with fewer would be a
    // different picture under the same scene.
    // 7g: the flow programs compile in the background when asked; until
    // they are done a flow layer is refused, not dropped (L6).
    if (!scene.flow_layers.empty() && !flow_ready()) {
        if (s.flow_failed) return std::unexpected(s.flow_error);
        return std::unexpected(Error{Code::unavailable, "GlRenderer::draw: the flow shaders are still compiling "
                                                        "(flow_ready()); say so and draw the frame again"});
    }
    if (scene.flow_layers.size() > 1u) {
        return std::unexpected(Error{Code::unavailable, "GlRenderer::draw: GL marches one flow layer per frame, and "
                                                        "this scene has " +
                                                            std::to_string(scene.flow_layers.size()) +
                                                            "; draw them with render::render()"});
    }
    // The flow inputs GL draws, validated before any pixel, as render() does.
    if (Result<void> valid = render::validate_line_options(options); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    if (Result<void> valid = render::validate_flow_line_budget(scene.flow_polylines); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    if (Result<void> valid = render::validate_flow_polyline_layers(scene.flow_polylines); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    for (size_t i = 0; i < scene.flow_polylines.size(); ++i) {
        if (Result<void> valid = render::validate_flow_line_draw(scene.flow_polylines[i], scene.flow_line_style, options.ui_scale); !valid) {
            return std::unexpected(Error{valid.error().code, "GlRenderer::draw: flow polyline " + std::to_string(i) +
                                                                 ": " + valid.error().context});
        }
    }
    if (Result<void> valid = render::validate_hud(scene.hud); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    if (Result<void> valid = render::validate_sprite_budget(scene.sprites); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    if (Result<void> valid = render::validate_flow_points(scene.flow_points); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    if (Result<void> valid = render::validate_flow_line_style(scene.flow_line_style); !valid) {
        return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
    }
    GLint max_3d = 0;
    gl.GetIntegerv(GL_MAX_3D_TEXTURE_SIZE, &max_3d);
    const auto fits_3d = [max_3d](const FlowVolumeHeader& h) {
        return std::max(h.nx, std::max(h.ny, h.nz)) <= static_cast<uint32_t>(std::max(max_3d, 0));
    };
    const auto too_big = [max_3d](const char* what, const FlowVolumeHeader& h) {
        return std::unexpected(Error{Code::unavailable, std::string("GlRenderer::draw: ") + what + " is " +
                                                            std::to_string(h.nx) + "x" + std::to_string(h.ny) + "x" +
                                                            std::to_string(h.nz) +
                                                            " cells, past this device's 3D texture size " +
                                                            std::to_string(max_3d)});
    };
    if (scene.flow_surface_colouring) {
        if (Result<void> valid = render::validate_flow_surface_colouring(*scene.flow_surface_colouring); !valid) {
            return std::unexpected(Error{valid.error().code, "GlRenderer::draw: " + valid.error().context});
        }
        const FlowVolumeHeader& h = scene.flow_surface_colouring->volume->header;
        if (!fits_3d(h)) return too_big("the surface colouring's volume", h);
    }
    if (!scene.flow_layers.empty()) {
        if (Result<void> valid = render::validate_flow_layer(scene.flow_layers[0]); !valid) {
            return std::unexpected(Error{valid.error().code, "GlRenderer::draw: flow layer: " + valid.error().context});
        }
        const FlowVolumeHeader& h = scene.flow_layers[0].volume->header;
        if (!fits_3d(h)) return too_big("the flow layer's volume", h);
    }
    // A reuse of the flow textures, checked against the volume when asked
    // (CreateOptions::verify_cached_volumes, on in debug builds): a write
    // that kept its generation would draw the old halves, silently (L6).
    if (s.verify_cached_volumes) {
        const FlowVolume* readers[] = {
            scene.flow_surface_colouring ? scene.flow_surface_colouring->volume : nullptr,
            scene.flow_layers.empty() ? nullptr : scene.flow_layers[0].volume};
        for (const FlowVolume* volume : readers) {
            if (volume == nullptr || !s.flow_textures_hold(*volume)) continue;
            if (volume->v != s.flow_tex_v_copy || volume->s != s.flow_tex_s_copy) {
                return std::unexpected(Error{
                    Code::invalid_argument,
                    "GlRenderer::draw: the flow volume of generation " + std::to_string(volume->generation) +
                        " is not the one uploaded under it: a write to its halves kept its generation; set "
                        "FlowVolume::generation to next_flow_generation() or 0 after any write "
                        "(core/flow_volume.hpp)"});
            }
        }
    }
    if (s.meshes.size() != scene.meshes.size()) {
        return std::unexpected(Error{Code::invalid_argument,
                                     "GlRenderer::draw: this scene has " +
                                         std::to_string(scene.meshes.size()) +
                                         " meshes but " + std::to_string(s.meshes.size()) +
                                         " are uploaded -- call upload_scene() first"});
    }
    if (s.csg_subtrees.size() != scene.csg_subtrees.size()) {
        return std::unexpected(Error{Code::invalid_argument,
                                     "GlRenderer::draw: this scene has " + std::to_string(scene.csg_subtrees.size()) +
                                         " CSG subtrees but " + std::to_string(s.csg_subtrees.size()) +
                                         " are uploaded -- call upload_scene() first"});
    }
    // GL marches a subtree from what upload_scene() copied, but takes its box
    // from this scene. One moved or edited since -- render_parts poses a part
    // into its program -- would march at its old pose inside its new box:
    // clipped, or gone. So each is packed again and compared with the upload,
    // byte for byte: its nodes, the transforms its leaves use, and its box
    // (L6). A frame pays a subtree's nodes, at most kMaxCsgSubtreeNodes.
    for (size_t i = 0; i < scene.csg_subtrees.size(); ++i) {
        const render::CsgSubtree& sub = scene.csg_subtrees[i];
        const GpuCsgSubtree& up = s.csg_subtrees[i];
        s.csg_nodes_now.clear();
        s.csg_transforms_now.clear();
        const std::optional<GpuCsgSubtree> now =
            sub.draw_item < scene.statics.size()
                ? pack_csg_subtree(sub, s.csg_nodes_now, s.csg_transforms_now, s.csg_renumbered)
                : std::nullopt;
        const bool same_program = now && now->node_count == up.node_count &&
                                  now->transform_count == up.transform_count &&
                                  same_as_uploaded(s.csg_nodes_now, s.csg_nodes_uploaded, up.node_base) &&
                                  same_as_uploaded(s.csg_transforms_now, s.csg_transforms_uploaded, up.transform_base);
        const bool same_box = std::memcmp(&sub.bounds.min, &up.bounds.min, sizeof(glm::vec3)) == 0 &&
                              std::memcmp(&sub.bounds.max, &up.bounds.max, sizeof(glm::vec3)) == 0;
        if (!same_program || !same_box) {
            const std::string what = !now            ? " is not the one uploaded"
                                     : !same_program ? "'s program (its nodes, or the transforms it marches) is not "
                                                       "the one uploaded"
                                                     : "'s box is not the one uploaded";
            return std::unexpected(Error{Code::invalid_argument,
                                         "GlRenderer::draw: CSG subtree " + std::to_string(i) + what +
                                             ": moved or edited since upload_scene() -- upload this scene again"});
        }
    }
    if (width == 0u || height == 0u) {
        return std::unexpected(Error{Code::invalid_argument, "GlRenderer::draw: zero framebuffer size"});
    }
    // The prop layer: a bad layer (edited since upload) is refused before any pixel, whatever the mask.
    if (Result<void> layers = check_item_layers(scene, "GlRenderer::draw"); !layers) {
        return layers;
    }
    // A malformed field layer is refused before any state changes (L6).
    for (const render::FieldLayer& layer : scene.field_layers) {
        if (Result<void> valid = render::validate_field_layer(layer); !valid) {
            return valid;
        }
    }
    const bool shaded = options.mode == render::DrawMode::shaded;
    const bool wireframe = options.mode == render::DrawMode::wireframe;
    // As raster_cpu decides: shaded and velocity frames march each CSG
    // subtree and leave its mesh out; wireframe draws the mesh (RS3).
    const bool march_csg =
        (shaded || options.mode == render::DrawMode::velocity || sensor) && !scene.csg_subtrees.empty();
    s.static_marched.assign(scene.statics.size(), 0u);
    if (march_csg) {
        for (const render::CsgSubtree& sub : scene.csg_subtrees) {
            s.static_marched[sub.draw_item] = 1u;  // in range: checked above
        }
    }

    // --- group by mesh_index. This IS the mechanism. -----------------------
    const size_t mesh_count = s.meshes.size();
    // RND-11: a see-through item is in no batch (so no instanced shadow caster draws it either): shaded frames draw
    // it in the sorted tail after the batches, velocity and the sensor modes not at all, wireframe as any item.
    const bool flagged_out = !wireframe;
    s.batch_count.assign(mesh_count, 0u);
    for (size_t i = 0; i < scene.statics.size(); ++i) {
        const render::DrawItem& d = scene.statics[i];
        if (d.mesh_index < mesh_count && s.static_marched[i] == 0u && !(flagged_out && d.see_through) && render::layer_drawn(d.layer, options.layer_mask)) {
            ++s.batch_count[d.mesh_index];
        }
    }
    s.batch_static.assign(s.batch_count.begin(), s.batch_count.end());
    for (const render::DrawItem& d : scene.dynamics) {
        if (d.mesh_index < mesh_count && !(flagged_out && d.see_through) && render::layer_drawn(d.layer, options.layer_mask)) ++s.batch_count[d.mesh_index];
    }
    s.batch_base.assign(mesh_count, 0u);
    uint32_t running = 0;
    for (size_t i = 0; i < mesh_count; ++i) {
        s.batch_base[i] = running;
        running += s.batch_count[i];
    }
    // The tail: the see-through items, farther first (render::see_through_order, shared with raster_cpu).
    std::vector<uint32_t> see_order;
    if (shaded) {
        see_order = render::see_through_order(scene, camera);
        // The prop layer: a masked see-through item is absent from the tail.
        std::erase_if(see_order, [&](uint32_t at_item) {
            const render::DrawItem& d = at_item < scene.statics.size() ? scene.statics[at_item] : scene.dynamics[at_item - scene.statics.size()];
            return !render::layer_drawn(d.layer, options.layer_mask);
        });
    }
    const uint32_t total_instances = running + static_cast<uint32_t>(see_order.size());

    s.instance_transforms.assign(total_instances, glm::mat4(1.0f));
    s.instance_overrides.assign(total_instances, render::kNoMaterial);
    s.instance_speeds.assign(total_instances, 0.0f);
    s.instance_walls.assign(total_instances, 0u);
    s.instance_planar.assign(total_instances, 0u);
    s.instance_segments.assign(total_instances, 0u);
    const bool sensor_segments = options.mode == render::DrawMode::segmentation;
    std::vector<uint32_t> cursor(s.batch_base.begin(), s.batch_base.end());
    const auto place = [&](const render::DrawItem& d) {
        if (d.mesh_index >= mesh_count || (flagged_out && d.see_through) || !render::layer_drawn(d.layer, options.layer_mask)) return;
        const uint32_t at = cursor[d.mesh_index]++;
        s.instance_transforms[at] = d.local_to_world;
        s.instance_overrides[at] = d.material_override;
        s.instance_speeds[at] = d.speed_mps;
        s.instance_walls[at] = d.flow_wall ? std::bit_cast<uint32_t>(d.flow_gain) : 0u;
        s.instance_planar[at] = d.planar_textured ? 1u : 0u;
        if (sensor_segments) {
            s.instance_segments[at] = pack_rgb8(render::item_segment_colour(scene, d, options.segment_by));
        }
    };
    for (size_t i = 0; i < scene.statics.size(); ++i) {
        if (s.static_marched[i] == 0u) place(scene.statics[i]);
    }
    for (const render::DrawItem& d : scene.dynamics) place(d);
    for (size_t j = 0; j < see_order.size(); ++j) {
        const size_t at_item = see_order[j];
        const render::DrawItem& d =
            at_item < scene.statics.size() ? scene.statics[at_item] : scene.dynamics[at_item - scene.statics.size()];
        const uint32_t at = running + static_cast<uint32_t>(j);
        s.instance_transforms[at] = d.local_to_world;
        s.instance_overrides[at] = d.material_override;
    }

    // --- ground planes: per frame, because is_front depends on the camera --
    // raster_cpu's own precompute: shaded mode only (SR-22), each plane's
    // colour shaded once by shade_vertex_color(), and "is the camera above
    // it" decided in double.
    s.gpu_planes.clear();
    if ((shaded || sensor) && !scene.materials.empty()) {
        for (const render::GroundPlane& gp : scene.ground_planes) {
            GpuGroundPlane g;
            g.normal = gp.normal;
            g.offset = gp.offset;
            const uint32_t mi = gp.material < scene.materials.size() ? gp.material : 0u;
            const render::Material& ground_material = scene.materials[mi];
            const bool patterned_ground = shaded && ground_material.shading == 0u && ground_material.pattern.has_value() && ground_material.pattern->kind != render::PatternKind::none;
            render::Material white_ground = ground_material;
            if (patterned_ground) {
                white_ground.base_color = glm::vec4(1.0f, 1.0f, 1.0f, ground_material.base_color.a);
                g.pattern_slot = mi;
            }
            const render::ShadedColor shade = render::shade_vertex_color(patterned_ground ? white_ground : ground_material, scene.lighting, gp.normal);
            g.color = shade.combined;
            g.sun = shade.sun;
            if (shaded && ground_material.shading == 0u && ground_material.pbr.has_value()) {
                // slice C: the shader lights a pbr ground per pixel, so it gets the material's own colour (a pattern, if any, replaces it per pixel) and no host-shaded sun term
                g.metallic = ground_material.pbr->metallic;
                g.roughness = ground_material.pbr->roughness;
                g.color = glm::vec3(ground_material.base_color);
                g.sun = glm::vec3(0.0f);
            }
            const double n_dot_cam = static_cast<double>(gp.normal.x) * camera.position.x +
                                     static_cast<double>(gp.normal.y) * camera.position.y +
                                     static_cast<double>(gp.normal.z) * camera.position.z;
            g.is_front = n_dot_cam > static_cast<double>(gp.offset) ? 1u : 0u;
            render::ground_plane_basis(gp.normal, g.grid_u, g.grid_v);
            if (options.mode == render::DrawMode::segmentation) {  // the sensor branch reads color as the label's
                const render::Rgb8 c = gp.label < scene.labels.size()
                                           ? render::segment_colour(scene.labels[gp.label])
                                           : render::kUnlabelledColour;
                g.color = glm::vec3(c[0], c[1], c[2]) / 255.0f;
            }
            s.gpu_planes.push_back(g);
        }
    }
    const auto plane_count = static_cast<GLuint>(s.gpu_planes.size());
    if (s.gpu_planes.empty()) {
        s.gpu_planes.emplace_back();  // a bound buffer always has storage; uPlaneCount says 0
    }

    // --- buffers: allocate once, then write in place -----------------------
    upload_in_place(gl, s.ssbo_transforms, s.transforms_capacity, s.instance_transforms);
    upload_in_place(gl, s.ssbo_overrides, s.overrides_capacity, s.instance_overrides);
    upload_in_place(gl, s.ssbo_speeds, s.speeds_capacity, s.instance_speeds);
    upload_in_place(gl, s.ssbo_segments, s.segments_capacity, s.instance_segments);
    upload_in_place(gl, s.ssbo_walls, s.walls_capacity, s.instance_walls);
    upload_in_place(gl, s.ssbo_planar, s.planar_capacity, s.instance_planar);
    upload_in_place(gl, s.ssbo_planes, s.planes_capacity, s.gpu_planes);
    gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);

    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, s.ssbo_transforms);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 1, s.ssbo_overrides);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 2, s.ssbo_materials);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 3, s.ssbo_planes);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 4, s.ssbo_speeds);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 8, s.ssbo_segments);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 5, s.ssbo_walls);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 12, s.ssbo_planar);
    gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 13, s.ssbo_patterns);

    // --- camera ------------------------------------------------------------
    // The engine's camera space is right-handed with forward = -Z
    // (raster_cpu.cpp states it), which is glm's convention, so the view is the
    // inverse of the camera's own rigid transform with no axis fixup.
    const glm::mat4 cam_to_world =
        glm::translate(glm::mat4(1.0f), camera.position) * glm::mat4_cast(camera.orientation);
    const glm::mat4 view = glm::inverse(cam_to_world);
    const float aspect = static_cast<float>(width) / static_cast<float>(height);
    const glm::mat4 proj =
        glm::perspective(camera.fov_y_radians, aspect, camera.near_plane, camera.far_plane);
    const glm::mat4 view_proj = proj * view;
    // raster_cpu's horizon term is shaded-mode only, on the ground and on meshes.
    const float horizon_strength = shaded ? options.horizon_blend_strength : 0.0f;
    const render::Lighting& light = scene.lighting;

    // --- shadows -----------------------------------------------------------
    // As raster_cpu decides: shaded mode, shadows asked for, and a map. With
    // dynamic casters, copy the static map and draw them into the copy, so
    // the static casters' texels stay the CPU's own.
    const bool shadows = options.shadows && shaded && s.shadow_size > 0u;
    GLuint shadow_tex = s.shadow_static_tex;
    // The prop layer: a frame whose mask hides a layered static caster cannot read the uploaded map (it holds that caster's shadow). The CPU builds the map without it, as render() does, into the
    // working texture, which then serves as the static base this frame; the uploaded map is never touched, so the next frame that hides nothing reads it again.
    bool masked_static = false;
    if (shadows) {
        for (const render::DrawItem& d : scene.statics) {
            if (d.layer.has_value() && d.casts_shadow && !d.see_through && !render::layer_drawn(d.layer, options.layer_mask)) {
                masked_static = true;
                break;
            }
        }
    }
    if (masked_static) {
        Result<render::ShadowMap> rebuilt = render::build_static_shadow_map(scene, s.shadow_size, options.layer_mask);
        if (!rebuilt) return std::unexpected(Error{rebuilt.error().code, "GlRenderer::draw: " + rebuilt.error().context});
        gl.BindTexture(GL_TEXTURE_2D, s.shadow_work_tex);
        gl.TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, static_cast<GLsizei>(s.shadow_size), static_cast<GLsizei>(s.shadow_size), 0, GL_RED, GL_FLOAT, rebuilt->depth.data());
        gl.BindTexture(GL_TEXTURE_2D, 0);
        shadow_tex = s.shadow_work_tex;
    }
    uint32_t dynamic_instances = 0;
    for (size_t i = 0; i < mesh_count; ++i) {
        dynamic_instances += s.batch_count[i] - s.batch_static[i];
    }
    // The dynamic casters' own map (rendering/soft-shadows, RND-10), fitted exactly as raster_cpu fits it, or none
    // (dynamic_shadow_size 0, or bodies so spread out it would be no finer than the world's): then they are folded
    // into a copy of the static map, as before.
    std::optional<render::ShadowMap> focus;
    if (shadows && dynamic_instances > 0u && options.dynamic_shadow_size > 0u && scene.static_shadow.has_value()) {
        focus = render::fit_focus_shadow_map(scene, options.dynamic_shadow_size, options.shadow_filter_texels,
                                             *scene.static_shadow, nullptr, options.layer_mask);
    }
    glm::mat4 caster_view_proj = s.shadow_light_view_proj;
    if (shadows && dynamic_instances > 0u) {
        GLint prev_draw = 0, prev_read = 0;
        gl.GetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prev_draw);
        gl.GetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prev_read);
        GLsizei size = static_cast<GLsizei>(s.shadow_size);
        if (focus) {
            size = static_cast<GLsizei>(options.dynamic_shadow_size);
            if (s.focus_size != options.dynamic_shadow_size) {
                gl.BindTexture(GL_TEXTURE_2D, s.focus_tex);
                gl.TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, size, size, 0, GL_RED, GL_FLOAT, nullptr);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                gl.BindTexture(GL_TEXTURE_2D, 0);
                gl.BindFramebuffer(GL_FRAMEBUFFER, s.focus_fbo);
                gl.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s.focus_tex, 0);
                s.focus_size = options.dynamic_shadow_size;
            }
            gl.BindFramebuffer(GL_FRAMEBUFFER, s.focus_fbo);
            const GLfloat no_occluder = render::kNoOccluder;
            gl.ClearBufferfv(GL_COLOR, 0, &no_occluder);
            caster_view_proj = focus->light_view_proj;
        } else {
            if (!masked_static) {  // (a masked frame's working texture already holds the rebuilt static map)
                gl.CopyImageSubData(s.shadow_static_tex, GL_TEXTURE_2D, 0, 0, 0, 0, s.shadow_work_tex, GL_TEXTURE_2D, 0, 0,
                                    0, 0, size, size, 1);
            }
            gl.BindFramebuffer(GL_FRAMEBUFFER, s.shadow_fbo);
        }
        gl.Viewport(0, 0, size, size);
        gl.Disable(GL_DEPTH_TEST);
        gl.DepthMask(GL_FALSE);
        gl.Disable(GL_CULL_FACE);
        gl.PolygonMode(GL_FRONT_AND_BACK, GL_FILL);
        gl.Enable(GL_BLEND);
        gl.BlendEquation(GL_MAX);
        gl.Enable(GL_DEPTH_CLAMP);
        gl.UseProgram(s.caster_program);
        gl.UniformMatrix4fv(s.caster.light_view_proj, 1, GL_FALSE, glm::value_ptr(caster_view_proj));
        for (size_t i = 0; i < mesh_count; ++i) {
            const uint32_t dynamic = s.batch_count[i] - s.batch_static[i];
            if (dynamic == 0u || s.meshes[i].index_count == 0u) continue;
            gl.BindVertexArray(s.meshes[i].vao);
            gl.Uniform1ui(s.caster.instance_base, s.batch_base[i] + s.batch_static[i]);
            // Every triangle casts, whatever its submesh's material.
            gl.DrawElementsInstanced(GL_TRIANGLES, static_cast<GLsizei>(s.meshes[i].index_count), GL_UNSIGNED_INT,
                                     nullptr, static_cast<GLsizei>(dynamic));
        }
        gl.Disable(GL_DEPTH_CLAMP);
        gl.BlendEquation(GL_FUNC_ADD);
        gl.Disable(GL_BLEND);
        gl.BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prev_draw));
        gl.BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prev_read));
        shadow_tex = focus ? (masked_static ? s.shadow_work_tex : s.shadow_static_tex) : s.shadow_work_tex;
    }
    gl.ActiveTexture(GL_TEXTURE0);
    gl.BindTexture(GL_TEXTURE_2D, shadows ? shadow_tex : 0u);
    gl.ActiveTexture(GL_TEXTURE8);
    gl.BindTexture(GL_TEXTURE_2D, focus ? s.focus_tex : 0u);
    gl.ActiveTexture(GL_TEXTURE0);
    // Surface colouring (airflow plan step 7b): the volume's halves as they
    // are, and the colour maps' table. Integer and unmipmapped textures need
    // NEAREST to be complete; the shader reads them by texelFetch.
    render::PreparedTransfer flow_colours;
    if (scene.flow_surface_colouring) {
        const render::FlowSurfaceColouring& fc = *scene.flow_surface_colouring;
        const FlowVolumeHeader& h = fc.volume->header;
        s.bind_flow_volume(*fc.volume);
        gl.ActiveTexture(GL_TEXTURE3);
        gl.BindTexture(GL_TEXTURE_2D, s.flow_colour_tex);
        gl.ActiveTexture(GL_TEXTURE0);
        flow_colours = render::prepare_transfer(fc.colours, h);
    }
    if (options.mode == render::DrawMode::depth) {  // depth's colours are the same table's
        gl.ActiveTexture(GL_TEXTURE3);
        gl.BindTexture(GL_TEXTURE_2D, s.flow_colour_tex);
        gl.ActiveTexture(GL_TEXTURE0);
    }
    const auto set_flow_uniforms = [&](const Impl::FlowSurfaceUniforms& u) {
        gl.Uniform1ui(u.on, scene.flow_surface_colouring ? 1u : 0u);
        if (!scene.flow_surface_colouring) return;
        const FlowVolumeHeader& h = scene.flow_surface_colouring->volume->header;
        // raster_cpu's box and sampler, in the same float arithmetic.
        const glm::vec3 extent(static_cast<float>(h.nx), static_cast<float>(h.ny), static_cast<float>(h.nz));
        const glm::vec3 box_max = h.origin + extent * h.cell;
        gl.Uniform1ui(u.quantity, static_cast<GLuint>(flow_colours.tf.quantity));
        gl.Uniform1ui(u.colour_map, static_cast<GLuint>(flow_colours.tf.colours));
        gl.Uniform3fv(u.box_min, 1, glm::value_ptr(h.origin));
        gl.Uniform3fv(u.box_max, 1, glm::value_ptr(box_max));
        gl.Uniform3fv(u.origin, 1, glm::value_ptr(h.origin));
        gl.Uniform1f(u.inv_cell, 1.0f / h.cell);
        gl.Uniform1f(u.range_min, flow_colours.range.min);
        gl.Uniform1f(u.inv_span, flow_colours.inv_span);
        gl.Uniform1ui(u.constant, flow_colours.tf.constant_colour ? 1u : 0u);
        const glm::vec3 constant = flow_colours.tf.constant_colour.value_or(glm::vec3(0.0f));
        gl.Uniform3fv(u.constant_colour, 1, glm::value_ptr(constant));
        // RND-8, in raster_cpu's float arithmetic.
        gl.Uniform1ui(u.walls_only, scene.flow_surface_colouring->walls_only ? 1u : 0u);
        gl.Uniform1f(u.offset, scene.flow_surface_colouring->offset_cells * h.cell);
        gl.Uniform1ui(u.extrapolate, scene.flow_surface_colouring->extrapolate ? 1u : 0u);
        gl.Uniform1f(u.search, scene.flow_surface_colouring->search_cells * h.cell);
        gl.Uniform1f(u.half_cell, 0.5f * h.cell);
        gl.Uniform1ui(u.shade, scene.flow_surface_colouring->shade ? 1u : 0u);
        gl.Uniform3fv(u.sun, 1, glm::value_ptr(scene.lighting.sun_direction));
        gl.Uniform1f(u.shade_floor, spade::render::kSurfaceShadeFloor);
    };
    const glm::vec3 sensor_forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
    const auto set_sensor_uniforms = [&](const Impl::SensorUniforms& u) {
        gl.Uniform1ui(u.mode, sensor ? static_cast<GLuint>(options.mode) : 0u);
        gl.Uniform3fv(u.eye, 1, glm::value_ptr(camera.position));
        gl.Uniform3fv(u.forward, 1, glm::value_ptr(sensor_forward));
        gl.Uniform1f(u.near_m, options.depth.near_m);
        gl.Uniform1f(u.far_m, options.depth.far_m);
        gl.Uniform1ui(u.map, static_cast<GLuint>(options.depth.colours));
    };
    const auto set_shadow_uniforms = [&](const Impl::ShadowUniforms& u) {
        gl.Uniform1ui(u.enabled, shadows ? 1u : 0u);
        gl.UniformMatrix4fv(u.light_view_proj, 1, GL_FALSE, glm::value_ptr(s.shadow_light_view_proj));
        gl.Uniform1ui(u.size, s.shadow_size);
        gl.Uniform1f(u.no_occluder, render::kNoOccluder);
        gl.Uniform1f(u.bias, render::kShadowDepthBias);
        gl.Uniform1f(u.filter_texels, options.shadow_filter_texels);
        gl.Uniform1f(u.static_slack, s.shadow_slack);
        gl.Uniform1ui(u.focus_enabled, focus ? 1u : 0u);
        if (focus) {
            gl.UniformMatrix4fv(u.focus_view_proj, 1, GL_FALSE, glm::value_ptr(focus->light_view_proj));
            gl.Uniform1ui(u.focus_size, options.dynamic_shadow_size);
            gl.Uniform1f(u.focus_bias, focus->depth_bias);
            gl.Uniform1f(u.focus_slack, render::shadow_tap_slack(*focus));
        }
    };

    gl.Viewport(0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height));
    gl.DepthMask(GL_TRUE);
    gl.Clear(GL_DEPTH_BUFFER_BIT);
    gl.PolygonMode(GL_FRONT_AND_BACK, GL_FILL);

    // Every pass below writes without blending and clips in depth. Set here,
    // not assumed: the caller's state, or a dynamic-caster pass, may differ.
    gl.Disable(GL_BLEND);
    gl.Disable(GL_DEPTH_CLAMP);

    // --- background --------------------------------------------------------
    // Every pixel, before the meshes and with no depth: raster_cpu's
    // background writes no depth either, so every mesh draws over it. In a
    // sensor mode the ground takes its depth, as raster_cpu's sensor ground
    // does, so only a nearer surface draws over it.
    {
        const Impl::BackgroundUniforms& bg = s.bg;
        // raster_cpu's per-frame ray basis and its fp32 tangent (tan32).
        const glm::vec3 right = camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 up = camera.orientation * glm::vec3(0.0f, 1.0f, 0.0f);
        const glm::vec3 forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
        const auto inv_tan_half_fov =
            static_cast<float>(1.0 / render::tan32(static_cast<double>(camera.fov_y_radians) * 0.5));
        const render::GroundGridParams& grid = options.ground_grid_params;

        if (sensor) {
            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_ALWAYS);
            gl.DepthMask(GL_TRUE);
        } else {
            gl.Disable(GL_DEPTH_TEST);
            gl.DepthMask(GL_FALSE);
        }
        gl.Disable(GL_CULL_FACE);
        gl.UseProgram(s.background_program);
        set_sensor_uniforms(s.bg_sensor);
        gl.UniformMatrix4fv(s.bg_sensor_view_proj, 1, GL_FALSE, glm::value_ptr(view_proj));
        gl.Uniform3fv(bg.cam_pos, 1, glm::value_ptr(camera.position));
        gl.Uniform3fv(bg.right, 1, glm::value_ptr(right));
        gl.Uniform3fv(bg.up, 1, glm::value_ptr(up));
        gl.Uniform3fv(bg.forward, 1, glm::value_ptr(forward));
        gl.Uniform1f(bg.inv_tan_half_fov, inv_tan_half_fov);
        gl.Uniform1f(bg.aspect, aspect);
        gl.Uniform2f(bg.viewport, static_cast<float>(width), static_cast<float>(height));
        gl.Uniform1ui(bg.plane_count, plane_count);
        gl.Uniform1ui(bg.grid_enabled, (shaded && options.ground_grid) ? 1u : 0u);
        gl.Uniform3fv(bg.grid_color, 1, glm::value_ptr(grid.color));
        gl.Uniform1f(bg.grid_spacing, grid.spacing);
        gl.Uniform1f(bg.grid_half_width, grid.line_half_width);
        gl.Uniform1f(bg.grid_width_growth, grid.width_growth);
        gl.Uniform1f(bg.grid_fade_distance, grid.fade_distance);
        gl.Uniform3fv(bg.sky_zenith, 1, glm::value_ptr(light.sky_zenith));
        gl.Uniform3fv(bg.sky_horizon, 1, glm::value_ptr(light.sky_horizon));
        gl.Uniform1f(bg.horizon_strength, horizon_strength);
        gl.Uniform1f(bg.horizon_onset, options.horizon_blend_onset);
        gl.Uniform3fv(bg.sun_dir, 1, glm::value_ptr(light.sun_direction));
        gl.Uniform3fv(bg.sun_color, 1, glm::value_ptr(light.sun_color));
        gl.Uniform3fv(bg.ambient, 1, glm::value_ptr(light.ambient_color));
        gl.Uniform1f(bg.sun_intensity, light.sun_intensity);
        set_shadow_uniforms(s.bg_shadow);
        gl.BindVertexArray(s.empty_vao);
        gl.DrawArrays(GL_TRIANGLES, 0, 3);
        gl.DepthMask(GL_TRUE);
    }

    // The opaque passes: meshes, CSG subtrees and field layers. A flow layer
    // marches to their depth, so it gets them once more, depth only, first.
    uint32_t draw_calls = 0;
    const auto set_mesh_uniforms = [&]() {
        gl.UseProgram(s.program);
        gl.UniformMatrix4fv(s.u_view_proj, 1, GL_FALSE, glm::value_ptr(view_proj));
        gl.Uniform1ui(s.u_no_material, render::kNoMaterial);
        gl.Uniform3fv(s.u_sun_dir, 1, glm::value_ptr(light.sun_direction));
        gl.Uniform3fv(s.u_sun_color, 1, glm::value_ptr(light.sun_color));
        gl.Uniform3fv(s.u_ambient, 1, glm::value_ptr(light.ambient_color));
        gl.Uniform1f(s.u_sun_intensity, light.sun_intensity);
        gl.Uniform1ui(s.u_mode, static_cast<GLuint>(options.mode));
        gl.Uniform1f(s.u_velocity_scale, options.velocity_scale_mps);
        gl.Uniform1ui(s.u_planar_on, s.planar_loaded && options.mode == render::DrawMode::shaded ? 1u : 0u);
        {
            // what a ray of planar depth 1 changes by one pixel right and down: the camera's right and up axes times 2 tan(fov / 2) / height (the CPU's 2 aspect / (f W) and -2 / (f H))
            const glm::quat turn = glm::normalize(camera.orientation);
            const float pixel = static_cast<float>(2.0 * render::tan32(static_cast<double>(camera.fov_y_radians) * 0.5) / static_cast<double>(height));
            gl.Uniform3fv(s.u_pattern_step_x, 1, glm::value_ptr(turn * glm::vec3(1.0f, 0.0f, 0.0f) * pixel));
            gl.Uniform3fv(s.u_pattern_step_y, 1, glm::value_ptr(turn * glm::vec3(0.0f, 1.0f, 0.0f) * -pixel));
        }
        gl.Uniform4fv(s.u_planar_extent, 1, glm::value_ptr(s.planar_extent));
        gl.ActiveTexture(GL_TEXTURE9);
        gl.BindTexture(GL_TEXTURE_2D, s.planar_tex);
        gl.ActiveTexture(GL_TEXTURE0);
        set_shadow_uniforms(s.mesh_shadow);
        set_flow_uniforms(s.mesh_flow);
        set_sensor_uniforms(s.mesh_sensor);
        gl.Uniform3fv(s.u_cam_pos, 1, glm::value_ptr(camera.position));
        gl.Uniform3fv(s.u_sky_zenith, 1, glm::value_ptr(light.sky_zenith));
        gl.Uniform3fv(s.u_sky_horizon, 1, glm::value_ptr(light.sky_horizon));
        gl.Uniform1f(s.u_horizon_strength, horizon_strength);
        gl.Uniform1f(s.u_horizon_onset, options.horizon_blend_onset);
    };
    const auto draw_opaque = [&]() {
        // --- meshes ------------------------------------------------------------
        gl.Enable(GL_DEPTH_TEST);
        gl.DepthFunc(GL_LESS);
        if (wireframe) {
            // SR-13: wireframe culls nothing, so both windings draw the same edges.
            gl.Disable(GL_CULL_FACE);
            gl.PolygonMode(GL_FRONT_AND_BACK, GL_LINE);
        } else {
            // SR-13: shaded mode culls back faces, as raster_cpu does (velocity
            // too, through the same CPU function). Front is CCW seen from the
            // camera, the CPU's edge-function sign, so an outward-wound mesh
            // loses nothing and an inward-wound one shows its winding bug here.
            gl.Enable(GL_CULL_FACE);
            gl.CullFace(GL_BACK);
            gl.FrontFace(GL_CCW);
        }

        set_mesh_uniforms();

        for (size_t i = 0; i < mesh_count; ++i) {
            const uint32_t count = s.batch_count[i];
            if (count == 0u) continue;  // a mesh nothing instances costs nothing

            const GpuMesh& m = s.meshes[i];
            gl.BindVertexArray(m.vao);
            gl.Uniform1ui(s.u_instance_base, s.batch_base[i]);

            // ONE DRAW PER SUBMESH, and submeshes exist because materials differ
            // within a mesh. Still O(meshes x submeshes) and never O(objects),
            // which is the property the whole module is for.
            for (size_t sm = 0; sm < m.submesh_first_index.size(); ++sm) {
                const uint32_t first = m.submesh_first_index[sm];
                const uint32_t n = m.submesh_index_count[sm];
                if (n == 0u) continue;
                gl.Uniform1ui(s.u_submesh_material, m.submesh_material[sm]);
                gl.DrawElementsInstanced(
                    GL_TRIANGLES, static_cast<GLsizei>(n), GL_UNSIGNED_INT,
                    reinterpret_cast<const void*>(static_cast<uintptr_t>(first) * sizeof(uint32_t)),
                    static_cast<GLsizei>(count));
                ++draw_calls;
            }
        }
        gl.PolygonMode(GL_FRONT_AND_BACK, GL_FILL);

        // --- CSG subtrees, ray-marched -------------------------------------------
        // After every mesh, as raster_cpu draws them, depth-tested against them
        // with the depth each fragment writes. The box's back faces are the
        // proxy, and depth clamp keeps the parts beyond the far plane, so every
        // pixel the box covers runs one march.
        if (march_csg && !scene.materials.empty()) {
            const Impl::CsgUniforms& cu = s.csg;
            const glm::vec3 right = camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f);
            const glm::vec3 up = camera.orientation * glm::vec3(0.0f, 1.0f, 0.0f);
            const glm::vec3 forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
            const auto inv_tan_half_fov =
                static_cast<float>(1.0 / render::tan32(static_cast<double>(camera.fov_y_radians) * 0.5));

            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_LESS);
            gl.DepthMask(GL_TRUE);
            gl.Enable(GL_CULL_FACE);
            gl.CullFace(GL_FRONT);
            gl.FrontFace(GL_CCW);
            gl.Enable(GL_DEPTH_CLAMP);
            gl.UseProgram(s.csg_program);
            gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 6, s.ssbo_csg_nodes);
            gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 7, s.ssbo_csg_transforms);
            gl.UniformMatrix4fv(cu.view_proj, 1, GL_FALSE, glm::value_ptr(view_proj));
            gl.Uniform1f(cu.gradient_step, kSdfGradientStep);
            gl.Uniform3fv(cu.right, 1, glm::value_ptr(right));
            gl.Uniform3fv(cu.up, 1, glm::value_ptr(up));
            gl.Uniform3fv(cu.forward, 1, glm::value_ptr(forward));
            gl.Uniform1f(cu.inv_tan_half_fov, inv_tan_half_fov);
            gl.Uniform1f(cu.aspect, aspect);
            gl.Uniform2f(cu.viewport, static_cast<float>(width), static_cast<float>(height));
            gl.Uniform1f(cu.near_plane, camera.near_plane);
            gl.Uniform1f(cu.far_plane, camera.far_plane);
            gl.Uniform1ui(cu.march_max_steps, render::kRaymarchMaxSteps);
            gl.Uniform1f(cu.march_epsilon, render::kRaymarchSurfaceEpsilon);
            gl.Uniform3fv(cu.sun_dir, 1, glm::value_ptr(light.sun_direction));
            gl.Uniform3fv(cu.sun_color, 1, glm::value_ptr(light.sun_color));
            gl.Uniform3fv(cu.ambient, 1, glm::value_ptr(light.ambient_color));
            gl.Uniform1f(cu.sun_intensity, light.sun_intensity);
            gl.Uniform1ui(cu.mode, static_cast<GLuint>(options.mode));
            gl.Uniform1f(cu.velocity_scale, options.velocity_scale_mps);
            gl.Uniform3fv(cu.cam_pos, 1, glm::value_ptr(camera.position));
            gl.Uniform3fv(cu.sky_zenith, 1, glm::value_ptr(light.sky_zenith));
            gl.Uniform3fv(cu.sky_horizon, 1, glm::value_ptr(light.sky_horizon));
            gl.Uniform1f(cu.horizon_strength, horizon_strength);
            gl.Uniform1f(cu.horizon_onset, options.horizon_blend_onset);
            set_shadow_uniforms(s.csg_shadow);
            set_flow_uniforms(s.csg_flow);
            set_sensor_uniforms(s.csg_sensor);
            gl.BindVertexArray(s.empty_vao);
            for (size_t i = 0; i < scene.csg_subtrees.size(); ++i) {
                const render::CsgSubtree& sub = scene.csg_subtrees[i];
                const GpuCsgSubtree& g = s.csg_subtrees[i];
                const render::DrawItem& item = scene.statics[sub.draw_item];
                if (!render::layer_drawn(item.layer, options.layer_mask)) continue;  // the prop layer: a masked subtree is not marched
                // The draw item's material, as draw_csg_subtrees() resolves it.
                const uint32_t wanted = item.material_override != render::kNoMaterial ? item.material_override : 0u;
                const uint32_t material = wanted < scene.materials.size() ? wanted : 0u;
                gl.Uniform3fv(cu.box_min, 1, glm::value_ptr(sub.bounds.min));
                gl.Uniform3fv(cu.box_max, 1, glm::value_ptr(sub.bounds.max));
                gl.Uniform1ui(cu.node_base, g.node_base);
                gl.Uniform1ui(cu.node_count, g.node_count);
                gl.Uniform1ui(cu.transform_base, g.transform_base);
                gl.Uniform1ui(cu.material, material);
                gl.Uniform1f(cu.speed, item.speed_mps);
                gl.Uniform1ui(cu.segment, sensor_segments ? pack_rgb8(render::item_segment_colour(
                                                                scene, item, options.segment_by))
                                                          : 0u);
                gl.Uniform1ui(cu.flow_wall, item.flow_wall ? std::bit_cast<uint32_t>(item.flow_gain) : 0u);
                gl.DrawArrays(GL_TRIANGLES, 0, 36);
                ++draw_calls;
            }
            gl.Disable(GL_DEPTH_CLAMP);
            gl.CullFace(GL_BACK);
        }

        // --- field layers ------------------------------------------------------
        // Filled in every raster mode, because a layer is data. Depth-tested
        // against the meshes, culling nothing, so both sides draw.
        if (!scene.field_layers.empty()) {
            s.field_colours.clear();
            for (const render::FieldLayer& layer : scene.field_layers) {
                const float top = render::resolved_range_max(layer);
                for (const float value : layer.values) {
                    s.field_colours.emplace_back(render::field_cell_colour(layer.colour_map, value, top), 1.0f);
                }
            }
            upload_in_place(gl, s.ssbo_field_colours, s.field_colours_capacity, s.field_colours);
            gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
            gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 5, s.ssbo_field_colours);

            gl.Disable(GL_CULL_FACE);
            gl.UseProgram(s.field_program);
            gl.UniformMatrix4fv(s.field.view_proj, 1, GL_FALSE, glm::value_ptr(view_proj));
            gl.BindVertexArray(s.empty_vao);
            GLuint base = 0;
            for (const render::FieldLayer& layer : scene.field_layers) {
                gl.Uniform3fv(s.field.center, 1, glm::value_ptr(layer.center));
                gl.Uniform3fv(s.field.right, 1, glm::value_ptr(layer.right));
                gl.Uniform3fv(s.field.up, 1, glm::value_ptr(layer.up));
                gl.Uniform2f(s.field.size, layer.width, layer.height);
                gl.Uniform2ui(s.field.cells, layer.cells_u, layer.cells_v);
                gl.Uniform1ui(s.field.cell_base, base);
                const GLuint cells = layer.cells_u * layer.cells_v;
                gl.DrawArraysInstanced(GL_TRIANGLES, 0, 6, static_cast<GLsizei>(cells));
                base += cells;
            }
        }

    };
    if (!scene.flow_layers.empty()) {
        // The caller's depth may be a renderbuffer, which no shader can read
        // (airflow plan §7.1), so the march reads this copy.
        if (s.flow_depth_width != width || s.flow_depth_height != height) {
            gl.BindTexture(GL_TEXTURE_2D, s.flow_depth_tex);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            gl.TexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, static_cast<GLsizei>(width),
                          static_cast<GLsizei>(height), 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
            gl.BindTexture(GL_TEXTURE_2D, 0);
            s.flow_depth_width = width;
            s.flow_depth_height = height;
        }
        GLint prev_draw = 0, prev_read = 0;
        gl.GetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prev_draw);
        gl.GetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prev_read);
        gl.BindFramebuffer(GL_FRAMEBUFFER, s.flow_depth_fbo);
        gl.FramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, s.flow_depth_tex, 0);
        gl.DrawBuffer(GL_NONE);
        gl.ReadBuffer(GL_NONE);
        if (gl.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) {
            const GLfloat far_depth = 1.0f;
            gl.DepthMask(GL_TRUE);
            gl.ClearBufferfv(GL_DEPTH, 0, &far_depth);
            draw_opaque();
        }
        gl.BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prev_draw));
        gl.BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prev_read));
        draw_calls = 0;  // the frame's own passes count; the copy does not
    }
    draw_opaque();

    // --- see-through items (RND-11) ----------------------------------------------------------------------
    // After the opaque passes and before the flow layer, farther first, one draw a submesh at the item's slot in the
    // tail of the instance arrays: src-over with the material's alpha, depth-tested against the opaque depth and
    // writing none, back faces culled as the opaque passes cull them. The depth-only copy the flow march reads is
    // taken without them, so a flow volume composites over a see-through item even when it is nearer (the known limit).
    if (!see_order.empty()) {
        gl.Enable(GL_DEPTH_TEST);
        gl.DepthFunc(GL_LESS);
        gl.DepthMask(GL_FALSE);
        gl.Enable(GL_CULL_FACE);
        gl.CullFace(GL_BACK);
        gl.FrontFace(GL_CCW);
        gl.Enable(GL_BLEND);
        gl.BlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        set_mesh_uniforms();
        gl.Uniform1ui(s.u_see_through, 1u);
        for (size_t j = 0; j < see_order.size(); ++j) {
            const size_t at_item = see_order[j];
            const render::DrawItem& d =
                at_item < scene.statics.size() ? scene.statics[at_item] : scene.dynamics[at_item - scene.statics.size()];
            if (d.mesh_index >= mesh_count) continue;
            const GpuMesh& m = s.meshes[d.mesh_index];
            gl.BindVertexArray(m.vao);
            gl.Uniform1ui(s.u_instance_base, running + static_cast<uint32_t>(j));
            for (size_t sm = 0; sm < m.submesh_first_index.size(); ++sm) {
                const uint32_t first = m.submesh_first_index[sm];
                const uint32_t n = m.submesh_index_count[sm];
                if (n == 0u) continue;
                gl.Uniform1ui(s.u_submesh_material, m.submesh_material[sm]);
                gl.DrawElementsInstanced(
                    GL_TRIANGLES, static_cast<GLsizei>(n), GL_UNSIGNED_INT,
                    reinterpret_cast<const void*>(static_cast<uintptr_t>(first) * sizeof(uint32_t)), 1);
                ++draw_calls;
            }
        }
        gl.Uniform1ui(s.u_see_through, 0u);
        gl.Disable(GL_BLEND);
        gl.BlendFunc(GL_ONE, GL_ZERO);
        gl.DepthMask(GL_TRUE);
    }

    // --- flow layer (render/flow_render.hpp) ----------------------------------
    float flow_scale = 0.0f;  // what last_flow_scale() reports
    // After the opaque passes, as raster_cpu's draw_flow_layers(). Depth test
    // ALWAYS: the march clips itself to the opaque depth, and every pixel's
    // depth is written, the iso's where one is opaque and the old one
    // elsewhere. Blending makes C + T * behind.
    if (!scene.flow_layers.empty()) {
        const render::FlowLayer& layer = scene.flow_layers[0];
        const render::PreparedFlowLayer prepared = render::prepare_flow_layer(layer, &scene.lighting);
        const FlowVolumeHeader& h = layer.volume->header;
        s.bind_flow_volume(*layer.volume);
        gl.ActiveTexture(GL_TEXTURE3);
        gl.BindTexture(GL_TEXTURE_2D, s.flow_colour_tex);
        gl.ActiveTexture(GL_TEXTURE4);
        gl.BindTexture(GL_TEXTURE_2D, s.flow_depth_tex);
        gl.ActiveTexture(GL_TEXTURE0);

        // The prepared transfers and isos as kFlowVolumeFragmentSrc reads them.
        std::array<float, 320> params{};
        const auto pack_transfer = [&params](size_t b, const render::PreparedTransfer& t) {
            params[b + 0] = static_cast<float>(static_cast<uint32_t>(t.tf.quantity));
            params[b + 1] = static_cast<float>(static_cast<uint32_t>(t.tf.colours));
            params[b + 2] = t.tf.constant_colour ? 1.0f : 0.0f;
            params[b + 3] = t.range.min;
            params[b + 4] = t.inv_span;
            const size_t n = std::min(t.tf.extinction.size(), render::kMaxExtinctionPoints);
            params[b + 5] = static_cast<float>(n);
            if (t.tf.constant_colour) {
                params[b + 8] = t.tf.constant_colour->r;
                params[b + 9] = t.tf.constant_colour->g;
                params[b + 10] = t.tf.constant_colour->b;
            }
            for (size_t i = 0; i < n; ++i) {
                params[b + 12 + 2 * i] = t.tf.extinction[i].value;
                params[b + 13 + 2 * i] = t.tf.extinction[i].sigma;
            }
            for (size_t i = 0; i < t.extinction_inv_width.size(); ++i) {
                params[b + 28 + i] = t.extinction_inv_width[i];
            }
        };
        static_assert(render::kMaxFlowTransfers == 4 && render::kMaxIsoSurfaces == 4 &&
                      render::kMaxExtinctionPoints == 8);
        const size_t n_transfers = std::min(prepared.transfers.size(), render::kMaxFlowTransfers);
        const size_t n_isos = std::min(prepared.isos.size(), render::kMaxIsoSurfaces);
        for (size_t k = 0; k < n_transfers; ++k) {
            pack_transfer(36 * k, prepared.transfers[k]);
        }
        for (size_t k = 0; k < n_isos; ++k) {
            const render::PreparedIso& iso = prepared.isos[k];
            const size_t b = 144 + 44 * k;
            params[b + 0] = static_cast<float>(static_cast<uint32_t>(iso.quantity));
            params[b + 1] = iso.value;
            params[b + 2] = iso.opacity;
            params[b + 3] = iso.coloured_by ? 1.0f : 0.0f;
            params[b + 4] = iso.colour.r;
            params[b + 5] = iso.colour.g;
            params[b + 6] = iso.colour.b;
            if (iso.coloured_by) pack_transfer(b + 8, iso.colour_by);
        }

        // The scale (7f): full; half when asked; automatic halves when the
        // march's last measured time is over its budget, and returns to full
        // when a quarter of the rays at full would fit with room to spare.
        const GlRenderer::FlowQuality& quality = s.flow_quality;
        if (s.flow_timer_pending) {
            GLint available = 0;
            gl.GetQueryObjectiv(s.flow_timer, GL_QUERY_RESULT_AVAILABLE, &available);
            if (available != 0) {
                GLuint64 ns = 0;
                gl.GetQueryObjectui64v(s.flow_timer, GL_QUERY_RESULT, &ns);
                s.flow_last_march_ms = static_cast<double>(ns) * 1e-6;
                s.flow_timer_pending = false;
            }
        }
        if (quality.scale == GlRenderer::FlowScale::automatic && s.flow_last_march_ms >= 0.0) {
            const double budget = quality.march_budget_ms;
            if (!s.flow_auto_half && s.flow_last_march_ms > budget) {
                s.flow_auto_half = true;
            } else if (s.flow_auto_half && 4.0 * s.flow_last_march_ms < 0.8 * budget) {
                s.flow_auto_half = false;
            }
        }
        const bool half = quality.scale == GlRenderer::FlowScale::half ||
                          (quality.scale == GlRenderer::FlowScale::automatic && s.flow_auto_half);
        const bool timed = quality.scale == GlRenderer::FlowScale::automatic && !s.flow_timer_pending;
        if (timed) gl.BeginQuery(GL_TIME_ELAPSED, s.flow_timer);
        flow_scale = half ? 0.5f : 1.0f;

        // Empty space (7e): which 8^3 bricks no step can change, for this
        // layer's transfers and isos, into one R8UI texel each.
        const bool skip = s.flow_quality.skip_empty_space;
        if (skip) {
            const auto bricks = [](uint32_t cells) { return static_cast<GLsizei>((cells + 7u) / 8u); };
            const GLsizei bx = bricks(h.nx), by = bricks(h.ny), bz = bricks(h.nz);
            gl.ActiveTexture(GL_TEXTURE5);
            gl.BindTexture(GL_TEXTURE_3D, s.flow_empty_tex);
            gl.TexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            gl.TexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            gl.TexImage3D(GL_TEXTURE_3D, 0, GL_R8UI, bx, by, bz, 0, GL_RED_INTEGER, GL_UNSIGNED_BYTE, nullptr);
            gl.ActiveTexture(GL_TEXTURE0);
            gl.UseProgram(s.flow_brick_program);
            gl.Uniform1ui(s.flow_brick.transfer_count, static_cast<GLuint>(n_transfers));
            gl.Uniform1ui(s.flow_brick.iso_count, static_cast<GLuint>(n_isos));
            gl.Uniform4fv(s.flow_brick.params, static_cast<GLsizei>(params.size() / 4u), params.data());
            gl.BindImageTexture(0, s.flow_empty_tex, 0, GL_TRUE, 0, GL_WRITE_ONLY, GL_R8UI);
            const auto groups = [](GLsizei b) { return static_cast<GLuint>((b + 3) / 4); };
            gl.DispatchCompute(groups(bx), groups(by), groups(bz));
            gl.MemoryBarrier(GL_TEXTURE_FETCH_BARRIER_BIT);
        }

        const glm::vec3 right = camera.orientation * glm::vec3(1.0f, 0.0f, 0.0f);
        const glm::vec3 up = camera.orientation * glm::vec3(0.0f, 1.0f, 0.0f);
        const glm::vec3 forward = camera.orientation * glm::vec3(0.0f, 0.0f, -1.0f);
        const auto inv_tan_half_fov =
            static_cast<float>(1.0 / render::tan32(static_cast<double>(camera.fov_y_radians) * 0.5));
        const Impl::FlowLayerUniforms& u = s.flow_layer;
        const uint32_t march_width = half ? (width + 1u) / 2u : width;
        const uint32_t march_height = half ? (height + 1u) / 2u : height;
        GLint prev_draw = 0, prev_read = 0;
        bool half_ready = false;
        if (half) {
            if (s.flow_half_width != march_width || s.flow_half_height != march_height) {
                gl.BindTexture(GL_TEXTURE_2D, s.flow_half_colour_tex);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                gl.TexImage2D(GL_TEXTURE_2D, 0, GL_RGBA16F, static_cast<GLsizei>(march_width),
                              static_cast<GLsizei>(march_height), 0, GL_RGBA, GL_FLOAT, nullptr);
                gl.BindTexture(GL_TEXTURE_2D, s.flow_half_depth_tex);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                gl.TexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                gl.TexImage2D(GL_TEXTURE_2D, 0, GL_R32F, static_cast<GLsizei>(march_width),
                              static_cast<GLsizei>(march_height), 0, GL_RED, GL_FLOAT, nullptr);
                gl.BindTexture(GL_TEXTURE_2D, 0);
                s.flow_half_width = march_width;
                s.flow_half_height = march_height;
            }
            gl.GetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &prev_draw);
            gl.GetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &prev_read);
            gl.BindFramebuffer(GL_FRAMEBUFFER, s.flow_half_fbo);
            gl.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, s.flow_half_colour_tex, 0);
            gl.FramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, s.flow_half_depth_tex, 0);
            const GLenum targets[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
            gl.DrawBuffers(2, targets);
            half_ready = gl.CheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
            const GLfloat clear_colour[4] = {0.0f, 0.0f, 0.0f, 1.0f};
            const GLfloat clear_depth[4] = {2.0f, 0.0f, 0.0f, 0.0f};
            gl.ClearBufferfv(GL_COLOR, 0, clear_colour);
            gl.ClearBufferfv(GL_COLOR, 1, clear_depth);
            gl.Viewport(0, 0, static_cast<GLsizei>(march_width), static_cast<GLsizei>(march_height));
            gl.Disable(GL_DEPTH_TEST);
            gl.Disable(GL_BLEND);
        } else {
            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_ALWAYS);
            gl.DepthMask(GL_TRUE);
            gl.Enable(GL_BLEND);
            gl.BlendEquation(GL_FUNC_ADD);
            // C + T * behind in colour, and the target's alpha as it was: the
            // fragment's alpha is T, not coverage, and blended into the
            // target's it made an opaque iso a hole in a host's composited
            // view (the editor's near-black cores, FlowLayerLeavesTheFramesAlpha).
            gl.BlendFuncSeparate(GL_ONE, GL_SRC_ALPHA, GL_ZERO, GL_ONE);
        }
        gl.Enable(GL_CULL_FACE);
        gl.CullFace(GL_FRONT);
        gl.FrontFace(GL_CCW);
        gl.Enable(GL_DEPTH_CLAMP);
        gl.UseProgram(s.flow_program);
        gl.UniformMatrix4fv(u.view_proj, 1, GL_FALSE, glm::value_ptr(view_proj));
        gl.Uniform3fv(u.box_min, 1, glm::value_ptr(prepared.box.min));
        gl.Uniform3fv(u.box_max, 1, glm::value_ptr(prepared.box.max));
        gl.Uniform3fv(u.cam_pos, 1, glm::value_ptr(camera.position));
        gl.Uniform3fv(u.right, 1, glm::value_ptr(right));
        gl.Uniform3fv(u.up, 1, glm::value_ptr(up));
        gl.Uniform3fv(u.forward, 1, glm::value_ptr(forward));
        gl.Uniform1f(u.inv_tan_half_fov, inv_tan_half_fov);
        gl.Uniform1f(u.aspect, aspect);
        gl.Uniform2f(u.viewport, static_cast<float>(march_width), static_cast<float>(march_height));
        gl.Uniform1f(u.near_plane, camera.near_plane);
        gl.Uniform1f(u.far_plane, camera.far_plane);
        gl.Uniform1f(u.proj22, proj[2][2]);
        gl.Uniform1f(u.proj32, proj[3][2]);
        gl.Uniform1f(u.step, prepared.step);
        gl.Uniform1f(u.inv_step, prepared.inv_step);
        gl.Uniform1ui(u.transfer_count, static_cast<GLuint>(n_transfers));
        gl.Uniform1ui(u.iso_count, static_cast<GLuint>(n_isos));
        gl.Uniform3fv(u.sun_dir, 1, glm::value_ptr(light.sun_direction));
        gl.Uniform3fv(u.sun_color, 1, glm::value_ptr(light.sun_color));
        gl.Uniform3fv(u.ambient, 1, glm::value_ptr(light.ambient_color));
        gl.Uniform1f(u.sun_intensity, light.sun_intensity);
        gl.Uniform4fv(u.params, static_cast<GLsizei>(params.size() / 4u), params.data());
        gl.Uniform3fv(u.origin, 1, glm::value_ptr(h.origin));
        gl.Uniform1f(u.inv_cell, prepared.sampler.inv_cell);
        gl.Uniform1ui(u.skip, skip ? 1u : 0u);
        gl.Uniform1ui(u.half, half ? 1u : 0u);
        gl.BindVertexArray(s.empty_vao);
        if (!half || half_ready) gl.DrawArrays(GL_TRIANGLES, 0, 36);
        gl.Disable(GL_DEPTH_CLAMP);
        gl.CullFace(GL_BACK);
        if (half) {
            // Over the frame at full size: C + T * behind, depth ALWAYS, as
            // the full-scale march blends and writes.
            gl.BindFramebuffer(GL_DRAW_FRAMEBUFFER, static_cast<GLuint>(prev_draw));
            gl.BindFramebuffer(GL_READ_FRAMEBUFFER, static_cast<GLuint>(prev_read));
            gl.Viewport(0, 0, static_cast<GLsizei>(width), static_cast<GLsizei>(height));
            gl.Disable(GL_CULL_FACE);
            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_ALWAYS);
            gl.DepthMask(GL_TRUE);
            gl.Enable(GL_BLEND);
            gl.BlendEquation(GL_FUNC_ADD);
            gl.BlendFuncSeparate(GL_ONE, GL_SRC_ALPHA, GL_ZERO, GL_ONE);  // as the full-scale march
            gl.ActiveTexture(GL_TEXTURE6);
            gl.BindTexture(GL_TEXTURE_2D, s.flow_half_colour_tex);
            gl.ActiveTexture(GL_TEXTURE7);
            gl.BindTexture(GL_TEXTURE_2D, s.flow_half_depth_tex);
            gl.ActiveTexture(GL_TEXTURE0);
            gl.UseProgram(s.flow_composite_program);
            gl.Uniform2f(s.flow_composite_viewport, static_cast<float>(width), static_cast<float>(height));
            if (half_ready) gl.DrawArrays(GL_TRIANGLES, 0, 3);
        }
        if (timed) {
            gl.EndQuery(GL_TIME_ELAPSED);
            s.flow_timer_pending = true;
        }
        gl.BindVertexArray(0);
        gl.Disable(GL_BLEND);
        gl.BlendFunc(GL_ONE, GL_ZERO);
        gl.DepthFunc(GL_LESS);
    }

    // --- streamlines and tracers (render/flow_lines.hpp) -----------------------
    // As raster_cpu's draw_flow_lines(): after the field layers, before the
    // overlays, depth-tested and written, unlit, with no depth bias. Each
    // segment's two vertices carry the mean of its ends' colours, so GL draws
    // the CPU's flat segment colour; tracers are GL_POINTS of size_px.
    // draw() validated them before any pixel.
    // A style with a width draws the polylines as capsules (the flow-line program, two passes); the points below
    // are not styled.
    // A polyline is drawn as capsules when its width, its own else the scene's, is above 0; the rest are the
    // one-pixel lines below.
    const auto styled = [&scene](const render::FlowPolyline& line) {
        return render::effective_width_px(line, scene.flow_line_style) > 0.0f;
    };
    bool styled_lines = false;
    for (const render::FlowPolyline& line : scene.flow_polylines) styled_lines = styled_lines || styled(line);
    bool plain_lines = false;
    for (const render::FlowPolyline& line : scene.flow_polylines) plain_lines = plain_lines || !styled(line);
    if (styled_lines) {
        s.flow_line_segments.clear();
        const auto to_unit = [](float channel) { return static_cast<float>(render::to_byte(channel)) / 255.0f; };
        const auto mean_unit = [](float a, float b) {  // flat_mean: (a + b + 1) / 2 in whole 8-bit channels
            return static_cast<float>((static_cast<int>(render::to_byte(a)) + static_cast<int>(render::to_byte(b)) + 1) / 2) / 255.0f;
        };
        bool any_tested = false;
        bool any_untested = false;
        for (const render::FlowPolyline& line : scene.flow_polylines) {
            if (!styled(line)) continue;
            if (((line.slots >> options.slot) & 1u) == 0u || !render::layer_drawn(line.layer, options.layer_mask)) continue;  // not drawn in this slot, or its layer is masked (H4)
            const float line_width = render::effective_width_px(line, scene.flow_line_style) * options.ui_scale;
            const size_t n = line.points.size();
            const bool flat_cap = line.cap == render::LineCap::flat;
            any_tested = any_tested || (line.depth_test && n > 1u);
            any_untested = any_untested || (!line.depth_test && n > 1u);
            for (size_t i = 0; i + 1u < n; ++i) {
                const glm::vec3& ca = line.colours[i];
                const glm::vec3& cb = line.colours[i + 1u];
                float alpha_a = line.alphas.empty() ? 1.0f : line.alphas[i];
                float alpha_b = line.alphas.empty() ? 1.0f : line.alphas[i + 1u];
                glm::vec3 colour_a;
                glm::vec3 colour_b(0.0f);
                uint32_t flags = 0u;
                if (line.shading == render::LineShading::gradient) {
                    colour_a = ca;
                    colour_b = cb;
                    flags |= 1u;
                } else if (line.shading == render::LineShading::flat_mean) {
                    colour_a = glm::vec3(mean_unit(ca.r, cb.r), mean_unit(ca.g, cb.g), mean_unit(ca.b, cb.b));
                    alpha_a = alpha_b = mean_unit(alpha_a, alpha_b);
                } else {
                    const glm::vec3 c = 0.5f * (ca + cb);
                    colour_a = glm::vec3(to_unit(c.r), to_unit(c.g), to_unit(c.b));
                }
                if (flat_cap && i == 0u) flags |= 2u;
                if (flat_cap && i + 2u == n) flags |= 4u;
                if (!line.aa) flags |= 8u;
                if (!line.depth_test) flags |= 16u;
                if (!line.aa || flat_cap) flags |= 32u;
                float flag_bits;
                static_assert(sizeof(flag_bits) == sizeof(flags));
                std::memcpy(&flag_bits, &flags, sizeof(flags));
                s.flow_line_segments.emplace_back(line.points[i], alpha_a);
                s.flow_line_segments.emplace_back(line.points[i + 1u], alpha_b);
                s.flow_line_segments.emplace_back(colour_a, line_width);
                s.flow_line_segments.emplace_back(colour_b, flag_bits);
            }
        }
        const auto segment_count = static_cast<GLsizei>(s.flow_line_segments.size() / 4u);
        if (segment_count > 0) {
            const render::FlowLineStyle& style = scene.flow_line_style;
            upload_in_place(gl, s.ssbo_flow_lines, s.flow_lines_capacity, s.flow_line_segments);
            gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
            gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 9, s.ssbo_flow_lines);
            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_LESS);
            gl.Disable(GL_CULL_FACE);
            gl.Enable(GL_BLEND);
            gl.BlendFuncSeparate(GL_SRC_ALPHA, style.additive ? GL_ONE : GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
            gl.UseProgram(s.flow_line_program);
            gl.UniformMatrix4fv(s.flow_line.view, 1, GL_FALSE, glm::value_ptr(view));
            gl.UniformMatrix4fv(s.flow_line.proj, 1, GL_FALSE, glm::value_ptr(proj));
            gl.Uniform2f(s.flow_line.viewport, static_cast<float>(width), static_cast<float>(height));
            gl.Uniform1f(s.flow_line.near_plane, camera.near_plane);
            gl.Uniform1f(s.flow_line.far_plane, camera.far_plane);
            gl.Uniform1f(s.flow_line.glow, style.glow_px * options.ui_scale);
            gl.Uniform1f(s.flow_line.strength, style.glow_strength);
            gl.Uniform1ui(s.flow_line.additive, style.additive ? 1u : 0u);
            gl.BindVertexArray(s.empty_vao);
            for (int pass = 0; pass < 3; ++pass) {  // 0 and 1 the depth-tested segments (light is one pass and writes no depth), 2 the rest
                if (pass == 2 ? !any_untested : (!any_tested || (pass == 1 && style.additive))) continue;
                if (pass == 2) {
                    gl.Disable(GL_DEPTH_TEST);  // an untested line is drawn over everything, writing no depth
                }
                gl.DepthMask(pass == 1 ? GL_TRUE : GL_FALSE);
                gl.Uniform1ui(s.flow_line.pass, static_cast<GLuint>(pass));
                gl.DrawArraysInstanced(GL_TRIANGLES, 0, 6, segment_count);
            }
            gl.Enable(GL_DEPTH_TEST);
            gl.BindVertexArray(0);
            gl.DepthMask(GL_TRUE);
            gl.Disable(GL_BLEND);
            gl.BlendFunc(GL_ONE, GL_ZERO);
        }
    }
    if (plain_lines || !scene.flow_points.positions.empty()) {
        std::vector<float>& v = s.overlay_vertices;
        v.clear();
        // Colours go up as raster_cpu's own bytes (to_byte, then /255), which
        // GL's float-to-unorm8 conversion returns exactly. An arbitrary float
        // near a rounding boundary can land a level apart on the two paths.
        const auto push = [&v](const glm::vec3& p, const glm::vec3& c) {
            v.insert(v.end(), {p.x, p.y, p.z, static_cast<float>(render::to_byte(c.r)) / 255.0f,
                               static_cast<float>(render::to_byte(c.g)) / 255.0f,
                               static_cast<float>(render::to_byte(c.b)) / 255.0f});
        };
        for (const render::FlowPolyline& line : scene.flow_polylines) {
            if (styled(line)) continue;
            if (((line.slots >> options.slot) & 1u) == 0u || !render::layer_drawn(line.layer, options.layer_mask)) continue;
            for (size_t i = 0; i + 1u < line.points.size(); ++i) {
                const glm::vec3 c = 0.5f * (line.colours[i] + line.colours[i + 1u]);
                push(line.points[i], c);
                push(line.points[i + 1u], c);
            }
        }
        const auto line_vertices = static_cast<GLsizei>(v.size() / 6u);
        for (size_t i = 0; i < scene.flow_points.positions.size(); ++i) {
            push(scene.flow_points.positions[i], scene.flow_points.colours[i]);
        }
        const auto point_vertices = static_cast<GLsizei>(v.size() / 6u) - line_vertices;
        gl.BindBuffer(GL_ARRAY_BUFFER, s.overlay_vbo);
        if (v.size() > s.overlay_capacity) {
            gl.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data(),
                          GL_STREAM_DRAW);
            s.overlay_capacity = v.size();
        } else {
            gl.BufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data());
        }
        gl.BindBuffer(GL_ARRAY_BUFFER, 0);
        gl.Enable(GL_DEPTH_TEST);
        gl.DepthFunc(GL_LESS);
        gl.DepthMask(GL_TRUE);
        gl.Disable(GL_CULL_FACE);
        gl.UseProgram(s.overlay_program);
        gl.UniformMatrix4fv(s.overlay.view, 1, GL_FALSE, glm::value_ptr(view));
        gl.UniformMatrix4fv(s.overlay.proj, 1, GL_FALSE, glm::value_ptr(proj));
        gl.Uniform1f(s.overlay.depth_bias, 0.0f);
        gl.BindVertexArray(s.overlay_vao);
        if (line_vertices > 0) gl.DrawArrays(GL_LINES, 0, line_vertices);
        if (point_vertices > 0) {
            gl.PointSize(static_cast<GLfloat>(scene.flow_points.size_px));
            gl.DrawArrays(GL_POINTS, line_vertices, point_vertices);
            gl.PointSize(1.0f);
        }
        gl.BindVertexArray(0);
    }

    // --- overlays ------------------------------------------------------------
    // The CPU's own lists, in its order: lines, then triangles. Depth-tested
    // and written, strictly nearer wins (setPixelIfCloser's rule), and nothing
    // is culled, as on the CPU. In every raster mode, filled.
    // D182 S3: the sprites, after the flow lines and before the overlays, as raster_cpu draws them.
    // The tiles' composite, for the world sprites here and the HUD list after the overlays (H1): uploaded and drawn as one instanced quad a tile, premultiplied over the frame, depth off.
    const auto composite_tiles = [&](const render::SpriteTiles& tiles) {
        upload_in_place(gl, s.ssbo_sprite_tiles, s.sprite_tiles_capacity, tiles.tiles);
        upload_in_place(gl, s.ssbo_sprite_pixels, s.sprite_pixels_capacity, tiles.pixels);
        gl.BindBuffer(GL_SHADER_STORAGE_BUFFER, 0);
        gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 10, s.ssbo_sprite_tiles);
        gl.BindBufferBase(GL_SHADER_STORAGE_BUFFER, 11, s.ssbo_sprite_pixels);
        gl.Disable(GL_DEPTH_TEST);
        gl.DepthMask(GL_FALSE);
        gl.Disable(GL_CULL_FACE);
        gl.Enable(GL_BLEND);
        gl.BlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        gl.UseProgram(s.sprite_program);
        gl.Uniform2f(s.sprite_uniform_viewport, static_cast<float>(width), static_cast<float>(height));
        gl.BindVertexArray(s.empty_vao);
        gl.DrawArraysInstanced(GL_TRIANGLES, 0, 6, static_cast<GLsizei>(tiles.tiles.size()));
        gl.BindVertexArray(0);
        gl.DepthMask(GL_TRUE);
        gl.Enable(GL_DEPTH_TEST);
        gl.Disable(GL_BLEND);
        gl.BlendFunc(GL_ONE, GL_ZERO);
    };
    if (!sensor && render::rasterize_sprite_tiles(scene, camera, options, width, height, s.sprite_tiles) > 0u) composite_tiles(s.sprite_tiles);
    if (options.overlays && !sensor) {  // a sensor frame is the geometry alone
        const render::OverlayGeometry overlays = render::overlay_geometry(scene, options);
        std::vector<float>& v = s.overlay_vertices;
        v.clear();
        const auto push = [&v](const glm::dvec3& p, const std::array<uint8_t, 3>& rgb) {
            v.insert(v.end(), {static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z),
                               static_cast<float>(rgb[0]) / 255.0f, static_cast<float>(rgb[1]) / 255.0f,
                               static_cast<float>(rgb[2]) / 255.0f});
        };
        for (const render::OverlayLine& line : overlays.lines) {
            push(line.a, line.rgb);
            push(line.b, line.rgb);
        }
        for (const render::OverlayTriangle& tri : overlays.triangles) {
            push(tri.a, tri.rgb);
            push(tri.b, tri.rgb);
            push(tri.c, tri.rgb);
        }
        if (!v.empty()) {
            gl.BindBuffer(GL_ARRAY_BUFFER, s.overlay_vbo);
            if (v.size() > s.overlay_capacity) {
                gl.BufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data(),
                              GL_STREAM_DRAW);
                s.overlay_capacity = v.size();
            } else {
                gl.BufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(v.size() * sizeof(float)), v.data());
            }
            gl.BindBuffer(GL_ARRAY_BUFFER, 0);

            gl.Enable(GL_DEPTH_TEST);
            gl.DepthFunc(GL_LESS);
            gl.DepthMask(GL_TRUE);
            gl.Disable(GL_CULL_FACE);
            gl.PolygonMode(GL_FRONT_AND_BACK, GL_FILL);
            gl.UseProgram(s.overlay_program);
            gl.UniformMatrix4fv(s.overlay.view, 1, GL_FALSE, glm::value_ptr(view));
            gl.UniformMatrix4fv(s.overlay.proj, 1, GL_FALSE, glm::value_ptr(proj));
            gl.Uniform1f(s.overlay.depth_bias, static_cast<float>(render::kOverlayDepthBias));
            gl.BindVertexArray(s.overlay_vao);
            const auto line_vertices = static_cast<GLsizei>(overlays.lines.size() * 2u);
            const auto triangle_vertices = static_cast<GLsizei>(overlays.triangles.size() * 3u);
            if (line_vertices > 0) gl.DrawArrays(GL_LINES, 0, line_vertices);
            if (triangle_vertices > 0) gl.DrawArrays(GL_TRIANGLES, line_vertices, triangle_vertices);
        }
    }
    // H1: the screen-space draw list, last, over the overlays, as raster_cpu draws it.
    if (!sensor && render::rasterize_hud_tiles(scene, options, width, height, s.hud_tiles) > 0u) composite_tiles(s.hud_tiles);
    gl.BindVertexArray(0);
    gl.UseProgram(0);

    s.last_draw_calls = draw_calls;
    s.last_flow_scale = flow_scale;
    s.last_instances = total_instances;
    return {};
}

uint64_t GlRenderer::flow_volume_uploads() const noexcept { return impl_->flow_volume_uploads; }

std::vector<std::string_view> GlRenderer::unhonoured(const render::RenderOptions& options) {
    // draw() refuses raymarch; no other option applies to a raymarch frame.
    if (options.mode == render::DrawMode::raymarch) {
        return {"mode"};
    }
    // GL draws everything else raster_cpu draws: shadows and overlays too.
    return {};
}

uint32_t GlRenderer::last_draw_calls() const noexcept { return impl_->last_draw_calls; }
uint32_t GlRenderer::last_instances() const noexcept { return impl_->last_instances; }
void GlRenderer::set_flow_quality(const FlowQuality& quality) noexcept { impl_->flow_quality = quality; }
GlRenderer::FlowQuality GlRenderer::flow_quality() const noexcept { return impl_->flow_quality; }
float GlRenderer::last_flow_scale() const noexcept { return impl_->last_flow_scale; }
bool GlRenderer::flow_ready() {
    Impl& s = *impl_;
    if (s.flow_pending) {
        for (const GLuint p : {s.flow_program, s.flow_brick_program, s.flow_composite_program}) {
            GLint done = GL_FALSE;
            s.gl.GetProgramiv(p, GL_COMPLETION_STATUS_KHR, &done);
            if (done != GL_TRUE) return false;
        }
        (void)s.finish_flow_programs();  // a failure is kept for draw()
    }
    return !s.flow_failed;
}
const std::string& GlRenderer::renderer_name() const noexcept { return impl_->renderer_name; }
const std::string& GlRenderer::version_string() const noexcept { return impl_->version_string; }

}  // namespace spade::render_gl
