// test_render_pbr_lite.cpp -- realistic-materials slice B, the model alone (render/pbr_lite.hpp): pure functions of a metallic, a roughness, a unit normal, a unit direction to the eye and the Lighting,
// held to ANALYTIC values (closed forms worked out here, not taken from the code): Schlick's Fresnel at normal and grazing incidence, the GGX distribution's peak and its normalisation, the
// Kelemen visibility, the white-furnace energy of the lobe at roughness 1, metallic 0 equal to today's Lambert, the sky reflection against a uniform sky, determinism. TD's bars MB2 to MB6 and MB14
// (the independent double model, MB3, is the next RED once the header's table is written).

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <random>

#include <glm/glm.hpp>

#include "render/pbr_lite.hpp"
#include "render/scene.hpp"

namespace {

using spade::render::Lighting;
using spade::render::PbrParams;
using spade::render::PbrShaded;

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] glm::vec3 unit(float x, float y, float z) { return glm::normalize(glm::vec3(x, y, z)); }

// A unit sun, no ambient, a black sky: only the sun's own terms.
[[nodiscard]] Lighting sun_only(const glm::vec3& toward_sun) {
    Lighting l;
    l.sun_direction = toward_sun;
    l.sun_color = glm::vec3(1.0f);
    l.sun_intensity = 1.0f;
    l.ambient_color = glm::vec3(0.0f);
    l.sky_zenith = l.sky_horizon = glm::vec3(0.0f);
    return l;
}

}  // namespace

// PB1 -- Fresnel, in closed form. Schlick's F(c) = F0 + (1 - F0)(1 - c)^5: F0 at normal incidence and 1 at grazing, EXACTLY; a half-way value from the formula. F0 is 0.04 for a dielectric, the base
// colour for a metal, linear between. The roughness-damped form (the sky reflection's) has F0 at normal incidence, and at grazing max(1 - roughness, F0) per channel: a fully rough surface has no rim.
TEST(RenderPbrLite, PB1FresnelAtNormalAndGrazingIncidenceAndTheF0Mix) {
    using spade::render::pbr_f0;
    using spade::render::pbr_fresnel_rough;
    using spade::render::pbr_fresnel_schlick;
    const glm::vec3 base(0.9f, 0.5f, 0.1f);
    EXPECT_EQ(pbr_f0(base, 0.0f), glm::vec3(0.04f)) << "a dielectric reflects 4% at normal incidence whatever its colour";
    EXPECT_EQ(pbr_f0(base, 1.0f), base) << "a metal reflects its colour";
    const glm::vec3 half = pbr_f0(base, 0.5f);
    EXPECT_NEAR(half.x, 0.5f * (0.04f + 0.9f), 1.0e-7f);
    EXPECT_NEAR(half.z, 0.5f * (0.04f + 0.1f), 1.0e-7f);

    const glm::vec3 f0(0.04f, 0.3f, 0.9f);
    EXPECT_EQ(pbr_fresnel_schlick(f0, 1.0f), f0) << "normal incidence is F0";
    EXPECT_EQ(pbr_fresnel_schlick(f0, 0.0f), glm::vec3(1.0f)) << "grazing is 1";
    for (int c = 0; c < 3; ++c) EXPECT_NEAR(pbr_fresnel_schlick(f0, 0.5f)[c], f0[c] + (1.0f - f0[c]) / 32.0f, 1.0e-7f) << c;
    for (float cosine : {0.9f, 0.6f, 0.3f, 0.1f, 0.01f}) {
        const glm::vec3 f = pbr_fresnel_schlick(f0, cosine), g = pbr_fresnel_schlick(f0, cosine * 0.5f);
        for (int c = 0; c < 3; ++c) EXPECT_GE(g[c], f[c]) << "Fresnel grows toward grazing";
    }

    EXPECT_EQ(pbr_fresnel_rough(f0, 1.0f, 0.5f), f0);
    EXPECT_EQ(pbr_fresnel_rough(f0, 0.0f, 0.04f), glm::max(glm::vec3(1.0f - 0.04f), f0)) << "a smooth surface still rises to nearly 1";
    EXPECT_EQ(pbr_fresnel_rough(f0, 0.0f, 0.5f), glm::max(glm::vec3(0.5f), f0)) << "grazing is max(1 - roughness, F0)";
    EXPECT_EQ(pbr_fresnel_rough(f0, 0.0f, 1.0f), f0) << "a fully rough surface has no rim";
}

// PB2 -- the distribution. GGX with alpha = roughness^2: D(h) = alpha^2 / (pi ((N.H)^2 (alpha^2 - 1) + 1)^2). At the peak (N.H = 1) it is 1 / (pi alpha^2); at alpha 1 it is 1/pi for every N.H.
// And it is NORMALISED (TD's MB4): the integral of D (N.H) over the hemisphere is 1, here by a numeric sum in double over x = tan(theta) / alpha on a logarithmic grid (the spike at a small alpha is
// resolved because the substitution makes its width 1 whatever alpha is).
TEST(RenderPbrLite, PB2TheDistributionPeaksAtOneOverPiAlphaSquaredAndIsNormalised) {
    using spade::render::pbr_alpha;
    using spade::render::pbr_ggx_d;
    EXPECT_EQ(pbr_alpha(0.04f), 0.04f * 0.04f);
    EXPECT_EQ(pbr_alpha(1.0f), 1.0f);
    for (float alpha : {0.0016f, 0.01f, 0.25f, 1.0f}) {
        const double want = 1.0 / (kPi * static_cast<double>(alpha) * alpha);
        EXPECT_NEAR(pbr_ggx_d(1.0f, alpha) / want, 1.0, 1.0e-5) << "peak at alpha " << alpha;
    }
    for (float nh : {0.0f, 0.3f, 0.7f, 1.0f}) EXPECT_NEAR(pbr_ggx_d(nh, 1.0f) * kPi, 1.0, 1.0e-6) << "alpha 1 is uniform, N.H " << nh;
    EXPECT_GT(pbr_ggx_d(0.9f, 0.25f), pbr_ggx_d(0.8f, 0.25f)) << "falls away from the peak";

    for (double alpha : {0.0016, 0.01, 0.25, 1.0}) {
        // integral over the hemisphere of D cos(theta) dOmega = 2 pi int D cos sin dtheta, with theta = atan(alpha x), x = e^s
        const double s0 = std::log(1.0e-6), s1 = std::log(1.0e7);
        const int n = 20000;
        const double ds = (s1 - s0) / n;
        double sum = 0.0;
        for (int i = 0; i <= n; ++i) {
            const double x = std::exp(s0 + ds * i), t = alpha * x, theta = std::atan(t);
            const float nh = static_cast<float>(std::cos(theta));
            const double d = static_cast<double>(pbr_ggx_d(nh, static_cast<float>(alpha)));
            // d theta / d s = alpha x / (1 + (alpha x)^2)
            const double f = d * std::cos(theta) * std::sin(theta) * (t / (1.0 + t * t));
            sum += f * ((i == 0 || i == n) ? 1.0 : (i % 2 == 1 ? 4.0 : 2.0));
        }
        EXPECT_NEAR(2.0 * kPi * sum * ds / 3.0, 1.0, 1.0e-3) << "normalisation at alpha " << alpha;
    }
}

// PB3 -- the visibility. Kelemen, 1 / (4 (L.H)^2): 1/4 on the axis, growing away from it; it blows up where the sun and the eye are on opposite sides of a grazing surface (L.H toward 0), and even at a
// right angle between them (L.H^2 = 1/2) the lobe of a white metal at roughness 1 reflects 1.35 times the light it receives at a grazing eye. So L.H^2 is floored at 4/5: the visibility never
// exceeds 1 / (4 x 0.8) = 0.3125, and PB4 holds the white-furnace bound that choice buys (the largest albedo over the eye angles is 0.969).
TEST(RenderPbrLite, PB3TheVisibilityIsKelemenWithItsFloorAndBoundedBy0p3125) {
    using spade::render::pbr_visibility;
    EXPECT_NEAR(pbr_visibility(1.0f), 0.25f, 1.0e-7f);
    EXPECT_NEAR(pbr_visibility(0.9f), 1.0f / (4.0f * 0.81f), 1.0e-6f);
    EXPECT_NEAR(pbr_visibility(0.95f), 1.0f / (4.0f * 0.9025f), 1.0e-6f);
    EXPECT_NEAR(pbr_visibility(std::sqrt(0.8f)), 0.3125f, 1.0e-6f) << "the floor begins here";
    for (float lh : {0.88f, 0.7f, 0.5f, 0.1f, 0.0f}) EXPECT_NEAR(pbr_visibility(lh), 0.3125f, 1.0e-6f) << "floored: never more than 0.3125, L.H " << lh;
}

// PB4 -- energy at roughness 1 (TD's MB2 and MB6 at the model's own end). The sun's lobe at alpha 1 is pi D V F N.L = V F N.L (D is 1/pi), so with V <= 0.3125 and F <= 1 it never exceeds 0.3125 N.L;
// it is never negative or not finite, over 5000 seeded sun and eye directions in the whole upper hemisphere including grazing. And the lobe's directional albedo, the sum over sun directions of the
// lobe's reflectance times N.L, is at most 1 for each of several eye angles with a white metal (F = 1 everywhere, the worst case): the white furnace, it cannot reflect more than it receives. (A single
// directional sun's PEAK radiance at roughness 0.04 is not bounded by the incident one: the lobe's peak BRDF is ~1e4 there; the physical bound is this albedo.)
TEST(RenderPbrLite, PB4TheRoughOneLobeIsBoundedBy0p3125NLAndItsDirectionalAlbedoIsBelowOne) {
    std::mt19937 rng(12345u);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    const glm::vec3 base(1.0f);
    for (int i = 0; i < 5000; ++i) {
        const auto upper = [&] {
            const float c = std::sqrt(u(rng)), s = std::sqrt(std::max(0.0f, 1.0f - c * c)), phi = 6.2831853f * u(rng);
            return glm::vec3(s * std::cos(phi), std::max(c, 1.0e-3f), s * std::sin(phi));
        };
        const glm::vec3 l = glm::normalize(upper()), v = glm::normalize(upper());
        for (float metallic : {0.0f, 1.0f}) {
            const PbrShaded out = spade::render::shade_pixel_pbr(base, PbrParams{metallic, 1.0f}, sun_only(l), n, v);
            const float nl = l.y;
            for (int c = 0; c < 3; ++c) {
                ASSERT_TRUE(std::isfinite(out.specular_sun[c])) << i;
                EXPECT_GE(out.specular_sun[c], 0.0f) << i;
                EXPECT_LE(out.specular_sun[c], 0.3125f * nl + 1.0e-5f) << "N.L " << nl << " metallic " << metallic;
            }
        }
    }
    for (float nv : {1.0f, 0.6f, 0.3f, 0.1f}) {
        const glm::vec3 v = unit(std::sqrt(1.0f - nv * nv), nv, 0.0f);
        double albedo = 0.0;
        const int nt = 400, np = 400;
        for (int a = 0; a < nt; ++a) {
            const double theta = (a + 0.5) / nt * (kPi / 2.0);
            for (int b = 0; b < np; ++b) {
                const double phi = (b + 0.5) / np * 2.0 * kPi;
                const glm::vec3 l(static_cast<float>(std::sin(theta) * std::cos(phi)), static_cast<float>(std::cos(theta)), static_cast<float>(std::sin(theta) * std::sin(phi)));
                const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{1.0f, 1.0f}, sun_only(l), n, v);
                // specular_sun = pi f N.L for a unit sun; the lobe's reflectance integral is the sum of f N.L = specular_sun / pi, over dOmega
                albedo += static_cast<double>(out.specular_sun.x) / kPi * std::sin(theta) * (kPi / 2.0 / nt) * (2.0 * kPi / np);
            }
        }
        EXPECT_LE(albedo, 1.0) << "directional albedo at N.V " << nv;
        EXPECT_GT(albedo, 0.0) << "N.V " << nv;
    }
}

// PB5 -- metallic 0 is today's Lambert (the diffuse part, bit for bit: shade_vertex_color's own combined and sun terms), and metallic 1 has no diffuse at all.
TEST(RenderPbrLite, PB5MetallicZeroDiffuseIsTodaysLambertAndMetallicOneHasNone) {
    std::mt19937 rng(777u);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    for (int i = 0; i < 200; ++i) {
        Lighting lighting;
        lighting.sun_direction = glm::normalize(glm::vec3(u(rng), u(rng) + 1.5f, u(rng)));
        lighting.sun_intensity = 0.5f + std::abs(u(rng));
        const glm::vec3 n = glm::normalize(glm::vec3(u(rng), u(rng), u(rng)) + glm::vec3(0.0f, 0.1f, 0.0f)), v = glm::normalize(glm::vec3(u(rng), u(rng) + 1.2f, u(rng)));
        const glm::vec3 base(0.2f + 0.7f * std::abs(u(rng)), 0.2f + 0.7f * std::abs(u(rng)), 0.2f + 0.7f * std::abs(u(rng)));
        spade::render::Material m{glm::vec4(base, 1.0f), 0u};
        const spade::render::ShadedColor lambert = spade::render::shade_vertex_color(m, lighting, n);
        const PbrShaded dielectric = spade::render::shade_pixel_pbr(base, PbrParams{0.0f, 0.5f}, lighting, n, v);
        EXPECT_EQ(dielectric.diffuse, lambert.combined) << i;
        EXPECT_EQ(dielectric.diffuse_sun, lambert.sun) << i;
        const PbrShaded metal = spade::render::shade_pixel_pbr(base, PbrParams{1.0f, 0.5f}, lighting, n, v);
        EXPECT_EQ(metal.diffuse, glm::vec3(0.0f)) << i;
        EXPECT_EQ(metal.diffuse_sun, glm::vec3(0.0f)) << i;
    }
}

// PB6 -- the sky reflection against a uniform sky. Along reflect(-V, N) the sky gradient is the same colour c whatever the direction when the zenith, the horizon and the ambient are all c, and the mix
// toward the ambient by roughness^2 changes nothing: the reflection is c times the roughness-damped Fresnel of N.V, per channel. With a black sky and an ambient c it is c times roughness^2 times that
// Fresnel (the mix reaches the ambient by roughness^2); at the floor 0.04 it is nearly the sky alone.
TEST(RenderPbrLite, PB6TheSkyReflectionIsTheSkyColourTimesTheDampedFresnel) {
    const glm::vec3 n(0.0f, 1.0f, 0.0f), c(0.8f, 0.5f, 0.2f);
    for (float nv : {1.0f, 0.7f, 0.3f, 0.05f}) {
        const glm::vec3 v = unit(std::sqrt(1.0f - nv * nv), nv, 0.0f);
        for (float roughness : {0.04f, 0.3f, 1.0f}) {
            Lighting uniform = sun_only(unit(0.2f, 1.0f, 0.1f));
            uniform.sun_intensity = 0.0f;
            uniform.ambient_color = uniform.sky_zenith = uniform.sky_horizon = c;
            const PbrParams params{0.0f, roughness};
            const glm::vec3 f = spade::render::pbr_fresnel_rough(spade::render::pbr_f0(glm::vec3(0.5f), 0.0f), nv, roughness);
            const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(0.5f), params, uniform, n, v);
            for (int k = 0; k < 3; ++k) EXPECT_NEAR(out.reflection[k], c[k] * f[k], 1.0e-6f) << "uniform sky, N.V " << nv << " roughness " << roughness << " channel " << k;

            Lighting ambient_only = sun_only(unit(0.2f, 1.0f, 0.1f));
            ambient_only.sun_intensity = 0.0f;
            ambient_only.ambient_color = c;
            const PbrShaded dull = spade::render::shade_pixel_pbr(glm::vec3(0.5f), params, ambient_only, n, v);
            for (int k = 0; k < 3; ++k) EXPECT_NEAR(dull.reflection[k], c[k] * roughness * roughness * f[k], 1.0e-6f) << "black sky, N.V " << nv << " roughness " << roughness << " channel " << k;
        }
    }
}

// PB7 -- the parts are consistent and a shadow can take what it should: combined = diffuse + the sun's lobe + the reflection; sun() is the diffuse sun term plus the lobe and nothing else; with the sun
// switched off both sun terms are exactly 0 and only the ambient diffuse and the reflection remain. Roughness at its floor 0.04 and its cap 1 are finite at the peak (N.H = 1, the mirror direction).
TEST(RenderPbrLite, PB7ThePartsAddUpASunlessPixelKeepsItsAmbientAndTheExtremesAreFinite) {
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    const glm::vec3 l = unit(0.4f, 1.0f, 0.2f), v = unit(-0.4f, 1.0f, -0.2f);  // v is the mirror of l: N.H = 1
    for (float roughness : {0.04f, 0.5f, 1.0f}) {
        for (float metallic : {0.0f, 0.4f, 1.0f}) {
            Lighting lit;
            lit.sun_direction = l;
            const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(0.6f, 0.4f, 0.3f), PbrParams{metallic, roughness}, lit, n, v);
            EXPECT_EQ(out.combined(), out.diffuse + out.specular_sun + out.reflection);
            EXPECT_EQ(out.sun(), out.diffuse_sun + out.specular_sun);
            for (int k = 0; k < 3; ++k) {
                EXPECT_TRUE(std::isfinite(out.combined()[k])) << "roughness " << roughness << " metallic " << metallic;
                EXPECT_GT(out.specular_sun[k], 0.0f) << "the mirror direction lights the lobe";
            }
            Lighting dark = lit;
            dark.sun_intensity = 0.0f;
            const PbrShaded night = spade::render::shade_pixel_pbr(glm::vec3(0.6f, 0.4f, 0.3f), PbrParams{metallic, roughness}, dark, n, v);
            EXPECT_EQ(night.specular_sun, glm::vec3(0.0f));
            EXPECT_EQ(night.diffuse_sun, glm::vec3(0.0f));
            EXPECT_EQ(night.sun(), glm::vec3(0.0f));
        }
    }
}

// PB8 -- deterministic (MB14): the same inputs give the same bytes, twice in one run, over 500 seeded configurations.
TEST(RenderPbrLite, PB8TheSameInputsGiveTheSameBytes) {
    std::mt19937 rng(4242u);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    for (int i = 0; i < 500; ++i) {
        Lighting lighting;
        lighting.sun_direction = glm::normalize(glm::vec3(u(rng), std::abs(u(rng)) + 0.1f, u(rng)));
        const glm::vec3 n = glm::normalize(glm::vec3(u(rng), std::abs(u(rng)) + 0.1f, u(rng))), v = glm::normalize(glm::vec3(u(rng), std::abs(u(rng)) + 0.1f, u(rng)));
        const PbrParams params{0.5f + 0.5f * u(rng), 0.04f + 0.96f * std::abs(u(rng))};
        const glm::vec3 base(std::abs(u(rng)), std::abs(u(rng)), std::abs(u(rng)));
        const PbrShaded a = spade::render::shade_pixel_pbr(base, params, lighting, n, v), b = spade::render::shade_pixel_pbr(base, params, lighting, n, v);
        EXPECT_EQ(a.diffuse, b.diffuse);
        EXPECT_EQ(a.diffuse_sun, b.diffuse_sun);
        EXPECT_EQ(a.specular_sun, b.specular_sun);
        EXPECT_EQ(a.reflection, b.reflection);
    }
}
