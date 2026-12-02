// test_render_pbr_lite.cpp -- realistic-materials slice B, the model alone (render/pbr_lite.hpp): pure functions of a metallic, a roughness, a unit normal, a unit direction to the eye and the Lighting,
// held to ANALYTIC values (closed forms worked out here, not taken from the code): Schlick's Fresnel at normal and grazing incidence, the GGX distribution's peak and its normalisation, the
// Kelemen visibility, the white-furnace energy of the lobe at roughness 1, metallic 0 equal to today's Lambert, the sky reflection against a uniform sky, determinism. TD's bars MB2 to MB6 and MB14
// (the independent double model, MB3, is the next RED once the header's table is written).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

#include <glm/glm.hpp>

#include <glm/gtc/quaternion.hpp>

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

// PB3 -- the visibility, height-correlated Smith GGX (Heitz 2014; the lead's ruling, no tuned constant): V = 0.5 / (N.L sqrt(N.V^2 (1 - a^2) + a^2) + N.V sqrt(N.L^2 (1 - a^2) + a^2)). Checked in double
// against its closed form on a grid, at the facts that fix it (1/4 at N.L = N.V = 1 whatever alpha; 0.5 / (N.L + N.V) at alpha 1; symmetric in N.L and N.V), and that it is positive and finite
// everywhere the lobe is evaluated (both cosines > 0), at the roughness floor and cap.
TEST(RenderPbrLite, PB3TheVisibilityIsHeightCorrelatedSmithGgxInItsClosedForm) {
    using spade::render::pbr_visibility;
    for (float alpha : {0.0016f, 0.01f, 0.25f, 1.0f}) EXPECT_NEAR(pbr_visibility(1.0f, 1.0f, alpha), 0.25f, 1.0e-6f) << "alpha " << alpha;
    for (float nl : {0.05f, 0.3f, 0.8f, 1.0f}) {
        for (float nv : {0.05f, 0.5f, 1.0f}) EXPECT_NEAR(pbr_visibility(nl, nv, 1.0f), 0.5f / (nl + nv), 1.0e-6f) << "alpha 1, N.L " << nl << " N.V " << nv;
    }
    for (double alpha : {0.0016, 0.01, 0.25, 0.6, 1.0}) {
        const double a2 = alpha * alpha;
        for (double nl = 0.01; nl <= 1.0; nl += 0.07) {
            for (double nv = 0.01; nv <= 1.0; nv += 0.07) {
                const double want = 0.5 / (nl * std::sqrt(nv * nv * (1.0 - a2) + a2) + nv * std::sqrt(nl * nl * (1.0 - a2) + a2));
                const float got = pbr_visibility(static_cast<float>(nl), static_cast<float>(nv), static_cast<float>(alpha));
                EXPECT_NEAR(got / want, 1.0, 2.0e-5) << "alpha " << alpha << " N.L " << nl << " N.V " << nv;
                EXPECT_EQ(got, pbr_visibility(static_cast<float>(nv), static_cast<float>(nl), static_cast<float>(alpha))) << "symmetric";
                EXPECT_TRUE(std::isfinite(got));
                EXPECT_GT(got, 0.0f);
            }
        }
    }
}

// PB4 -- energy at roughness 1 (TD's MB2 and MB6 at the model's own end). The sun's lobe at alpha 1 is pi D V F N.L = V F N.L (D is 1/pi) with V = 0.5 / (N.L + N.V) there, so with F <= 1 it never
// exceeds 0.5 N.L / (N.L + N.V), which is at most 1/2; it is never negative or not finite, over 5000 seeded sun and eye directions in the whole upper hemisphere including grazing. And the lobe's directional albedo, the sum over sun directions of the
// lobe's reflectance times N.L, is at most 1 for each of several eye angles with a white metal (F = 1 everywhere, the worst case): the white furnace, it cannot reflect more than it receives. (A single
// directional sun's PEAK radiance at roughness 0.04 is not bounded by the incident one: the lobe's peak BRDF is ~1e4 there; the physical bound is this albedo.)
TEST(RenderPbrLite, PB4TheRoughOneLobeIsBoundedAndItsDirectionalAlbedoIsBelowOne) {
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
                EXPECT_LE(out.specular_sun[c], 0.5f * nl / (nl + v.y) + 1.0e-5f) << "N.L " << nl << " metallic " << metallic;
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

// ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
// The bars MB2, MB3 and MB6, restated by Test/Docs against this model (the pi included): the energy of each lobe, the model written again in double from the header's table, and the bounds of a rough
// dielectric's lobe over a named grid.
// ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

namespace {

constexpr double kDPi = 3.14159265358979323846;

// The model of render/pbr_lite.hpp's table, written again from the table alone, in double: the sun's lobe for one channel's F0.
[[nodiscard]] double model_specular(double f0, double roughness, double nl, double nv, double nh, double lh) {
    const double alpha = roughness * roughness, a2 = alpha * alpha;
    const double d = a2 / (kDPi * ((1.0 - nh * nh) + nh * nh * a2) * ((1.0 - nh * nh) + nh * nh * a2));
    const double vis = 0.5 / (nl * std::sqrt(nv * nv * (1.0 - a2) + a2) + nv * std::sqrt(nl * nl * (1.0 - a2) + a2));
    const double x = 1.0 - lh, x2 = x * x;
    const double f = 1.0 * (x2 * x2 * x) + f0 * (1.0 - x2 * x2 * x);
    return kDPi * d * vis * f * nl;
}

// A unit-length eye direction at a given N.V (normal +y), azimuth 0; a sun direction at N.L and an azimuth.
[[nodiscard]] glm::dvec3 on_hemisphere(double cosine, double azimuth) {
    const double s = std::sqrt(std::max(0.0, 1.0 - cosine * cosine));
    return glm::dvec3(s * std::cos(azimuth), cosine, s * std::sin(azimuth));
}

}  // namespace

// PB9 -- MB2 (a) and (c). SKY ONLY (the sun off, a unit uniform sky and ambient, a white base): over 5000 seeded (metallic, roughness, N.V) including roughness 0.04 and grazing views, the reflection is
// at most 1 (+1e-4), at least 0, finite: a true pointwise bound under a uniform sky. And the unit sun's own terms are finite and non-negative over the same 5000; they may exceed 1 (the 8-bit pixel clips)
// and no finite-sun guard is asserted: the roughness floor 0.04 is the guard (measured at MB11).
TEST(RenderPbrLite, PB9TheSkyReflectionIsBelowOneAndTheUnitSunIsFiniteAndNonNegative) {
    std::mt19937 rng(2024u);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    for (int i = 0; i < 5000; ++i) {
        const float metallic = u(rng), roughness = (i % 7 == 0) ? 0.04f : 0.04f + 0.96f * u(rng), nv = (i % 5 == 0) ? 0.02f + 0.03f * u(rng) : 0.02f + 0.98f * u(rng);
        const glm::vec3 v(std::sqrt(1.0f - nv * nv), nv, 0.0f);
        Lighting sky = sun_only(unit(0.3f, 1.0f, 0.2f));
        sky.sun_intensity = 0.0f;
        sky.ambient_color = sky.sky_zenith = sky.sky_horizon = glm::vec3(1.0f);
        const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{metallic, roughness}, sky, n, v);
        for (int c = 0; c < 3; ++c) {
            ASSERT_TRUE(std::isfinite(out.reflection[c])) << i;
            EXPECT_GE(out.reflection[c], 0.0f) << i;
            EXPECT_LE(out.reflection[c], 1.0f + 1.0e-4f) << "metallic " << metallic << " roughness " << roughness << " N.V " << nv;
        }
        const float nl = 0.02f + 0.98f * u(rng), phi = 6.2831853f * u(rng);
        const glm::vec3 l(std::sqrt(1.0f - nl * nl) * std::cos(phi), nl, std::sqrt(1.0f - nl * nl) * std::sin(phi));
        const PbrShaded lit = spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{metallic, roughness}, sun_only(l), n, v);
        for (int c = 0; c < 3; ++c) {
            ASSERT_TRUE(std::isfinite(lit.specular_sun[c]) && std::isfinite(lit.combined()[c])) << i;
            EXPECT_GE(lit.specular_sun[c], 0.0f) << i;
            EXPECT_GE(lit.combined()[c], 0.0f) << i;
        }
    }
}

// PB10 -- MB2 (b), per lobe. For 200 seeded (metallic, roughness, N.V) including roughness 0.04 and N.V down to 0.02, with a white base: the SPECULAR lobe's directional albedo, the integral over the
// incident hemisphere of (the lobe / pi) = D V F N.L, is at most 1 (+1e-3); the diffuse albedo is exactly base x (1 - metallic) (the lead's ruling: metallic 0 is today's Lambert, bit for bit, so a
// dielectric's total is at most 1 + its specular albedo: for a white base at roughness 1, 1.012 at N.V 1 to 1.075 at N.V 0.02); a metal's total (no diffuse) is at most 1. The integral is taken over
// the HALF-VECTOR hemisphere (dOmega_l = 4 (V.H) dOmega_h) with theta_h = atan(alpha x) on a logarithmic x grid, which gives the spike at a small alpha a width of 1 whatever alpha is (as PB2).
TEST(RenderPbrLite, PB10EachLobesDirectionalAlbedoIsBelowOneAndADielectricsTotalIsOnePlusItsSpecular) {
    std::mt19937 rng(99u);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    double worst_spec = 0.0, worst_metal_total = 0.0;
    for (int i = 0; i < 200; ++i) {
        const float metallic = (i % 4 == 0) ? 0.0f : (i % 4 == 1) ? 1.0f : u(rng), roughness = (i % 9 == 0) ? 0.04f : 0.04f + 0.96f * u(rng), nv = (i % 5 == 0) ? 0.02f : 0.02f + 0.98f * u(rng);
        const double alpha = static_cast<double>(roughness) * roughness;
        const glm::dvec3 v = on_hemisphere(nv, 0.0);
        const int nx = 500, nphi = 32;
        const double s0 = std::log(1.0e-3), s1 = std::log(1.0e4), ds = (s1 - s0) / nx;
        double albedo = 0.0;
        for (int ix = 0; ix < nx; ++ix) {
            const double x = std::exp(s0 + (ix + 0.5) * ds), t = alpha * x, theta = std::atan(t);
            const double dtheta = t / (1.0 + t * t) * ds;  // d theta = alpha x / (1 + (alpha x)^2) ds
            for (int ip = 0; ip < nphi; ++ip) {
                const glm::dvec3 h = on_hemisphere(std::cos(theta), (ip + 0.5) / nphi * 2.0 * kDPi);
                const double vh = glm::dot(v, h);
                if (vh <= 0.0) continue;
                const glm::dvec3 l = 2.0 * vh * h - v;
                if (l.y <= 0.0) continue;
                const glm::vec3 lf(static_cast<float>(l.x), static_cast<float>(l.y), static_cast<float>(l.z));
                const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{metallic, roughness}, sun_only(glm::normalize(lf)), n, glm::vec3(v));
                // out.specular_sun.x = pi D V F N.L; the albedo is the integral of D V F N.L over dOmega_l = 4 (V.H) sin(theta_h) d theta_h d phi_h
                albedo += static_cast<double>(out.specular_sun.x) / kDPi * 4.0 * vh * std::sin(theta) * dtheta * (2.0 * kDPi / nphi);
            }
        }
        worst_spec = std::max(worst_spec, albedo);
        EXPECT_LE(albedo, 1.0 + 1.0e-3) << "specular albedo, metallic " << metallic << " roughness " << roughness << " N.V " << nv;
        EXPECT_GE(albedo, 0.0);
        if (metallic == 1.0f) {
            worst_metal_total = std::max(worst_metal_total, albedo);
            EXPECT_LE(albedo, 1.0 + 1.0e-3) << "a metal has no diffuse: its total is its specular albedo";
        }
        // the diffuse albedo: shade_pixel_pbr's diffuse for a unit sun straight overhead and no ambient is base (1 - metallic) N.L = (1 - metallic): the Lambert albedo
        Lighting overhead = sun_only(n);
        const PbrShaded straight = spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{metallic, roughness}, overhead, n, glm::vec3(v));
        EXPECT_EQ(straight.diffuse.x, 1.0f - metallic);
    }
    EXPECT_GT(worst_spec, 0.01);
    EXPECT_GT(worst_metal_total, 0.3) << "the metals' lobes carry real energy";
}

// PB11 -- MB3, the independent model. The model written again in double from the header's table (model_specular above, the diffuse, the damped Fresnel, the sky mix) against shade_pixel_pbr within 1e-4
// relative (and 1e-6 absolute) on 500 seeded configurations: positions in the hemisphere, materials, a sun at any elevation, with a coloured sky and ambient.
TEST(RenderPbrLite, PB11TheModelWrittenAgainInDoubleFromTheHeadersTableAgreesWithinOneTenThousandth) {
    std::mt19937 rng(31337u);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    int lit = 0;
    for (int i = 0; i < 500; ++i) {
        Lighting lighting;
        const float nl = 0.03f + 0.97f * u(rng), nv = 0.03f + 0.97f * u(rng);
        const glm::dvec3 ld = on_hemisphere(nl, 6.2831853 * u(rng)), vd = on_hemisphere(nv, 6.2831853 * u(rng));
        // a random frame per configuration: the normal, the light and the eye are all turned by one random rotation, so the sky reflection (a function of the world direction of the mirror ray) is compared with the
        // independent model at tilted normals and mirror directions of every elevation, not only at an up-facing surface
        const glm::vec3 axis = glm::normalize(glm::vec3(u(rng) - 0.5f, u(rng) - 0.5f, u(rng) - 0.5f) + glm::vec3(0.01f));
        const glm::quat q = glm::angleAxis(6.2831853f * u(rng), axis);
        const glm::vec3 n = glm::normalize(q * glm::vec3(0.0f, 1.0f, 0.0f));
        const glm::vec3 vr = glm::normalize(q * glm::vec3(vd));
        lighting.sun_direction = glm::normalize(q * glm::vec3(ld));
        lighting.sun_intensity = 0.4f + u(rng);
        lighting.sun_color = glm::vec3(0.8f + 0.2f * u(rng), 0.8f + 0.2f * u(rng), 0.7f + 0.3f * u(rng));
        const glm::vec3 base(u(rng), u(rng), u(rng));
        const PbrParams params{u(rng), 0.04f + 0.96f * u(rng)};
        const PbrShaded got = spade::render::shade_pixel_pbr(base, params, lighting, n, vr);
        // the double model
        const glm::dvec3 L = glm::dvec3(lighting.sun_direction), V = glm::dvec3(vr), N = glm::dvec3(n);
        const double ndl = std::max(glm::dot(N, L), 0.0), ndv = std::min(std::max(glm::dot(N, V), 0.0), 1.0);
        const glm::dvec3 sun_color = glm::dvec3(lighting.sun_color) * static_cast<double>(lighting.sun_intensity);
        const glm::dvec3 f0 = glm::dvec3(base) * static_cast<double>(params.metallic) + glm::dvec3(0.04) * (1.0 - static_cast<double>(params.metallic));
        const glm::dvec3 kd = glm::dvec3(base) * (1.0 - static_cast<double>(params.metallic));
        const glm::dvec3 diffuse_sun = kd * sun_color * ndl;
        const glm::dvec3 diffuse = kd * (sun_color * ndl + glm::dvec3(lighting.ambient_color));
        const glm::dvec3 hh = glm::normalize(L + V);
        const double nh = glm::dot(N, hh), lh = glm::dot(L, hh);
        glm::dvec3 spec(0.0);
        for (int c = 0; c < 3; ++c) spec[c] = sun_color[c] * model_specular(f0[c], static_cast<double>(params.roughness), ndl, ndv, nh, lh);
        const glm::dvec3 mirror = N * (2.0 * glm::dot(N, V)) - V;
        const double r = static_cast<double>(params.roughness), r2 = r * r;
        const glm::dvec3 sky = glm::dvec3(spade::render::sky_gradient_color(lighting, glm::vec3(mirror))) * (1.0 - r2) + glm::dvec3(lighting.ambient_color) * r2;
        const double x = 1.0 - ndv, x5 = x * x * x * x * x;
        glm::dvec3 reflection(0.0);
        for (int c = 0; c < 3; ++c) reflection[c] = sky[c] * (std::max(1.0 - r, f0[c]) * x5 + f0[c] * (1.0 - x5));
        const auto close = [&](const glm::vec3& g, const glm::dvec3& w, const char* what) {
            for (int c = 0; c < 3; ++c) EXPECT_NEAR(static_cast<double>(g[c]), w[c], 1.0e-4 * std::abs(w[c]) + 1.0e-6) << what << " config " << i << " channel " << c;
        };
        close(got.diffuse, diffuse, "diffuse");
        close(got.diffuse_sun, diffuse_sun, "diffuse_sun");
        close(got.specular_sun, spec, "specular_sun");
        close(got.reflection, reflection, "reflection");
        // a comparison that can fail: the lobe carried real energy in this configuration (a config whose specular was 0 on both sides would pass the closeness above for nothing)
        if (got.specular_sun.x > 1.0e-5f && spec.x > 1.0e-5) ++lit;
    }
    EXPECT_GE(lit, 450) << "at least 450 of the 500 configurations compared a lobe with energy in it";
}

// PB13 -- MB5, the lobe peaks at the mirror. A white metal (F = 1 everywhere, so only D and V shape the lobe), the light at 20, 45 and 70 degrees from the normal in a plane with the normal, the eye swept through
// that plane in steps of 1 degree from -89 to 89: the argmax of the sun's specular is the mirror eye (the eye at minus the light's angle) within one step, at roughness 0.04 and 0.2. MEASURED beyond that (the
// height-correlated Smith visibility pulls a broad lobe toward grazing): at roughness 0.5 the mirror's lobe is at least 75% of the sweep's maximum for the lights at 20 and 45 degrees and, measured, 0.650 of it at 70
// degrees (9.640 against 14.837, the argmax there the -89 degree end), pinned as at least 0.64; at roughness 1, D is flat (1/pi) and the lobe is F / (4 N.V), so its argmax is the grazing end of the sweep (|argmax| >= 85) for every light. Those last two are pinned as what
// the model does, and reported to the lead as a property of the ruled visibility term, not hidden.
TEST(RenderPbrLite, PB13TheLobePeaksAtTheMirrorEye) {
    using spade::render::PbrParams;
    const glm::vec3 n(0.0f, 0.0f, 1.0f);
    for (const float roughness : {0.04f, 0.2f, 0.5f, 1.0f}) {
        for (const float light_deg : {20.0f, 45.0f, 70.0f}) {
            const double lr = static_cast<double>(light_deg) * 3.14159265358979323846 / 180.0;
            Lighting lighting = sun_only(glm::vec3(static_cast<float>(std::sin(lr)), 0.0f, static_cast<float>(std::cos(lr))));
            double best = -1.0, at_mirror = 0.0;
            int best_deg = 0;
            for (int deg = -89; deg <= 89; ++deg) {
                const double pr = static_cast<double>(deg) * 3.14159265358979323846 / 180.0;
                const glm::vec3 v(static_cast<float>(std::sin(pr)), 0.0f, static_cast<float>(std::cos(pr)));
                const double lobe = static_cast<double>(spade::render::shade_pixel_pbr(glm::vec3(1.0f), PbrParams{1.0f, roughness}, lighting, n, v).specular_sun.x);
                if (lobe > best) {
                    best = lobe;
                    best_deg = deg;
                }
                if (deg == -static_cast<int>(light_deg)) at_mirror = lobe;
            }
            if (roughness <= 0.2f) {
                EXPECT_LE(std::abs(best_deg + static_cast<int>(light_deg)), 1) << "roughness " << roughness << " light " << light_deg << ": the lobe's argmax is at " << best_deg << " degrees, the mirror is at " << -light_deg;
            } else if (roughness == 0.5f) {
                EXPECT_GE(at_mirror, (light_deg < 60.0f ? 0.75 : 0.64) * best) << "light " << light_deg << ": the mirror lobe " << at_mirror << " against the sweep's maximum " << best << " (argmax " << best_deg << ")";
            } else {
                EXPECT_GE(std::abs(best_deg), 85) << "roughness 1, light " << light_deg << ": the flat lobe's argmax " << best_deg << " is the grazing end";
            }
        }
    }
}

// PB14 -- MB3, rotation invariance tested, not assumed. The same configuration with the normal, the light and the eye all turned by one random rotation gives the same sun terms (the diffuse sun and the
// specular lobe: the sky reflection depends on world directions and is left out), within 1e-3 relative, over 300 seeded configurations at roughness 0.2 to 1 and arbitrary rotations.
TEST(RenderPbrLite, PB14TheSunTermsAreTheSameWhenTheWholeConfigurationIsRotated) {
    using spade::render::PbrParams;
    std::mt19937 rng(777u);
    std::uniform_real_distribution<float> u(0.0f, 1.0f);
    int compared = 0;
    for (int i = 0; i < 300; ++i) {
        const float nl = 0.1f + 0.9f * u(rng), nv = 0.1f + 0.9f * u(rng);
        const glm::vec3 n(0.0f, 1.0f, 0.0f);
        const glm::vec3 l(on_hemisphere(nl, 6.2831853 * u(rng))), v(on_hemisphere(nv, 6.2831853 * u(rng)));
        const glm::vec3 axis = glm::normalize(glm::vec3(u(rng) - 0.5f, u(rng) - 0.5f, u(rng) - 0.5f) + glm::vec3(0.01f));
        const glm::quat q = glm::angleAxis(6.2831853f * u(rng), axis);
        const PbrParams params{u(rng), 0.2f + 0.8f * u(rng)};
        const glm::vec3 base(u(rng), u(rng), u(rng));
        const PbrShaded a = spade::render::shade_pixel_pbr(base, params, sun_only(l), n, v);
        const PbrShaded b = spade::render::shade_pixel_pbr(base, params, sun_only(glm::normalize(q * l)), glm::normalize(q * n), glm::normalize(q * v));
        for (int c = 0; c < 3; ++c) {
            EXPECT_NEAR(a.diffuse_sun[c], b.diffuse_sun[c], 1.0e-3f * std::abs(a.diffuse_sun[c]) + 1.0e-5f) << "diffuse_sun config " << i;
            EXPECT_NEAR(a.specular_sun[c], b.specular_sun[c], 1.0e-3f * std::abs(a.specular_sun[c]) + 1.0e-5f) << "specular_sun config " << i;
        }
        if (a.specular_sun.x > 1.0e-4f) ++compared;
    }
    EXPECT_GT(compared, 200) << "most configurations carried a lobe with energy";
}

// PB12 -- MB6 against the model, over a NAMED grid: N.L in [0.2, 1] and N.V in [0.02, 1] every 0.02 (N.L) and at 0.02, 0.05, 0.1, 0.2, ..., 1 (N.V), 24 azimuths of the eye, dielectric F0 0.04,
// roughness 1, a unit sun. (i) the sun's specular is at most 5% of the sun's irradiance (1 for a unit sun) at every view with N.V >= 0.35 (the model's 5% crossing is about 0.31); (ii) at every view
// down to N.V 0.02 it is at most c x N.L, c the double model's own maximum over this grid plus 1%, and the float result equals the double model within 1e-4 relative. Metallic 1 has no diffuse at all
// (PB5), and the roughness floor 0.04 and its cap 1 are accepted and finite (PB7).
TEST(RenderPbrLite, PB12ARoughDielectricsLobeStaysUnderFivePercentOfTheSunAtViewsAboveN_V0p35AndUnderItsOwnBoundDownTo0p02) {
    const glm::vec3 n(0.0f, 1.0f, 0.0f);
    std::vector<double> nvs = {0.02, 0.05, 0.1, 0.2, 0.3, 0.35, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
    double c_double = 0.0, worst_float_ratio = 0.0;
    struct Sample { double nl, nv, az, want; };
    std::vector<Sample> grid;
    for (double nl = 0.2; nl <= 1.0001; nl += 0.02) {
        for (double nv : nvs) {
            for (int a = 0; a < 24; ++a) {
                const double az = (a + 0.5) / 24.0 * 2.0 * kDPi;
                const glm::dvec3 l = on_hemisphere(nl, 0.0), v = on_hemisphere(nv, az), h = glm::normalize(l + v);
                const double want = model_specular(0.04, 1.0, nl, nv, glm::dot(glm::dvec3(n), h), glm::dot(l, h));
                grid.push_back({nl, nv, az, want});
                c_double = std::max(c_double, want / nl);
            }
        }
    }
    for (const Sample& s : grid) {
        const glm::dvec3 l = on_hemisphere(s.nl, 0.0), v = on_hemisphere(s.nv, s.az);
        const PbrShaded out = spade::render::shade_pixel_pbr(glm::vec3(0.7f), PbrParams{0.0f, 1.0f}, sun_only(glm::vec3(l)), n, glm::vec3(v));
        const double got = static_cast<double>(out.specular_sun.x);
        EXPECT_NEAR(got, s.want, 1.0e-4 * s.want + 1.0e-6) << "N.L " << s.nl << " N.V " << s.nv;
        EXPECT_LE(got, 1.01 * c_double * s.nl) << "(ii) N.L " << s.nl << " N.V " << s.nv;
        if (s.nv >= 0.35) {
            EXPECT_LE(got, 0.05) << "(i) 5% of a unit sun's irradiance, N.L " << s.nl << " N.V " << s.nv;
        }
        worst_float_ratio = std::max(worst_float_ratio, got / s.nl);
    }
    EXPECT_GT(c_double, 1.0) << "the bound is not vacuous: the lobe reaches more than N.L at a grazing opposed eye (the model's own maximum over this grid)";
    EXPECT_LT(c_double, 3.0);
    EXPECT_GT(worst_float_ratio, 0.5 * c_double);
}
