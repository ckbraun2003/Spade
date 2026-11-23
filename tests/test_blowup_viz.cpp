#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "../tools/blowup_viz/blowup_viz.hpp"

// ===========================================================================
// The blow-up scaling illustration (tools/blowup_viz/blowup_viz.hpp, O186). Every expectation is a closed form or an independent
// quadrature written here; none calls the library to check itself. The checks the .md cites: divergence-free, exact scaling, the heat
// equation of the exterior, the circulation condition (4.28), the axis regularity, the vorticity as the curl, the peaks.
// ===========================================================================

namespace bv = spade::blowup_viz;

namespace {

constexpr double kPi = 3.14159265358979323846;

[[nodiscard]] double A_of(double h) { return 0.5 + h; }
[[nodiscard]] double D_of(double h) { return 0.5 - h; }

// H(Z) of the paper's (4.29), by an independent quadrature: v = e^y, trapezoid on y (analytic integrand, exponentially convergent).
[[nodiscard]] double reference_heat_h(double z, double h) {
    double sum = 0.0;
    const double dy = 0.01;
    for (int i = -6000; i <= 600; ++i) {
        const double y = static_cast<double>(i) * dy;
        const double v = std::exp(y);
        sum += std::exp(-v + (1.0 + h) * y) * std::pow(1.0 + z * v, -h);
    }
    return sum * dy / std::tgamma(1.0 + h);
}

// The physical point of a similarity point (X, eta) at tau (the paper's map).
struct Pt {
    double r = 0.0;
    double z = 0.0;
};
[[nodiscard]] Pt point_of(double x, double eta, double tau, double h) {
    const double d = 1.0 - eta * eta;
    const double q = tau / d;
    return {std::sqrt(2.0 * q * x), std::pow(q, D_of(h)) * eta};
}

constexpr std::array<double, 3> kHs = {0.005, 0.01, 0.3};

}  // namespace

TEST(BlowupViz, TheParametersAreChecked) {
    EXPECT_EQ(bv::check(bv::Params{}), nullptr);
    bv::Params p;
    for (const double h : {0.005, 0.01, 0.3, 0.45}) {
        p.h = h;
        EXPECT_EQ(bv::check(p), nullptr) << h;
    }
    for (const double h : {0.0, -0.1, 0.5, 0.9, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
        p.h = h;
        EXPECT_NE(bv::check(p), nullptr) << h;
    }
    p = bv::Params{};
    p.x_v = p.x_b;  // U = V0 = 0 must start strictly inside the exterior's edge
    EXPECT_NE(bv::check(p), nullptr);
    p = bv::Params{};
    p.x_blend = p.x_b + 1.0;
    EXPECT_NE(bv::check(p), nullptr);
    p = bv::Params{};
    p.c_inf = 0.0;
    EXPECT_NE(bv::check(p), nullptr);
    p = bv::Params{};
    p.eta_h = 1.0;
    EXPECT_NE(bv::check(p), nullptr);
    p = bv::Params{};
    p.u_amp = -1.0;
    EXPECT_NE(bv::check(p), nullptr);
}

TEST(BlowupViz, QSolvesThePapersRelation) {
    for (const double h : kHs) {
        for (const double z : {0.0, 0.01, 0.5, 3.0, -2.0}) {
            for (const double tau : {1.0, 1e-2, 1e-4}) {
                const double q = bv::solve_q(z, tau, h);
                ASSERT_TRUE(std::isfinite(q)) << h << " " << z << " " << tau;
                const double residual = q - z * z * std::pow(q, 2.0 * h) - tau;
                EXPECT_LE(std::fabs(residual), 1e-12 * std::fmax(1.0, q)) << h << " " << z << " " << tau;
                EXPECT_GE(q, std::pow(std::fabs(z), 1.0 / D_of(h)) * (1.0 - 1e-12));  // q > |z|^(1/D)
                EXPECT_EQ(q, bv::solve_q(-z, tau, h));                                  // even in z
            }
        }
        EXPECT_NEAR(bv::solve_q(0.0, 1e-4, h), 1e-4, 1e-18);  // at z = 0, q = tau
    }
}

TEST(BlowupViz, TheSimilarityCoordinatesRoundTrip) {
    for (const double h : kHs) {
        const bv::Field f(bv::Params{.h = h});
        for (const double tau : {1e-1, 1e-3}) {
            for (const double r : {0.0, 0.01, 0.2}) {
                for (const double z : {-0.05, 0.0, 0.02, 0.4}) {
                    const bv::Similarity s = f.similarity(r, z, tau);
                    ASSERT_TRUE(std::isfinite(s.q)) << h << " " << r << " " << z << " " << tau;
                    EXPECT_NEAR(s.q * (1.0 - s.eta * s.eta), tau, 1e-12 * tau);
                    EXPECT_NEAR(std::pow(s.q, D_of(h)) * s.eta, z, 1e-12 * std::fmax(std::fabs(z), 1e-3));
                    EXPECT_NEAR(s.x, r * r / (2.0 * s.q), 1e-12 * std::fmax(s.x, 1e-6));
                    EXPECT_LT(std::fabs(s.eta), 1.0);
                }
            }
        }
    }
}

// The exact scaling at a similarity point: u_theta, u_z ~ tau^-(1/2+h), u_r ~ tau^-1/2, r ~ tau^(1/2), z ~ tau^(1/2-h).
TEST(BlowupViz, TheFieldScalesExactlyAtASimilarityPoint) {
    for (const double h : kHs) {
        const bv::Field f(bv::Params{.h = h});
        for (const auto& [x, eta] : {std::pair{1.3, 0.4}, std::pair{0.5, -0.7}, std::pair{3.4, 0.1}, std::pair{6.0, 0.55}}) {
            const double d = 1.0 - eta * eta;
            double swirl[2], axial[2], radial[2], rr[2], zz[2];
            const double taus[2] = {1e-2, 1e-4};
            for (int i = 0; i < 2; ++i) {
                const Pt p = point_of(x, eta, taus[i], h);
                const bv::Cyl u = f.velocity_cyl(p.r, p.z, taus[i]);
                swirl[i] = u.theta * std::pow(taus[i], A_of(h));
                axial[i] = u.z * std::pow(taus[i], A_of(h));
                radial[i] = u.r * std::pow(taus[i], 0.5);
                rr[i] = p.r / std::sqrt(taus[i]);
                zz[i] = p.z / std::pow(taus[i], D_of(h));
            }
            EXPECT_NEAR(swirl[1], swirl[0], 1e-9 * std::fabs(swirl[0]) + 1e-300) << h << " " << x << " " << eta;
            EXPECT_NEAR(axial[1], axial[0], 1e-9 * std::fabs(axial[0]) + 1e-300);
            EXPECT_NEAR(radial[1], radial[0], 1e-9 * std::fabs(radial[0]) + 1e-300);
            EXPECT_NEAR(rr[1], rr[0], 1e-12 * rr[0]);
            EXPECT_NEAR(zz[1], zz[0], 1e-12 * std::fabs(zz[0]) + 1e-300);
            // and the closed forms: u_theta tau^A = d^A E, u_z tau^A = d^A U, u_r tau^(1/2) = V0 sqrt(d) / sqrt(2X)
            EXPECT_NEAR(swirl[0], std::pow(d, A_of(h)) * f.E(x, eta), 1e-9 * std::fabs(swirl[0]));
            EXPECT_NEAR(axial[0], std::pow(d, A_of(h)) * f.U(x, eta), 1e-9 * std::fabs(axial[0]) + 1e-14);
            EXPECT_NEAR(radial[0], f.V0(x, eta) * std::sqrt(d) / std::sqrt(2.0 * x), 1e-9 * std::fabs(radial[0]) + 1e-14);
        }
    }
}

// Incompressibility at the profile level: (V0)_X = L^-1 (2 A eta U - d U_eta + 2 eta X U_X) (the paper's line under (4.7)).
TEST(BlowupViz, TheProfileObeysTheIncompressibilityIdentity) {
    for (const double h : kHs) {
        const bv::Field f(bv::Params{.h = h});
        const double a = A_of(h);
        for (const double x : {0.4, 1.1, 2.2, 2.9}) {
            for (const double eta : {-0.8, -0.2, 0.3, 0.75}) {
                const double e = 1e-5;
                const double v0x = (f.V0(x + e, eta) - f.V0(x - e, eta)) / (2.0 * e);
                const double ux = (f.U(x + e, eta) - f.U(x - e, eta)) / (2.0 * e);
                const double ue = (f.U(x, eta + e) - f.U(x, eta - e)) / (2.0 * e);
                const double d = 1.0 - eta * eta;
                const double l = 1.0 - 2.0 * h * eta * eta;
                const double rhs = (2.0 * a * eta * f.U(x, eta) - d * ue + 2.0 * eta * x * ux) / l;
                EXPECT_NEAR(v0x, rhs, 1e-6 * (std::fabs(rhs) + 1e-3)) << h << " " << x << " " << eta;
            }
        }
        for (const double eta : {-0.5, 0.6}) {  // the core's flow vanishes where the exterior starts
            for (const double x : {3.0, 3.5, 4.0, 7.0}) {
                EXPECT_EQ(f.U(x, eta), 0.0);
                EXPECT_EQ(f.V0(x, eta), 0.0);
            }
        }
    }
}

// The velocity field is divergence-free in physical space (central differences, away from the axis). The central differences' own
// truncation error is O(step^2) (measured while writing this test: the residual fell by 100 for every 10 in the step, from 8.5e-5 to
// 8.5e-9 of the scale at one point), so the check is twofold: the residual at the step is small, AND a step ten times smaller
// shrinks it by about 100 (a field with a real divergence would not shrink).
TEST(BlowupViz, TheVelocityFieldIsDivergenceFree) {
    for (const double h : {0.005, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        for (const double tau : {1e-2, 1e-3}) {
            for (const double x : {0.3, 1.0, 2.5, 3.5, 6.0}) {
                for (const double eta : {-0.8, -0.3, 0.2, 0.6}) {
                    for (const double theta : {0.7, 2.1}) {
                        const Pt p = point_of(x, eta, tau, h);
                        const double x1 = p.r * std::cos(theta);
                        const double x2 = p.r * std::sin(theta);
                        const auto residual = [&](double step) {  // |div u| over the sum of the three terms' sizes
                            const double dr = step * std::sqrt(tau);
                            const double dz = step * std::pow(tau, D_of(h));
                            const double dudx = (f.velocity(x1 + dr, x2, p.z, tau).x - f.velocity(x1 - dr, x2, p.z, tau).x) / (2.0 * dr);
                            const double dvdy = (f.velocity(x1, x2 + dr, p.z, tau).y - f.velocity(x1, x2 - dr, p.z, tau).y) / (2.0 * dr);
                            const double dwdz = (f.velocity(x1, x2, p.z + dz, tau).z - f.velocity(x1, x2, p.z - dz, tau).z) / (2.0 * dz);
                            return std::fabs(dudx + dvdy + dwdz) / (std::fabs(dudx) + std::fabs(dvdy) + std::fabs(dwdz) + 1e-12);
                        };
                        const double coarse = residual(1e-4);
                        const double fine = residual(1e-5);
                        EXPECT_LE(coarse, 1e-5) << "h " << h << " tau " << tau << " X " << x << " eta " << eta << " theta " << theta;
                        EXPECT_LE(fine, coarse / 30.0 + 1e-10)
                            << "the residual must fall with the step squared: h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    }
                }
            }
        }
    }
}

TEST(BlowupViz, TheHeatFunctionMatchesAnIndependentQuadratureAndItsLimits) {
    for (const double h : kHs) {
        const bv::Field f(bv::Params{.h = h});
        EXPECT_NEAR(f.heat_h(0.0), 1.0, 1e-14);
        double previous = 2.0;
        for (const double z : {1e-8, 1e-3, 0.1, 1.0, 10.0, 1e3, 1e8}) {
            const double ref = reference_heat_h(z, h);
            EXPECT_NEAR(f.heat_h(z), ref, 1e-9 * ref) << h << " " << z;
            EXPECT_LT(f.heat_h(z), previous) << "H falls with Z";
            previous = f.heat_h(z);
        }
        // the large-Z law H ~ Z^-h / Gamma(1+h)
        EXPECT_NEAR(f.heat_h(1e12) * std::pow(1e12, h) * std::tgamma(1.0 + h), 1.0, 1e-6);
        // the slope at 0: H'(0) = -h (1 + h)
        const double z = 1e-7;
        EXPECT_NEAR((1.0 - f.heat_h(z)) / z, h * (1.0 + h), 1e-5 * h);
    }
}

// The exterior (X >= X_b) is the exact radial heat solution: u_theta = c_inf s^-A H(2 tau / s), s = r^2/2, no z, no radial or axial flow.
TEST(BlowupViz, TheExteriorIsTheExactRadialHeatSolution) {
    for (const double h : {0.005, 0.3}) {
        const bv::Params params{.h = h, .c_inf = 1.7};
        const bv::Field f(params);
        const double a = A_of(h);
        for (const double tau : {1e-2, 1e-3}) {
            for (const double r_over : {4.0, 6.0, 12.0}) {  // r = r_over sqrt(tau): X = r_over^2 / 2 at z = 0 (>= X_b = 4 by 8, 18, 72)
                const double r = r_over * std::sqrt(tau);
                const bv::Cyl u = f.velocity_cyl(r, 0.0, tau);
                const double s = 0.5 * r * r;
                const double expected = 1.7 * std::pow(s, -a) * reference_heat_h(2.0 * tau / s, h);
                EXPECT_NEAR(u.theta, expected, 1e-8 * expected) << h << " " << tau << " " << r_over;
                EXPECT_EQ(u.r, 0.0);
                EXPECT_EQ(u.z, 0.0);
                // no z: another height with X still in the exterior
                const bv::Cyl w = f.velocity_cyl(r, 0.3 * std::pow(tau, D_of(h)), tau);
                EXPECT_NEAR(w.theta, u.theta, 1e-9 * u.theta);
                // the heat equation d_t u = u_rr + u_r / r - u / r^2 with t = 1 - tau (viscosity 1), by central differences
                const double er = 1e-4 * r;
                const double et = 1e-4 * tau;
                const double ut = -(f.velocity_cyl(r, 0.0, tau + et).theta - f.velocity_cyl(r, 0.0, tau - et).theta) / (2.0 * et);
                const double up = f.velocity_cyl(r + er, 0.0, tau).theta;
                const double um = f.velocity_cyl(r - er, 0.0, tau).theta;
                const double lap = (up - 2.0 * u.theta + um) / (er * er) + (up - um) / (2.0 * er * r) - u.theta / (r * r);
                EXPECT_NEAR(ut, lap, 2e-5 * (std::fabs(ut) + std::fabs(lap))) << h << " " << tau << " " << r_over;
            }
        }
    }
}

// The angular-momentum moment condition (4.28): the integral over X of H - H_pow is zero for every eta, with H = sqrt(2X) E and
// H_pow = sqrt(2X) c_inf X^-A. By an independent quadrature: the core's part on [0, X_b] by Gauss-Legendre panels, the exterior's by
// u = ln X with the analytic tail 1 - H(Z) ~ h(1+h) Z beyond X = 1e8.
TEST(BlowupViz, TheCirculationConditionHolds) {
    // 8-point Gauss-Legendre on [-1, 1]
    constexpr std::array<double, 8> xs = {-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
                                          0.1834346424956498,  0.5255324099163290,  0.7966664774136267,  0.9602898564975363};
    constexpr std::array<double, 8> ws = {0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
                                          0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763};
    for (const double h : {0.005, 0.3}) {
        const bv::Params params{.h = h};
        const bv::Field f(params);
        const double a = A_of(h);
        for (const double eta : {0.0, 0.5, -0.9, 0.99}) {
            const double d = 1.0 - eta * eta;
            // E sqrt(2X) is smooth (E ~ sqrt(X) at the axis); the power law's sqrt(2X) c X^-A = sqrt(2) c X^-h is integrated exactly, so no
            // quadrature meets the singularity at X = 0 (an 8-point rule on it was 1e-4 off at h = 0.3).
            const auto integrand = [&](double x) { return std::sqrt(2.0 * x) * f.E(x, eta); };
            double core = -std::sqrt(2.0) * params.c_inf * std::pow(params.x_b, 1.0 - h) / (1.0 - h);
            double lo = 0.0;
            for (const double hi : {0.01, 0.1, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0}) {
                for (int k = 0; k < 8; ++k) {
                    const double x = 0.5 * (hi - lo) * xs[k] + 0.5 * (hi + lo);
                    core += 0.5 * (hi - lo) * ws[k] * integrand(x);
                }
                lo = hi;
            }
            // the exterior from X_b to 1e8 in u = ln X (8-point Gauss panels, each about one unit of u wide: the integrand is analytic in
            // u, so 136 nodes are far under the 1e-5 bound; 4000 trapezoid nodes cost 6.8 s in release and a debug build is slower), then
            // the analytic tail
            double tail = 0.0;
            const double u0 = std::log(params.x_b);
            const double u1 = std::log(1e8);
            const int panels = static_cast<int>(std::ceil(u1 - u0));
            for (int pnl = 0; pnl < panels; ++pnl) {
                const double ua = u0 + (u1 - u0) * pnl / panels;
                const double ub = u0 + (u1 - u0) * (pnl + 1) / panels;
                for (int k = 0; k < 8; ++k) {
                    const double x = std::exp(0.5 * (ub - ua) * xs[k] + 0.5 * (ub + ua));
                    const double v = std::sqrt(2.0 * x) * params.c_inf * std::pow(x, -a) * (reference_heat_h(2.0 * d / x, h) - 1.0) * x;
                    tail += 0.5 * (ub - ua) * ws[k] * v;
                }
            }
            tail += -2.0 * std::sqrt(2.0) * params.c_inf * d * (1.0 + h) * std::pow(1e8, -h);
            const double scale = std::sqrt(2.0) * params.c_inf * std::pow(params.x_b, 0.5 - a + 1.0) / (1.5 - a);  // int_0^Xb H_pow dX
            EXPECT_NEAR(core + tail, 0.0, 1e-5 * scale) << "h " << h << " eta " << eta;
        }
    }
}

TEST(BlowupViz, TheCoreIsSmoothAtTheAxisAndTheSwirlHasOneSign) {
    for (const double h : {0.005, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        const double tau = 1e-3;
        for (const double z : {-0.002, 0.0, 0.0015}) {
            const double r1 = 1e-4 * std::sqrt(tau);
            const double r2 = 1e-6 * std::sqrt(tau);
            const double s1 = f.velocity_cyl(r1, z, tau).theta / r1;
            const double s2 = f.velocity_cyl(r2, z, tau).theta / r2;
            EXPECT_GT(s2, 0.0);
            EXPECT_NEAR(s1, s2, 1e-6 * s2) << "u_theta / r is finite on the axis";
            const bv::Vec3 on_axis = f.velocity(0.0, 0.0, z, tau);
            EXPECT_EQ(on_axis.x, 0.0);
            EXPECT_EQ(on_axis.y, 0.0);
            EXPECT_TRUE(std::isfinite(on_axis.z));
        }
        for (const double x : {0.01, 0.3, 1.0, 2.5, 3.9, 4.1, 10.0, 1e3}) {  // one sign everywhere, through the blend and the exterior
            for (const double eta : {-0.95, -0.4, 0.0, 0.5, 0.9}) {
                EXPECT_GT(f.E(x, eta), 0.0) << x << " " << eta;
            }
        }
    }
}

// The vorticity is the curl of the velocity.
TEST(BlowupViz, TheVorticityIsTheCurlOfTheVelocity) {
    for (const double h : {0.005, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        const double tau = 1e-3;
        for (const double x : {0.4, 1.2, 2.6, 3.5, 5.0}) {
            for (const double eta : {-0.7, 0.1, 0.5}) {
                const double theta = 1.1;
                const Pt p = point_of(x, eta, tau, h);
                const double x1 = p.r * std::cos(theta);
                const double x2 = p.r * std::sin(theta);
                const double dr = 1e-4 * std::sqrt(tau);
                const double dz = 1e-4 * std::pow(tau, D_of(h));
                const auto u = [&](double a, double b, double c) { return f.velocity(a, b, c, tau); };
                const double wx = (u(x1, x2 + dr, p.z).z - u(x1, x2 - dr, p.z).z) / (2.0 * dr) -
                                  (u(x1, x2, p.z + dz).y - u(x1, x2, p.z - dz).y) / (2.0 * dz);
                const double wy = (u(x1, x2, p.z + dz).x - u(x1, x2, p.z - dz).x) / (2.0 * dz) -
                                  (u(x1 + dr, x2, p.z).z - u(x1 - dr, x2, p.z).z) / (2.0 * dr);
                const double wz = (u(x1 + dr, x2, p.z).y - u(x1 - dr, x2, p.z).y) / (2.0 * dr) -
                                  (u(x1, x2 + dr, p.z).x - u(x1, x2 - dr, p.z).x) / (2.0 * dr);
                const bv::Vec3 w = f.vorticity(x1, x2, p.z, tau);
                const double mag = std::sqrt(wx * wx + wy * wy + wz * wz);
                EXPECT_NEAR(w.x, wx, 1e-5 * mag) << h << " " << x << " " << eta;
                EXPECT_NEAR(w.y, wy, 1e-5 * mag);
                EXPECT_NEAR(w.z, wz, 1e-5 * mag);
                EXPECT_NEAR(f.vorticity_magnitude(x1, x2, p.z, tau), mag, 1e-5 * mag);
            }
        }
    }
}

// The peaks (for the readouts) are the field's maxima: a sample of the field, refined by a search of the test's own, equals them.
TEST(BlowupViz, ThePeaksAreTheMaximaOfTheField) {
    for (const double h : {0.005, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        for (const double tau : {1e-2, 1e-4}) {
            double best_speed = 0.0;
            double best_vort = 0.0;
            double sp_x = 0.0, sp_e = 0.0, vo_x = 0.0, vo_e = 0.0;
            for (int ix = 0; ix < 160; ++ix) {
                const double x = ix == 0 ? 0.0 : 0.005 * std::pow(1.045, ix);  // the axis, then 0.005 to ~ 5.9
                for (int ie = -48; ie <= 48; ++ie) {
                    const double eta = ie * 0.02;
                    const Pt p = point_of(x, eta, tau, h);
                    const bv::Vec3 u = f.velocity(p.r, 0.0, p.z, tau);
                    const double sp = std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
                    const double vo = f.vorticity_magnitude(p.r, 0.0, p.z, tau);
                    if (sp > best_speed) {
                        best_speed = sp;
                        sp_x = x;
                        sp_e = eta;
                    }
                    if (vo > best_vort) {
                        best_vort = vo;
                        vo_x = x;
                        vo_e = eta;
                    }
                }
            }
            // The coarse grid (4.5% in X, 0.02 in eta) can miss a sharp peak by a few tenths of a percent: refine each best sample by a
            // shrinking pattern search of this test's own, then the library's peak must equal the refined maximum.
            const auto refine = [&](const auto& value, double x0, double e0) {
                double x = x0, e = e0, best = value(x, e);
                double sx = 0.045, se = 0.02;  // steps in ln X (a factor) and in eta
                for (int it = 0; it < 200 && (sx > 1e-9 || se > 1e-9); ++it) {
                    bool moved = false;
                    for (const double fx : {std::exp(sx), std::exp(-sx), 1.0}) {
                        for (const double de : {-se, 0.0, se}) {
                            const double xn = x * fx, en = e + de;
                            if (!(xn > 0.0) || !(std::fabs(en) < 0.999)) continue;
                            const double v = value(xn, en);
                            if (v > best) {
                                best = v;
                                x = xn;
                                e = en;
                                moved = true;
                            }
                        }
                    }
                    if (!moved) {
                        sx *= 0.5;
                        se *= 0.5;
                    }
                }
                return best;
            };
            const auto speed_at = [&](double x, double e) {
                const Pt p = point_of(x, e, tau, h);
                const bv::Vec3 u = f.velocity(p.r, 0.0, p.z, tau);
                return std::sqrt(u.x * u.x + u.y * u.y + u.z * u.z);
            };
            const auto vort_at = [&](double x, double e) {
                const Pt p = point_of(x, e, tau, h);
                return f.vorticity_magnitude(p.r, 0.0, p.z, tau);
            };
            const double refined_speed = refine(speed_at, sp_x, sp_e);
            const double refined_vort = refine(vort_at, vo_x, vo_e);
            EXPECT_GE(refined_speed, best_speed);
            EXPECT_GE(refined_vort, best_vort);
            EXPECT_NEAR(f.peak_speed(tau), refined_speed, 1e-5 * refined_speed) << h << " " << tau;
            EXPECT_NEAR(f.peak_vorticity(tau), refined_vort, 1e-5 * refined_vort) << h << " " << tau;
        }
    }
}

TEST(BlowupViz, TheExtentAndTheAspectFollowTheScalings) {
    for (const double h : kHs) {
        const bv::Params params{.h = h};
        const bv::Field f(params);
        const double d_h = 1.0 - params.eta_h * params.eta_h;
        for (const double tau : {1e-1, 1e-3, 1e-4}) {
            const bv::Extent e = f.extent(tau);
            EXPECT_NEAR(e.core_radius, std::sqrt(2.0 * tau * params.x_b), 1e-12 * e.core_radius);
            EXPECT_NEAR(e.core_half_height, std::pow(tau / d_h, D_of(h)) * params.eta_h, 1e-12 * e.core_half_height);
            EXPECT_GT(e.exterior_radius, e.core_radius);
            const double edge = f.velocity_cyl(e.exterior_radius, 0.0, tau).theta;
            EXPECT_NEAR(edge, 0.01 * f.peak_speed(tau), 1e-6 * edge);  // the swirl there is 1% of the peak speed
            EXPECT_NEAR(f.core_aspect(tau), e.core_half_height / e.core_radius, 1e-12);
        }
        // the aspect grows as tau^-h
        EXPECT_NEAR(f.core_aspect(1e-4) / f.core_aspect(1e-2), std::pow(1e-4 / 1e-2, -h), 1e-12);
    }
}

TEST(BlowupViz, TheFieldIsDeterministicAndTheRegimeIsStated) {
    const bv::Field a(bv::Params{.h = 0.01});
    const bv::Field b(bv::Params{.h = 0.01});
    for (const double tau : {1e-1, 1e-4}) {
        const bv::Vec3 ua = a.velocity(0.01, 0.002, 0.003, tau);
        const bv::Vec3 ub = b.velocity(0.01, 0.002, 0.003, tau);
        EXPECT_EQ(std::memcmp(&ua, &ub, sizeof ua), 0);
        const double pa = a.peak_speed(tau);
        const double pb = b.peak_speed(tau);
        EXPECT_EQ(std::memcmp(&pa, &pb, sizeof pa), 0);
    }
    const std::string text = bv::regime_statement();
    EXPECT_NE(text.find("tau"), std::string::npos);
    EXPECT_NE(text.find("stand-in"), std::string::npos);
}

// ===========================================================================
// The velocity gradient and the Q-criterion (physics/blowup-q). Each of the nine cylindrical components is pinned to a Richardson-extrapolated
// central difference of the VELOCITY at a step of 1e-4 of the local scale (the field's own derivative is never called), at points on purpose:
// the axis, the smooth step's edges (X = 2 and 4), the bump's edge (X = 3, where psi's derivatives are large), far out (X = 40), eta near the
// ends. Measured while writing this test (a standalone scan over h, tau, X, eta; the worst case is the exaggerated h = 0.45 at X = 2.9,
// eta = 0.95): h <= 0.3 agrees to 1.1e-8 of the largest entry and Q to 4.8e-11 of its scale; h = 0.45 to 6e-7 and 1.7e-9.
// ===========================================================================

namespace {

struct FdGradient {
    double g[9];  // rr rt rz tr tt tz zr zt zz (G_ij = d u_i / d x_j in the cylindrical basis, taken at theta = 0 from the Cartesian velocity)
};

[[nodiscard]] FdGradient fd_gradient(const bv::Field& f, double r, double z, double tau, double rs, double zs) {
    const auto d = [&](int axis, int comp, double st) {
        const bv::Vec3 p = f.velocity(r + (axis == 0 ? st : 0.0), axis == 1 ? st : 0.0, z + (axis == 2 ? st : 0.0), tau);
        const bv::Vec3 m = f.velocity(r - (axis == 0 ? st : 0.0), axis == 1 ? -st : 0.0, z - (axis == 2 ? st : 0.0), tau);
        const double* a = &p.x;
        const double* b = &m.x;
        return (a[comp] - b[comp]) / (2.0 * st);
    };
    const auto rich = [&](int axis, int comp) {
        const double st = 1e-4 * (axis == 2 ? zs : rs);
        return (4.0 * d(axis, comp, 0.5 * st) - d(axis, comp, st)) / 3.0;
    };
    // at theta = 0: u_r = u_x1, u_theta = u_x2; d_r = d/dx1, (1/r) d_theta = d/dx2
    return {{rich(0, 0), rich(1, 0), rich(2, 0), rich(0, 1), rich(1, 1), rich(2, 1), rich(0, 2), rich(1, 2), rich(2, 2)}};
}

}  // namespace

TEST(BlowupViz, TheVelocityGradientAndQMatchRichardsonDifferencesOfTheVelocity) {
    for (const double h : {0.005, 0.1, 0.3, 0.45}) {
        const bv::Field f(bv::Params{.h = h});
        const double tol_g = h > 0.4 ? 2e-6 : 5e-8;  // of the largest entry; the exaggerated h = 0.45 has a steeper axial scale
        const double tol_q = h > 0.4 ? 1e-8 : 1e-9;  // of the square of that entry
        double worst_g = 0.0;
        double worst_q = 0.0;
        for (const double tau : {1e-4, 1e-2, 0.3}) {
            for (const double x : {0.0, 0.05, 0.5, 1.9, 2.0, 2.1, 2.9, 2.99, 3.0, 3.01, 3.5, 4.0, 4.1, 8.0, 40.0}) {
                for (const double eta : {-0.9, -0.5, 0.0, 0.3, 0.7, 0.95}) {
                    const Pt p = point_of(x, eta, tau, h);
                    const double q = tau / (1.0 - eta * eta);
                    const FdGradient ref = fd_gradient(f, p.r, p.z, tau, std::sqrt(q), std::pow(q, D_of(h)));
                    const bv::Gradient g = f.velocity_gradient_cyl(p.r, p.z, tau);
                    const double got[9] = {g.rr, g.rt, g.rz, g.tr, g.tt, g.tz, g.zr, g.zt, g.zz};
                    double scale = 0.0;
                    for (const double v : ref.g) scale = std::fmax(scale, std::fabs(v));
                    ASSERT_GT(scale, 0.0);
                    for (int i = 0; i < 9; ++i) {
                        ASSERT_TRUE(std::isfinite(got[i])) << "entry " << i << " (std::fmax would hide a NaN): h " << h << " tau " << tau << " X " << x << " eta " << eta;
                        worst_g = std::fmax(worst_g, std::fabs(got[i] - ref.g[i]) / scale);
                    }
                    const double tr2 = ref.g[0] * ref.g[0] + ref.g[4] * ref.g[4] + ref.g[8] * ref.g[8] +
                                       2.0 * (ref.g[1] * ref.g[3] + ref.g[2] * ref.g[6] + ref.g[5] * ref.g[7]);
                    const double q_got = f.q_criterion(p.r, 0.0, p.z, tau);
                    ASSERT_TRUE(std::isfinite(q_got)) << "Q: h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    worst_q = std::fmax(worst_q, std::fabs(q_got + 0.5 * tr2) / (scale * scale));
                }
            }
        }
        EXPECT_LE(worst_g, tol_g) << "h " << h << ": the gradient's worst entry error, of the largest entry";
        EXPECT_LE(worst_q, tol_q) << "h " << h << ": Q's worst error, of the square of the largest entry";
    }
}

// The gradient is the field's own derivative in three more ways: trace-free (the field is incompressible), curl = the library's vorticity, and
// the d_z u_z that incompressibility supplies equals the direct derivative of the axial velocity.
TEST(BlowupViz, TheGradientIsTraceFreeItsCurlIsTheVorticityAndQIsMinusHalfTheTraceOfItsSquare) {
    for (const double h : {0.005, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        for (const double tau : {1e-3, 0.1}) {
            for (const double x : {0.0, 0.3, 1.0, 2.5, 3.4, 6.0}) {
                for (const double eta : {-0.8, 0.0, 0.4, 0.9}) {
                    const Pt p = point_of(x, eta, tau, h);
                    const bv::Gradient g = f.velocity_gradient_cyl(p.r, p.z, tau);
                    const bv::Cyl w = f.vorticity_cyl(p.r, p.z, tau);
                    const double scale = std::fabs(g.rr) + std::fabs(g.tt) + std::fabs(g.zz) + std::fabs(g.rz) + std::fabs(g.zr) +
                                         std::fabs(g.tr) + std::fabs(g.rt) + std::fabs(g.tz) + 1e-300;
                    EXPECT_NEAR(g.rr + g.tt + g.zz, 0.0, 1e-13 * scale);
                    EXPECT_EQ(g.zt, 0.0) << "an axisymmetric field has no d_theta u_z";
                    // omega_r = G_zt - G_tz, omega_theta = G_rz - G_zr, omega_z = G_tr - G_rt; the vorticity's own stencils are 1e-3 wide
                    EXPECT_NEAR(w.r, g.zt - g.tz, 2e-6 * scale) << "h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    EXPECT_NEAR(w.theta, g.rz - g.zr, 2e-6 * scale) << "h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    EXPECT_NEAR(w.z, g.tr - g.rt, 2e-6 * scale) << "h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    // Q = 1/4 |omega|^2 - 1/2 |S|^2 (|Omega|_F^2 = |omega|^2 / 2), and -1/2 tr(G^2): two forms of one number
                    const double s_rt = 0.5 * (g.rt + g.tr);
                    const double s_rz = 0.5 * (g.rz + g.zr);
                    const double s_tz = 0.5 * (g.tz + g.zt);
                    const double s2 = g.rr * g.rr + g.tt * g.tt + g.zz * g.zz + 2.0 * (s_rt * s_rt + s_rz * s_rz + s_tz * s_tz);
                    const double om2 = (g.zt - g.tz) * (g.zt - g.tz) + (g.rz - g.zr) * (g.rz - g.zr) + (g.tr - g.rt) * (g.tr - g.rt);
                    const double q_ref = 0.25 * om2 - 0.5 * s2;
                    EXPECT_NEAR(f.q_criterion(p.r, 0.0, p.z, tau), q_ref, 1e-12 * scale * scale);
                    // the d_z u_z of incompressibility against the direct derivative of u_z
                    EXPECT_NEAR(f.d_z_uz_direct(p.r, p.z, tau), g.zz, 1e-10 * scale);
                }
            }
        }
    }
    const bv::Field f(bv::Params{.h = 0.01});
    EXPECT_TRUE(std::isnan(f.velocity_gradient_cyl(-1.0, 0.0, 0.1).rr)) << "a negative radius is refused with NaN, as the others do";
    EXPECT_TRUE(std::isnan(f.q_criterion(1.0, 0.0, 0.0, -0.1))) << "a non-positive tau likewise";
}

// ===========================================================================
// The tables a port reads (Field::gpu_tables()): the heat tables and the core's kappa(d), re-read here by this file's own 6-point Lagrange and
// barycentric interpolation, and compared with the library's values. A port that copies the tables and these two read rules gets the library's field.
// ===========================================================================

namespace {

// The 6-point Lagrange read of a log-tabulated function at u, written out here (not the library's detail::Table::at).
[[nodiscard]] double lagrange6(double u0, double du, const std::vector<double>& v, double u) {
    const double t = (u - u0) / du;
    long k = static_cast<long>(std::floor(t)) - 2;
    const long n = static_cast<long>(v.size());
    k = std::max(0L, std::min(k, n - 6));
    double sum = 0.0;
    for (long a = 0; a < 6; ++a) {
        double l = 1.0;
        for (long b = 0; b < 6; ++b) {
            if (b != a) l *= (t - static_cast<double>(k + b)) / static_cast<double>(a - b);
        }
        sum += l * v[static_cast<std::size_t>(k + a)];
    }
    return sum;
}

[[nodiscard]] double barycentric(const std::vector<double>& nodes, const std::vector<double>& values, double d) {
    double num = 0.0;
    double den = 0.0;
    const std::size_t n = nodes.size();
    for (std::size_t j = 0; j < n; ++j) {
        if (d == nodes[j]) return values[j];
        const double w = ((j % 2 == 0) ? 1.0 : -1.0) * ((j == 0 || j == n - 1) ? 0.5 : 1.0);
        num += w / (d - nodes[j]) * values[j];
        den += w / (d - nodes[j]);
    }
    return num / den;
}

}  // namespace

TEST(BlowupViz, TheTablesAPortReadsAreTheLibrarysAndTheTwoReadRulesReproduceIt) {
    for (const double h : {0.005, 0.1, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        const bv::GpuTables t = f.gpu_tables();
        EXPECT_EQ(t.params.h, h);
        ASSERT_EQ(t.d_table.v.size(), t.h_table.v.size());
        EXPECT_EQ(static_cast<long>(t.d_table.v.size()), std::lround((t.u_max - t.u_min) / t.du) + 1) << "the table spans [u_min, u_max] in steps of du";
        EXPECT_EQ(t.u_min, -40.0);
        EXPECT_EQ(t.u_max, 35.0);
        EXPECT_EQ(t.du, 0.04);
        EXPECT_EQ(t.d_table.u0, t.u_min);
        EXPECT_EQ(t.h_table.u0, t.u_min);
        EXPECT_EQ(t.d_table.du, t.du);
        // Z <= 1: H = 1 - exp(d_table); Z > 1: H = exp(h_table); beyond u_max the closed form
        for (const double z : {1e-12, 1e-6, 1e-3, 0.05, 0.3, 0.9999, 1.0, 1.0001, 2.0, 30.0, 1e4, 1e9, 1e14, 1e16}) {
            const double u = std::log(z);
            double h_read = 0.0;
            double defect_read = 0.0;
            if (z <= 1.0) {
                defect_read = std::exp(lagrange6(t.d_table.u0, t.d_table.du, t.d_table.v, u));
                h_read = 1.0 - defect_read;
            } else if (u > t.u_max) {
                h_read = std::pow(z, -h) / std::tgamma(1.0 + h);
                defect_read = 1.0 - h_read;
            } else {
                h_read = std::exp(lagrange6(t.h_table.u0, t.h_table.du, t.h_table.v, u));
                defect_read = 1.0 - h_read;
            }
            EXPECT_NEAR(h_read, f.heat_h(z), 1e-13 * std::fabs(f.heat_h(z))) << "h " << h << " Z " << z;
            if (z <= 1.0) {
                EXPECT_NEAR(defect_read, f.heat_defect(z), 1e-13 * std::fabs(f.heat_defect(z))) << "h " << h << " Z " << z;
            }
        }
        // kappa: 25 Chebyshev-Lobatto nodes in d = 1 - eta^2 from 0 to 1, symmetric about 1/2
        ASSERT_EQ(t.kappa_nodes.size(), 25u);
        ASSERT_EQ(t.kappa_values.size(), 25u);
        EXPECT_EQ(t.kappa_nodes.front(), 0.0);
        EXPECT_EQ(t.kappa_nodes.back(), 1.0);
        for (std::size_t j = 0; j < 25; ++j) {
            EXPECT_NEAR(t.kappa_nodes[j], 0.5 * (1.0 - std::cos(kPi * static_cast<double>(j) / 24.0)), 1e-15);
            EXPECT_GT(t.kappa_values[j], 0.0) << "kappa is positive (the core's swirl has one sign)";
        }
        // the core F(X, eta) for X below the blend start is kappa(d) exp(-X / x_scale): read it from the tables and compare with the library's F
        for (const double eta : {-0.95, -0.4, 0.0, 0.6, 0.99}) {
            const double x = 0.7;
            const double d = 1.0 - eta * eta;
            const double got = barycentric(t.kappa_nodes, t.kappa_values, d) * std::exp(-x / t.params.x_scale);
            EXPECT_NEAR(got, f.F(x, eta), 1e-13 * std::fabs(f.F(x, eta))) << "h " << h << " eta " << eta;
        }
    }
}

// ===========================================================================
// The angular velocity Omega = u_theta / r (the paper's F, its Section 7.1), the quantity the paper's page figure colours: finite on the axis, where
// u_theta / r from velocity_cyl is 0 / 0.
// ===========================================================================

TEST(BlowupViz, TheAngularVelocityIsUThetaOverRAwayFromTheAxisAndTheLimitOnIt) {
    for (const double h : {0.005, 0.1, 0.3}) {
        const bv::Field f(bv::Params{.h = h});
        for (const double tau : {1e-4, 1e-2, 0.3}) {
            for (const double x : {0.05, 0.5, 1.5, 2.9, 3.5, 6.0, 40.0}) {
                for (const double eta : {-0.8, 0.0, 0.5, 0.9}) {
                    const Pt p = point_of(x, eta, tau, h);
                    const double om = f.angular_velocity(p.r, p.z, tau);
                    const double u = f.velocity_cyl(p.r, p.z, tau).theta;
                    ASSERT_TRUE(std::isfinite(om)) << "h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    EXPECT_NEAR(om, u / p.r, 1e-13 * std::fabs(u / p.r)) << "h " << h << " tau " << tau << " X " << x << " eta " << eta;
                    // the gradient's -u_theta / r entry is the same number with the opposite sign
                    EXPECT_NEAR(om, -f.velocity_gradient_cyl(p.r, p.z, tau).rt, 1e-13 * std::fabs(om));
                }
            }
        }
        // on the axis: finite, positive, and the limit of u_theta / r (X^2 corrections at 1e-6 of the core radius are below 1e-11)
        for (const double tau : {1e-4, 1e-2, 0.3}) {
            for (const double eta : {-0.8, 0.0, 0.5, 0.9}) {
                const Pt p = point_of(1.0, eta, tau, h);
                const double axis = f.angular_velocity(0.0, p.z, tau);
                ASSERT_TRUE(std::isfinite(axis));
                EXPECT_GT(axis, 0.0);
                const double r_small = 1e-6 * std::sqrt(2.0 * tau);
                const double near_axis = f.velocity_cyl(r_small, p.z, tau).theta / r_small;
                EXPECT_NEAR(axis, near_axis, 1e-9 * axis) << "h " << h << " tau " << tau << " eta " << eta;
            }
        }
        // the exact scaling at a similarity point: Omega at tau / 10 with the radius times 10^-1/2 and the height times 10^-(1/2 - h) is 10^(1 + h) times larger
        const double tau = 0.1;
        const Pt a = point_of(1.3, 0.4, tau, h);
        const Pt b = point_of(1.3, 0.4, tau / 10.0, h);
        EXPECT_NEAR(f.angular_velocity(b.r, b.z, tau / 10.0) / f.angular_velocity(a.r, a.z, tau), std::pow(10.0, 1.0 + h), 1e-11 * std::pow(10.0, 1.0 + h));
    }
    const bv::Field f(bv::Params{.h = 0.01});
    EXPECT_TRUE(std::isnan(f.angular_velocity(-1.0, 0.0, 0.1))) << "a negative radius is refused with NaN, as the others do";
    EXPECT_TRUE(std::isnan(f.angular_velocity(1.0, 0.0, 0.0))) << "and a non-positive tau";
    EXPECT_TRUE(std::isnan(f.angular_velocity(1.0, 0.0, -0.1)));
}
