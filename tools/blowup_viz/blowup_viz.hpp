#pragma once

// ---------------------------------------------------------------------------
// blowup_viz.hpp -- a SCALING ILLUSTRATION of the swirl in OpenAI's reported forced blow-up construction for the idealised incompressible
// Navier-Stokes equations (2026; "Finite time blowup for Navier-Stokes"; a forced flow; not independently verified). O186, Cameron's O189.
//
// WHAT IS THE PAPER'S and what is OURS (the only honest reading of this library):
//   the paper's (exact):  the similarity map tau = 1 - t = q (1 - eta^2), z = q^D eta, X = r^2 / (2 q), with A = 1/2 + h, D = 1/2 - h,
//                         0 < h < 1/100 (eq. 4.1, p.24); the leading-field form u_theta = q^-A E, u_z = q^-A U, r u_r = V0 (4.3);
//                         incompressibility V0 = (X/L)(2 eta U - 2 D eta A_X(U) - d d_eta A_X(U)) (4.7), d = 1 - eta^2, L = 1 - 2 h eta^2;
//                         the exterior X >= X_b: U = V0 = 0 and E = c_inf X^-A H(2d/X), H(Z) = (1/Gamma(1+h)) int_0^inf e^-v v^h (1+Zv)^-h dv
//                         (4.29, p.33), i.e. the exact radial heat solution c_inf s^-A H(2 tau/s), s = r^2/2.
//   OURS (a stand-in):    the CORE, X < X_b: a smooth positive swirl and a small axial flow that are NOT the paper's profile. The paper's
//                         profile exists by a construction (Theorem 4.6, Lemmas 4.7 to 4.11, the appendices) that gives no numbers; this
//                         core satisfies its regularity at the axis (E = sqrt(2X) F, F > 0 smooth), U = V0 = 0 beyond X_v, the zero
//                         angular-momentum-moment condition (4.28), and nothing else: NOT the stress, cone or flatness conditions (ii) to
//                         (iv) and NOT the reserved patches (vi). h is a PARAMETER (the paper's bound is h < 1/100; the formulas hold to 0.45
//                         for an exaggerated picture, which must be labelled), and so are c_inf, X_b, X_v and the core's shape.
//   The leading field only: the paper's corrections (relative q^(2nh), the oscillatory waves and the force that drives them) are not here.
//
// THE CORE. F(X, eta) = E / sqrt(2X):  (1 - w(X)) kappa(d) exp(-X / x_scale) + w(X) c_inf X^-A H(2d/X) / sqrt(2X), with w a C-infinity step
// from 0 at X_blend to 1 at X_b, and kappa(d) (d = 1 - eta^2) the one constant per eta that makes the angular-momentum moment
// int_0^inf (H - H_pow) dX vanish, H = sqrt(2X) E, H_pow = sqrt(2X) c_inf X^-A (4.28). The axial flow is U = u_amp eta psi'(X) with
// psi = X^2 b(X/X_v), b(s) = exp(1 - 1/(1 - s^2)) (zero for |s| >= 1): its radial mean is zero beyond X_v, so V0 = 0 there too.
//
// Units: the paper's (viscosity 1, blow-up at t = 1; tau = 1 - t). Coordinates: the paper's right-handed cylindrical (r, theta, z) and
// Cartesian (x1, x2, z), the swirl axis along z. A renderer maps its own up axis to z.
//
// Pure functions in double, deterministic (fixed iteration counts, no clocks, no randomness); header-only; uses libm (pow, exp, lgamma), so
// it lives under tools/ and not under engine/.
// ---------------------------------------------------------------------------

#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace spade::blowup_viz {

struct Params {
    double h = 0.005;       // the paper's h: 0 < h < 1/100 for the construction; up to 0.45 here for an exaggerated, labelled picture
    double c_inf = 1.0;     // the exterior's amplitude (the paper's c_inf > 0)
    double x_b = 4.0;       // the exterior's inner edge X_b (the paper's X_b)
    double x_v = 3.0;       // U = V0 = 0 beyond X_v (0 < X_v < X_b)
    double x_blend = 2.0;   // the core's swirl is blended into the exterior's between X_blend and X_b (0 < X_blend < X_b)
    double x_scale = 1.0;   // the core's radial scale in X
    double u_amp = 0.3;     // the axial profile's amplitude (0 for a pure swirl)
    double eta_h = 0.9;     // the eta at which the core's half-height is read
};

// nullptr when the parameters are usable, else the reason.
[[nodiscard]] inline const char* check(const Params& p) noexcept {
    const auto fin = [](double v) { return std::isfinite(v); };
    if (!fin(p.h) || !(p.h > 0.0 && p.h <= 0.45)) return "blowup_viz: h must be in (0, 0.45]";
    if (!fin(p.c_inf) || !(p.c_inf > 0.0)) return "blowup_viz: c_inf must be positive";
    if (!fin(p.x_b) || !(p.x_b > 0.0)) return "blowup_viz: x_b must be positive";
    if (!fin(p.x_v) || !(p.x_v > 0.0 && p.x_v < p.x_b)) return "blowup_viz: x_v must be in (0, x_b)";
    if (!fin(p.x_blend) || !(p.x_blend > 0.0 && p.x_blend < p.x_b)) return "blowup_viz: x_blend must be in (0, x_b)";
    if (!fin(p.x_scale) || !(p.x_scale > 0.0)) return "blowup_viz: x_scale must be positive";
    if (!fin(p.u_amp) || !(p.u_amp >= 0.0)) return "blowup_viz: u_amp must not be negative";
    if (!fin(p.eta_h) || !(p.eta_h > 0.0 && p.eta_h < 1.0)) return "blowup_viz: eta_h must be in (0, 1)";
    return nullptr;
}

struct Similarity {
    double q = std::numeric_limits<double>::quiet_NaN();
    double eta = std::numeric_limits<double>::quiet_NaN();
    double x = std::numeric_limits<double>::quiet_NaN();  // X
};

struct Cyl {
    double r = std::numeric_limits<double>::quiet_NaN();      // radial component (u_r or omega_r)
    double theta = std::numeric_limits<double>::quiet_NaN();  // azimuthal component
    double z = std::numeric_limits<double>::quiet_NaN();      // axial component
};

struct Vec3 {
    double x = std::numeric_limits<double>::quiet_NaN();
    double y = std::numeric_limits<double>::quiet_NaN();
    double z = std::numeric_limits<double>::quiet_NaN();
};

// The velocity gradient G_ij = d u_i / d x_j in the cylindrical orthonormal basis (r, theta, z) at a point: the first index is the component of the
// velocity, the second the direction of the derivative. For this axisymmetric swirl G_zt (d u_z / (r d theta)) is zero.
struct Gradient {
    double rr = std::numeric_limits<double>::quiet_NaN();
    double rt = std::numeric_limits<double>::quiet_NaN();  // (d_theta u_r - u_theta) / r = -u_theta / r
    double rz = std::numeric_limits<double>::quiet_NaN();
    double tr = std::numeric_limits<double>::quiet_NaN();
    double tt = std::numeric_limits<double>::quiet_NaN();  // (d_theta u_theta + u_r) / r = u_r / r
    double tz = std::numeric_limits<double>::quiet_NaN();
    double zr = std::numeric_limits<double>::quiet_NaN();
    double zt = 0.0;
    double zz = std::numeric_limits<double>::quiet_NaN();
};

struct Extent {
    double core_radius = 0.0;       // r at z = 0 where X = X_b: sqrt(2 tau X_b)
    double core_half_height = 0.0;  // |z| where |eta| = eta_h
    double exterior_radius = 0.0;   // r at z = 0 where the swirl falls to 1% of the peak speed at this tau
};

// root of q - z^2 q^(2h) = tau with q > |z|^(1/D): the paper's q(z, tau) (p.24 to 25). tau > 0, 0 < h < 1/2. The function g(q) = q - z^2
// q^(2h) - tau is convex and increasing there (g' = L >= 1 - 2h), g(|z|^(1/D)) = -tau, so Newton from q = |z|^(1/D) + tau / (1 - 2h)
// (where g >= 0) falls monotonically onto the root.
[[nodiscard]] inline double solve_q(double z, double tau, double h) noexcept {
    if (!(tau > 0.0) || !(h > 0.0 && h < 0.5) || !std::isfinite(z)) return std::numeric_limits<double>::quiet_NaN();
    const double z2 = z * z;
    const double q0 = z == 0.0 ? 0.0 : std::pow(std::fabs(z), 1.0 / (0.5 - h));
    double q = q0 + tau / (1.0 - 2.0 * h);
    for (int i = 0; i < 200; ++i) {
        const double qp = std::pow(q, 2.0 * h);
        const double g = q - z2 * qp - tau;
        const double gp = 1.0 - 2.0 * h * z2 * qp / q;
        const double step = g / gp;
        q -= step;
        if (std::fabs(step) <= 1e-16 * q) break;
    }
    return q;
}

namespace detail {

[[nodiscard]] inline double smooth_step(double s) noexcept {  // C-infinity: 0 for s <= 0, 1 for s >= 1
    if (s <= 0.0) return 0.0;
    if (s >= 1.0) return 1.0;
    const double a = std::exp(-1.0 / s);
    const double b = std::exp(-1.0 / (1.0 - s));
    return a / (a + b);
}

// n-point Gauss-Legendre on [-1, 1] by Newton on P_n.
inline void gauss_legendre(int n, std::vector<double>& x, std::vector<double>& w) {
    x.assign(static_cast<std::size_t>(n), 0.0);
    w.assign(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < (n + 1) / 2; ++i) {
        double z = std::cos(3.14159265358979323846 * (i + 0.75) / (n + 0.5));
        double pp = 1.0;
        for (int it = 0; it < 100; ++it) {
            double p1 = 1.0;
            double p2 = 0.0;
            for (int j = 0; j < n; ++j) {
                const double p3 = p2;
                p2 = p1;
                p1 = ((2.0 * j + 1.0) * z * p2 - j * p3) / (j + 1.0);
            }
            pp = n * (z * p1 - p2) / (z * z - 1.0);
            const double dz = p1 / pp;
            z -= dz;
            if (std::fabs(dz) < 1e-16) break;
        }
        x[static_cast<std::size_t>(i)] = -z;
        x[static_cast<std::size_t>(n - 1 - i)] = z;
        w[static_cast<std::size_t>(i)] = 2.0 / ((1.0 - z * z) * pp * pp);
        w[static_cast<std::size_t>(n - 1 - i)] = w[static_cast<std::size_t>(i)];
    }
}

// A function tabulated at u0 + k du, read by 6-point Lagrange interpolation (the stencil clamped inside the table).
struct Table {
    double u0 = 0.0;
    double du = 1.0;
    std::vector<double> v;
    [[nodiscard]] double at(double u) const noexcept {
        const double t = (u - u0) / du;
        long k = static_cast<long>(std::floor(t)) - 2;
        const long n = static_cast<long>(v.size());
        if (k < 0) k = 0;
        if (k > n - 6) k = n - 6;
        double sum = 0.0;
        for (int a = 0; a < 6; ++a) {
            double l = 1.0;
            for (int b = 0; b < 6; ++b) {
                if (b != a) l *= (t - static_cast<double>(k + b)) / static_cast<double>(a - b);
            }
            sum += l * v[static_cast<std::size_t>(k + a)];
        }
        return sum;
    }
};

}  // namespace detail

// What Field builds privately and a port to another device must read, not recompute (O186's GPU sampling pass): the two heat tables, the kernel's
// constants and the core's kappa(d). References into the Field; valid as long as it is.
//   d_table.v[k] = ln(1 - H(Z_k)) and h_table.v[k] = ln H(Z_k) at u_k = u_min + k du, Z_k = exp(u_k) (the 1 - H table is the one used for Z <= 1,
//   where H = 1 - exp(d_table.at(ln Z)) avoids the cancellation; the H table for Z > 1: H = exp(h_table.at(ln Z)); past u_max, H = Z^-h / Gamma(1 + h);
//   H(0) = 1). `at` is detail::Table::at: u -> t = (u - u0) / du, k = floor(t) - 2 clamped to [0, n - 6], the 6-point Lagrange interpolant through
//   v[k .. k+5]. kappa(d): barycentric interpolation through (kappa_nodes[j], kappa_values[j]), the 25 Chebyshev-Lobatto nodes
//   d_j = (1 - cos(pi j / 24)) / 2 with weights (-1)^j, halved at both ends; an exact node returns its value.
struct GpuTables {
    const detail::Table& d_table;
    const detail::Table& h_table;
    double u_min;
    double u_max;
    double du;
    const std::vector<double>& kappa_nodes;
    const std::vector<double>& kappa_values;
    const Params& params;
};

class Field {
public:
    explicit Field(const Params& p) : p_(p) {
        valid_ = check(p) == nullptr;
        if (!valid_) return;
        detail::gauss_legendre(16, gx_, gw_);
        build_heat_tables();
        build_kappa();
    }
    [[nodiscard]] const Params& params() const noexcept { return p_; }
    [[nodiscard]] bool valid() const noexcept { return valid_; }

    // The similarity coordinates of a point (r >= 0, z, tau > 0).
    [[nodiscard]] Similarity similarity(double r, double z, double tau) const noexcept {
        if (!valid_) return {};
        Similarity s;
        s.q = solve_q(z, tau, p_.h);
        s.eta = z * std::pow(s.q, -(0.5 - p_.h));
        s.x = r * r / (2.0 * s.q);
        return s;
    }

    // H(Z) of (4.29), Z >= 0.
    [[nodiscard]] double heat_h(double z) const noexcept {
        if (!valid_ || !(z >= 0.0)) return std::numeric_limits<double>::quiet_NaN();
        if (z == 0.0) return 1.0;
        return z <= 1.0 ? 1.0 - defect(z) : heat_large(z);
    }
    // 1 - H(Z), without the cancellation, Z >= 0.
    [[nodiscard]] double heat_defect(double z) const noexcept {
        if (!valid_ || !(z >= 0.0)) return std::numeric_limits<double>::quiet_NaN();
        if (z == 0.0) return 0.0;
        return z <= 1.0 ? defect(z) : 1.0 - heat_large(z);
    }

    // The profile (X >= 0, eta in [-1, 1]). F = E / sqrt(2X) is smooth on the axis; E = sqrt(2X) F; V0 = X v0.
    [[nodiscard]] double F(double x, double eta) const noexcept {
        if (!valid_) return std::numeric_limits<double>::quiet_NaN();
        const double d = std::fmax(0.0, 1.0 - eta * eta);
        const double w = detail::smooth_step((x - p_.x_blend) / (p_.x_b - p_.x_blend));
        double f = (1.0 - w) * kappa(d) * std::exp(-x / p_.x_scale);
        if (w > 0.0) f += w * exterior_f(x, d);
        return f;
    }
    [[nodiscard]] double E(double x, double eta) const noexcept { return std::sqrt(2.0 * x) * F(x, eta); }
    [[nodiscard]] double exterior_E(double x, double eta) const noexcept {
        if (!valid_) return std::numeric_limits<double>::quiet_NaN();
        return std::sqrt(2.0 * x) * exterior_f(x, std::fmax(0.0, 1.0 - eta * eta));
    }
    [[nodiscard]] double U(double x, double eta) const noexcept {
        if (!valid_) return std::numeric_limits<double>::quiet_NaN();
        return p_.u_amp * eta * psi_prime(x);
    }
    // v0 = V0 / X, smooth on the axis.
    [[nodiscard]] double v0(double x, double eta) const noexcept {
        if (!valid_) return std::numeric_limits<double>::quiet_NaN();
        const double l = 1.0 - 2.0 * p_.h * eta * eta;
        return p_.u_amp * (2.0 * eta * eta * psi_prime(x) / l - x * bump(x / p_.x_v));
    }
    [[nodiscard]] double V0(double x, double eta) const noexcept { return x * v0(x, eta); }

    // The velocity and vorticity at (r, z, tau), in cylindrical components and in Cartesian ones about the z axis.
    [[nodiscard]] Cyl velocity_cyl(double r, double z, double tau) const noexcept {
        if (!valid_) return {};
        const Similarity s = similarity(r, z, tau);
        const double qa = std::pow(s.q, -(0.5 + p_.h));
        Cyl u;
        u.theta = qa * E(s.x, s.eta);
        u.z = qa * U(s.x, s.eta);
        u.r = r > 0.0 ? V0(s.x, s.eta) / r : 0.0;
        return u;
    }
    [[nodiscard]] Cyl vorticity_cyl(double r, double z, double tau) const noexcept {
        if (!valid_) return {};
        const Similarity s = similarity(r, z, tau);
        return vorticity_at(s.x, s.eta, s.q, r);
    }
    [[nodiscard]] Vec3 velocity(double x1, double x2, double z, double tau) const noexcept {
        const double r = std::hypot(x1, x2);
        const Cyl u = velocity_cyl(r, z, tau);
        const double c = r > 0.0 ? x1 / r : 1.0;
        const double s = r > 0.0 ? x2 / r : 0.0;
        return {u.r * c - u.theta * s, u.r * s + u.theta * c, u.z};
    }
    [[nodiscard]] Vec3 vorticity(double x1, double x2, double z, double tau) const noexcept {
        const double r = std::hypot(x1, x2);
        const Cyl w = vorticity_cyl(r, z, tau);
        const double c = r > 0.0 ? x1 / r : 1.0;
        const double s = r > 0.0 ? x2 / r : 0.0;
        return {w.r * c - w.theta * s, w.r * s + w.theta * c, w.z};
    }
    [[nodiscard]] double vorticity_magnitude(double x1, double x2, double z, double tau) const noexcept {
        const Cyl w = vorticity_cyl(std::hypot(x1, x2), z, tau);
        return std::sqrt(w.r * w.r + w.theta * w.theta + w.z * w.z);
    }

    // The velocity gradient at (r >= 0, z, tau), in cylindrical components. The paper's chain rule through q(z, tau) and eta = z q^-D is exact; the
    // profile pieces F, v0 and U are differentiated in X and eta by the same 5-point stencils vorticity does. No division by r: every entry is
    // smooth on the axis (u_theta / r = q^-(A+1/2) F, d_r u_theta = q^-(A+1/2) (F + 2 X F_X), u_r / r = v0 / 2q). d_z u_z comes from
    // incompressibility, -(d_r u_r + u_r / r), which the tests check against the direct derivative.
    [[nodiscard]] Gradient velocity_gradient_cyl(double r, double z, double tau) const noexcept {
        if (!valid_ || !(r >= 0.0)) return {};
        const Similarity s = similarity(r, z, tau);
        const double h = p_.h;
        const double a = 0.5 + h;
        const double dd = 0.5 - h;
        const double q = s.q;
        const double x = s.x;
        const double eta = s.eta;
        const double l = 1.0 - 2.0 * h * eta * eta;
        const double qz = 2.0 * z * std::pow(q, 2.0 * h) / l;  // d q / d z at fixed tau
        const double ez = std::pow(q, -dd) - dd * eta * qz / q;  // d eta / d z
        const auto dx = [&](auto&& f) {
            const double e = 1e-4 * (0.1 + x);
            return (-f(x + 2.0 * e, eta) + 8.0 * f(x + e, eta) - 8.0 * f(x - e, eta) + f(x - 2.0 * e, eta)) / (12.0 * e);
        };
        const auto de = [&](auto&& f) {
            const double e = 1e-4;
            return (-f(x, eta + 2.0 * e) + 8.0 * f(x, eta + e) - 8.0 * f(x, eta - e) + f(x, eta - 2.0 * e)) / (12.0 * e);
        };
        const auto fF = [this](double xx, double ee) { return F(xx, ee); };
        const auto fU = [this](double xx, double ee) { return U(xx, ee); };
        const auto fV = [this](double xx, double ee) { return v0(xx, ee); };
        const double f0 = F(x, eta);
        const double fx = dx(fF);
        const double fe = de(fF);
        const double v0v = v0(x, eta);
        const double v0x = dx(fV);
        const double v0e = de(fV);
        const double ux = dx(fU);
        const double sx = std::sqrt(2.0 * x);
        const double qa = std::pow(q, -a);
        const double qa2 = std::pow(q, -a - 0.5);
        Gradient g;
        g.rt = -qa2 * f0;                          // -u_theta / r
        g.tr = qa2 * (f0 + 2.0 * x * fx);          // d_r u_theta
        g.tz = qa * sx * (-(a + 0.5) * (qz / q) * f0 - (qz / q) * x * fx + fe * ez);  // d_z u_theta
        g.rr = (0.5 * v0v + x * v0x) / q;          // d_r u_r
        g.tt = v0v / (2.0 * q);                    // u_r / r
        g.rz = r / (2.0 * q) * (-(qz / q) * (x * v0x + v0v) + v0e * ez);  // d_z u_r
        g.zr = qa * ux * r / q;                    // d_r u_z
        g.zz = -(g.rr + g.tt);                     // by incompressibility
        return g;
    }
    // The direct d_z u_z, for the test that the incompressibility used above holds: q^-A (-A (q_z / q) U + U_X X_z + U_eta eta_z).
    [[nodiscard]] double d_z_uz_direct(double r, double z, double tau) const noexcept {
        const Similarity s = similarity(r, z, tau);
        const double h = p_.h;
        const double a = 0.5 + h;
        const double dd = 0.5 - h;
        const double q = s.q, x = s.x, eta = s.eta;
        const double l = 1.0 - 2.0 * h * eta * eta;
        const double qz = 2.0 * z * std::pow(q, 2.0 * h) / l;
        const double xz = -x * qz / q;
        const double ez = std::pow(q, -dd) - dd * eta * qz / q;
        const auto fU = [this](double xx, double ee) { return U(xx, ee); };
        const double e1 = 1e-4 * (0.1 + x);
        const double ux = (-fU(x + 2.0 * e1, eta) + 8.0 * fU(x + e1, eta) - 8.0 * fU(x - e1, eta) + fU(x - 2.0 * e1, eta)) / (12.0 * e1);
        const double e2 = 1e-4;
        const double ue = (-fU(x, eta + 2.0 * e2) + 8.0 * fU(x, eta + e2) - 8.0 * fU(x, eta - e2) + fU(x, eta - 2.0 * e2)) / (12.0 * e2);
        return std::pow(q, -a) * (-a * (qz / q) * U(x, eta) + ux * xz + ue * ez);
    }
    // Q = -1/2 tr(G^2) = 1/2 (|Omega|^2 - |S|^2) at a Cartesian point (x1, x2, z): the Q-criterion.
    [[nodiscard]] double q_criterion(double x1, double x2, double z, double tau) const noexcept {
        const Gradient g = velocity_gradient_cyl(std::hypot(x1, x2), z, tau);
        const double tr2 = g.rr * g.rr + g.tt * g.tt + g.zz * g.zz + 2.0 * (g.rt * g.tr + g.rz * g.zr + g.tz * g.zt);
        return -0.5 * tr2;
    }

    // The angular velocity Omega = u_theta / r = q^-(1 + h) F(X, eta) (the paper's F, Section 7.1: "F is angular velocity"): finite on the axis, where
    // velocity_cyl's u_theta / r is 0 / 0. NaN for r < 0 or tau <= 0.
    [[nodiscard]] double angular_velocity(double r, double z, double tau) const noexcept {
        if (!valid_ || !(r >= 0.0) || !(tau > 0.0)) return std::numeric_limits<double>::quiet_NaN();
        const Similarity s = similarity(r, z, tau);
        return std::pow(s.q, -(1.0 + p_.h)) * F(s.x, s.eta);
    }

    [[nodiscard]] GpuTables gpu_tables() const noexcept { return {d_table_, h_table_, kUMin, kUMax, kDu, kappa_nodes_, kappa_values_, p_}; }

    // The field's peaks over all space at tau (a maximum over the similarity coordinates, refined), for the readouts.
    [[nodiscard]] double peak_speed(double tau) const noexcept {
        return peak(tau, [this](double x, double eta, double t) { return speed_at(x, eta, t); });
    }
    [[nodiscard]] double peak_vorticity(double tau) const noexcept {
        return peak(tau, [this](double x, double eta, double t) { return vorticity_norm_at(x, eta, t); });
    }

    // The core's extent at tau, and its aspect z/r (core_half_height / core_radius at eta_h and X_b), which grows as tau^-h.
    [[nodiscard]] Extent extent(double tau) const noexcept {
        Extent e;
        if (!valid_ || !(tau > 0.0)) return e;
        const double d_h = 1.0 - p_.eta_h * p_.eta_h;
        e.core_radius = std::sqrt(2.0 * tau * p_.x_b);
        e.core_half_height = std::pow(tau / d_h, 0.5 - p_.h) * p_.eta_h;
        const double target = 0.01 * peak_speed(tau);
        const auto swirl = [&](double r) { return velocity_cyl(r, 0.0, tau).theta; };
        double lo = e.core_radius;
        if (swirl(lo) <= target) {
            e.exterior_radius = lo;
            return e;
        }
        double hi = lo;
        for (int i = 0; i < 80 && swirl(hi) > target; ++i) hi *= 2.0;
        for (int i = 0; i < 200; ++i) {  // bisection on the monotone exterior swirl
            const double mid = 0.5 * (lo + hi);
            (swirl(mid) > target ? lo : hi) = mid;
        }
        e.exterior_radius = 0.5 * (lo + hi);
        return e;
    }
    [[nodiscard]] double core_aspect(double tau) const noexcept {
        const Extent e = extent(tau);
        return e.core_radius > 0.0 ? e.core_half_height / e.core_radius : std::numeric_limits<double>::quiet_NaN();
    }

private:
    static constexpr double kUMin = -40.0;  // ln Z of the tables
    static constexpr double kUMax = 35.0;
    static constexpr double kDu = 0.04;

    [[nodiscard]] static double bump(double s) noexcept {
        return (s > -1.0 && s < 1.0) ? std::exp(1.0 - 1.0 / (1.0 - s * s)) : 0.0;
    }
    // psi = X^2 b(X / X_v); psi'(X) = b (2X - 2 X^3 / (X_v^2 (1 - s^2)^2)).
    [[nodiscard]] double psi_prime(double x) const noexcept {
        const double s = x / p_.x_v;
        if (!(s > -1.0 && s < 1.0)) return 0.0;
        const double om = 1.0 - s * s;
        return bump(s) * (2.0 * x - 2.0 * x * x * x / (p_.x_v * p_.x_v * om * om));
    }

    // The exterior's F = c_inf X^-A H(2d/X) / sqrt(2X).
    [[nodiscard]] double exterior_f(double x, double d) const noexcept {
        return p_.c_inf * std::pow(x, -(0.5 + p_.h)) * heat_h(2.0 * d / x) / std::sqrt(2.0 * x);
    }

    // H(Z) for Z > 1, and the table of 1 - H for Z <= 1 (log-tabulated; below the table the first-order law h (1+h) Z).
    [[nodiscard]] double heat_large(double z) const noexcept {
        const double u = std::log(z);
        if (u > kUMax) return std::pow(z, -p_.h) / std::tgamma(1.0 + p_.h);
        return std::exp(h_table_.at(u));
    }
    [[nodiscard]] double defect(double z) const noexcept {
        const double u = std::log(z);
        if (u < kUMin) return p_.h * (1.0 + p_.h) * z;
        return std::exp(d_table_.at(u));
    }

    // The integral of e^-v v^h w(Zv) / Gamma(1+h) with v = e^y (trapezoid in y: exponentially convergent), for H and for 1 - H.
    [[nodiscard]] double heat_quad(double z, bool defect_form) const noexcept {
        const double h = p_.h;
        const double dy = 0.125;
        double sum = 0.0;
        for (int i = -340; i <= 36; ++i) {
            const double y = static_cast<double>(i) * dy;
            const double v = std::exp(y);
            const double weight = std::exp(-v + (1.0 + h) * y);
            const double zv = z * v;
            sum += weight * (defect_form ? -std::expm1(-h * std::log1p(zv)) : std::exp(-h * std::log1p(zv)));
        }
        return sum * dy / std::tgamma(1.0 + h);
    }

    void build_heat_tables() {
        const int n = static_cast<int>(std::lround((kUMax - kUMin) / kDu)) + 1;
        d_table_.u0 = kUMin;
        d_table_.du = kDu;
        h_table_.u0 = kUMin;
        h_table_.du = kDu;
        d_table_.v.resize(static_cast<std::size_t>(n));
        h_table_.v.resize(static_cast<std::size_t>(n));
        for (int k = 0; k < n; ++k) {
            const double u = kUMin + kDu * k;
            const double z = std::exp(u);
            d_table_.v[static_cast<std::size_t>(k)] = std::log(heat_quad(z, true));
            h_table_.v[static_cast<std::size_t>(k)] = std::log(heat_quad(z, false));
        }
    }

    // kappa(d) at Chebyshev-Lobatto nodes in d in [0, 1], then barycentric interpolation. kappa makes int (H - H_pow) dX = 0:
    //   kappa I1 = -int_0^Xb H_pow (w H(2d/X) - 1) dX + int_Xb^inf H_pow (1 - H(2d/X)) dX,  I1 = int_0^Xb (1 - w) 2X exp(-X/s) dX.
    void build_kappa() {
        const int n = 24;
        kappa_nodes_.resize(static_cast<std::size_t>(n + 1));
        kappa_values_.resize(static_cast<std::size_t>(n + 1));
        for (int j = 0; j <= n; ++j) {
            const double d = 0.5 * (1.0 - std::cos(3.14159265358979323846 * j / n));
            kappa_nodes_[static_cast<std::size_t>(j)] = d;
            kappa_values_[static_cast<std::size_t>(j)] = kappa_exact(d);
        }
    }
    [[nodiscard]] double kappa(double d) const noexcept {
        const std::size_t n = kappa_nodes_.size();
        double num = 0.0;
        double den = 0.0;
        for (std::size_t j = 0; j < n; ++j) {
            const double diff = d - kappa_nodes_[j];
            const double wgt = ((j % 2 == 0) ? 1.0 : -1.0) * ((j == 0 || j == n - 1) ? 0.5 : 1.0);
            if (diff == 0.0) return kappa_values_[j];
            num += wgt / diff * kappa_values_[j];
            den += wgt / diff;
        }
        return num / den;
    }
    [[nodiscard]] double kappa_exact(double d) const noexcept {
        const double h = p_.h;
        const double xb = p_.x_b;
        const auto hpow = [&](double x) { return std::sqrt(2.0 * x) * p_.c_inf * std::pow(x, -(0.5 + h)); };
        const auto wgt = [&](double x) { return detail::smooth_step((x - p_.x_blend) / (xb - p_.x_blend)); };
        double i1 = 0.0;
        double p = 0.0;
        // panels on [0, X_b], graded toward 0 (X^-h is mildly singular there), then 0.25 wide
        std::vector<double> edges = {0.0, 1e-9, 1e-7, 1e-5, 1e-3, 1e-2, 0.1, 0.5};
        for (double e = 1.0; e < xb; e += 0.25) edges.push_back(e);
        edges.push_back(xb);
        for (std::size_t k = 0; k + 1 < edges.size(); ++k) {
            const double a = edges[k];
            const double b = edges[k + 1];
            if (!(b > a)) continue;
            for (std::size_t i = 0; i < gx_.size(); ++i) {
                const double x = 0.5 * (b - a) * gx_[i] + 0.5 * (b + a);
                const double wt = 0.5 * (b - a) * gw_[i];
                const double w = wgt(x);
                const double hext = d > 0.0 ? heat_h(2.0 * d / x) : 1.0;
                i1 += wt * (1.0 - w) * 2.0 * x * std::exp(-x / p_.x_scale);
                p += wt * -hpow(x) * (w * hext - 1.0);
            }
        }
        // the exterior's tail int_Xb^inf H_pow (1 - H(2d/X)) dX, in u = ln X to 1e8 by panels, then the first-order tail
        double tail = 0.0;
        const double u0 = std::log(xb);
        const double u1 = std::log(1.0e8);
        const int panels = static_cast<int>(std::ceil((u1 - u0) / 1.0));
        for (int k = 0; k < panels; ++k) {
            const double a = u0 + (u1 - u0) * k / panels;
            const double b = u0 + (u1 - u0) * (k + 1) / panels;
            for (std::size_t i = 0; i < gx_.size(); ++i) {
                const double u = 0.5 * (b - a) * gx_[i] + 0.5 * (b + a);
                const double x = std::exp(u);
                tail += 0.5 * (b - a) * gw_[i] * hpow(x) * heat_defect(2.0 * d / x) * x;
            }
        }
        tail += 2.0 * std::sqrt(2.0) * p_.c_inf * (1.0 + h) * d * std::pow(1.0e8, -h);
        return (p + tail) / i1;
    }

    // The similarity-coordinate field values at (X, eta, tau): q = tau / d, r = sqrt(2 q X).
    [[nodiscard]] double speed_at(double x, double eta, double tau) const noexcept {
        const double d = 1.0 - eta * eta;
        const double q = tau / d;
        const double qa = std::pow(q, -(0.5 + p_.h));
        const double r = std::sqrt(2.0 * q * x);
        const double ut = qa * E(x, eta);
        const double uz = qa * U(x, eta);
        const double ur = r > 0.0 ? V0(x, eta) / r : 0.0;
        return std::sqrt(ut * ut + uz * uz + ur * ur);
    }
    [[nodiscard]] double vorticity_norm_at(double x, double eta, double tau) const noexcept {
        const double q = tau / (1.0 - eta * eta);
        const Cyl w = vorticity_at(x, eta, q, std::sqrt(2.0 * q * x));
        return std::sqrt(w.r * w.r + w.theta * w.theta + w.z * w.z);
    }

    // The vorticity at similarity coordinates (X, eta) with q and r given, by the paper's chain rule (Lemma 4.1) on the smooth profile
    // pieces F, U, v0: omega_r = -q^-1 Z_-A E, omega_theta = q^-D (Z_0 V0) / r - q^(-A-1) r U_X, omega_z = 2 q^(-A-1/2) (F + X F_X).
    [[nodiscard]] Cyl vorticity_at(double x, double eta, double q, double r) const noexcept {
        const double h = p_.h;
        const double a = 0.5 + h;
        const double dd = 0.5 - h;
        const double d = 1.0 - eta * eta;
        const double l = 1.0 - 2.0 * h * eta * eta;
        const auto dx = [&](auto&& f) {  // 5-point derivative in X, d/dX
            const double e = 1e-3 * (0.1 + x);
            return (-f(x + 2.0 * e, eta) + 8.0 * f(x + e, eta) - 8.0 * f(x - e, eta) + f(x - 2.0 * e, eta)) / (12.0 * e);
        };
        const auto de = [&](auto&& f) {  // 5-point derivative in eta
            const double e = 1e-3;
            return (-f(x, eta + 2.0 * e) + 8.0 * f(x, eta + e) - 8.0 * f(x, eta - e) + f(x, eta - 2.0 * e)) / (12.0 * e);
        };
        const auto fF = [this](double xx, double ee) { return F(xx, ee); };
        const auto fU = [this](double xx, double ee) { return U(xx, ee); };
        const auto fV = [this](double xx, double ee) { return v0(xx, ee); };
        const double f0 = F(x, eta);
        const double fx = dx(fF);
        const double fe = de(fF);
        const double sx = std::sqrt(2.0 * x);
        Cyl w;
        // omega_r = -q^-1 L^-1 sqrt(2X) (-2 A eta F + d F_eta - eta F - 2 eta X F_X)
        w.r = -sx * (-2.0 * a * eta * f0 + d * fe - eta * f0 - 2.0 * eta * x * fx) / (q * l);
        const double v0v = v0(x, eta);
        const double v0e = de(fV);
        const double v0x = dx(fV);
        const double ux = dx(fU);
        // omega_theta = q^-D (r / 2q) L^-1 (d v0_eta - 2 eta v0 - 2 eta X v0_X) - q^(-A-1) r U_X
        w.theta = std::pow(q, -dd) * (r / (2.0 * q)) * (d * v0e - 2.0 * eta * v0v - 2.0 * eta * x * v0x) / l - std::pow(q, -a - 1.0) * r * ux;
        w.z = 2.0 * std::pow(q, -a - 0.5) * (f0 + x * fx);
        return w;
    }

    template <class Fn>
    [[nodiscard]] double peak(double tau, Fn&& value) const noexcept {
        if (!valid_ || !(tau > 0.0)) return std::numeric_limits<double>::quiet_NaN();
        // a log grid in X (and X = 0) times eta in [-0.99, 0.99], then a shrinking pattern search around the best point
        double best = 0.0;
        double bx = 0.0;
        double be = 0.0;
        const auto consider = [&](double x, double eta) {
            if (x < 0.0 || !(std::fabs(eta) <= 0.99)) return;
            const double v = value(x, eta, tau);
            if (v > best) {
                best = v;
                bx = x;
                be = eta;
            }
        };
        consider(0.0, 0.0);
        for (int i = 0; i < 400; ++i) {
            const double x = 1e-3 * std::pow(1.0e4 * p_.x_b / 1.0, i / 399.0);
            for (int j = -49; j <= 49; ++j) consider(x, j * 0.02);
        }
        for (int j = -49; j <= 49; ++j) consider(0.0, j * 0.02);
        double sx = 0.05 * (bx + 0.01);
        double se = 0.02;
        for (int it = 0; it < 80; ++it) {
            const double cx = bx;
            const double ce = be;
            for (const double dxx : {-sx, 0.0, sx}) {
                for (const double dee : {-se, 0.0, se}) consider(std::fmax(0.0, cx + dxx), ce + dee);
            }
            if (bx == cx && be == ce) {
                sx *= 0.5;
                se *= 0.5;
            }
        }
        return best;
    }

    Params p_;
    bool valid_ = false;
    std::vector<double> gx_, gw_;
    detail::Table d_table_, h_table_;
    std::vector<double> kappa_nodes_, kappa_values_;
};

// The range over which the scalings and this core hold, as one sentence for a caption or a log.
[[nodiscard]] inline const char* regime_statement() noexcept {
    return "The similarity map and the scalings (r ~ tau^(1/2), z ~ tau^(1/2-h), u_theta and u_z ~ tau^-(1/2+h), u_r ~ tau^(-1/2)) are exact "
           "for every tau in (0, 1] and 0 < h < 1/2; the exterior is the paper's exact radial heat solution; the core is a stand-in of ours, "
           "not the paper's profile (its stress, cone, flatness and patch conditions are not met); and the paper's own field equals this "
           "leading term only up to corrections of relative order tau^(2h), which at h < 0.01 are not small for tau >= 1e-4.";
}

}  // namespace spade::blowup_viz
