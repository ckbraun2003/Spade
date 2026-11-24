# The finite-time blow-up scaling illustration: what is the paper's and what is ours

Physics realm, 2026-11-23 (O186, option A+ chosen by Cameron as O189). Code: `tools/blowup_viz/blowup_viz.hpp` (header only); tests: `tests/test_blowup_viz.cpp` (`BlowupViz.*`, 14 tests, written RED first against a stub). The video that draws it cites this record.

## What it is

A picture of the swirl in OpenAI's reported finite-time blow-up construction for the forced, incompressible Navier-Stokes equations ("Finite time blowup for Navier-Stokes", 2026), drawn from the paper's own similarity structure at h = 0.005 with no vertical exaggeration, so the core barely lengthens (half-height / radius 0.73 to 0.76 from tau = 0.1 to 1e-4). **The paper's claim is OpenAI's and is not independently verified here**; this library does not check it, and a picture of the construction is not evidence for it.

## What is the paper's (exact in the code)

With `tau = 1 - t` and `q` the root of `q - z^2 q^(2h) = tau` (so `tau = q (1 - eta^2)`, `z = q^(1/2 - h) eta`), `X = r^2 / (2q)`, `A = 1/2 + h`, `D = 1/2 - h`, `d = 1 - eta^2`, `L = 1 - 2 h eta^2`:

- the similarity map and the field's form `u_theta = q^-A E(X, eta)`, `u_z = q^-A U(X, eta)`, `r u_r = V0(X, eta)` (the paper's eq. 4.1 to 4.3);
- incompressibility `V0 = (X / L)(2 eta U - 2 D eta A_X(U) - d d_eta A_X(U))` (4.7), tested as an identity by finite differences and as divergence-free in physical space;
- the exterior `X >= X_b`: `U = V0 = 0` and `E = c_inf X^-A H(2d / X)`, `H(Z) = (1 / Gamma(1 + h)) int_0^inf e^-v v^h (1 + Z v)^-h dv` (4.29), which is the exact radial heat solution `c_inf s^-A H(2 tau / s)` with `s = r^2 / 2`; tested against an independent quadrature (`BlowupViz.TheHeatFunctionMatchesAnIndependentQuadratureAndItsLimits`) and as that exact solution (`BlowupViz.TheExteriorIsTheExactRadialHeatSolution`), both in `tests/test_blowup_viz.cpp`;
- the zero angular-momentum-moment condition `int_0^inf (H - H_pow) dX = 0` (4.28), tested by an independent integral for four values of eta at two values of h (`BlowupViz.TheCirculationConditionHolds`).

## What is OURS (a stand-in, and labelled so)

- **The core, `X < X_b`.** The paper's core profile exists by a construction (its Theorem 4.6, Lemmas 4.7 to 4.11 and the appendices) that gives no numbers. The library's core is a smooth positive swirl `F = E / sqrt(2X)` blended into the exact exterior by a C-infinity step between `X_blend` and `X_b`, with one constant `kappa(d)` per eta chosen so the moment condition (4.28) holds, and a small axial flow `U = u_amp eta psi'(X)` that vanishes for `X >= X_v`. It has the paper's regularity at the axis (`E = sqrt(2X) F`, `F > 0` smooth) and the two conditions above and **nothing else**: not the paper's stress, cone or flatness conditions, and not its reserved patches.
- **The leading field only.** The paper's corrections (relative size `q^(2 n h)`), the oscillatory waves and the force that drives them are not in the field. At `h < 0.01` and `tau >= 1e-4` those corrections are **not small** (`q^(2 h)` is near 1), so the picture is the leading term's shape, not a computed solution.
- **`h` is a parameter.** The paper's bound is `0 < h < 1/100`; the formulas are evaluated up to `h = 0.45` for an exaggerated picture, which must be labelled as exaggerated. `c_inf`, `X_b`, `X_v`, the core's scale and the axial amplitude are parameters too.
- **Units** are the paper's (viscosity 1, blow-up at `t = 1`); a renderer maps its own up axis to the paper's `z`.

## The exact scalings the picture shows

At `tau` the core's radius is `sqrt(2 tau X_b)`, its half-height `(tau / d_h)^(1/2 - h) eta_h`, so the elongation `z / r` grows as `tau^-h`; the swirl speed scales as `tau^-(1/2 + h)`. A picture at `tau / 10` is the picture at `tau` with the radius times `10^-1/2`, the height times `10^-(1/2 - h)` and the speed times `10^(1/2 + h)`; the test `TheFieldScalesExactlyAtASimilarityPoint` holds this to a relative 1e-9 on the field (1e-12 on the coordinates).

## The three repairs the tests needed (measured; the library was not changed for any of them)

Run 2026-11-23, release, MSVC; the first green attempt failed 3 of 14.

1. **Divergence.** A central difference of step `s` (in units of `sqrt(tau)` radially and `tau^(1/2 - h)` axially) left a residual of 8.5e-5 of the terms' size at `h = 0.005`, `tau = 0.01`, `X = 2.5`, `eta = -0.8`; at steps 1e-4 and 1e-5 it was 8.5e-7 and 8.5e-9: a fall of 100 for every 10 in the step, which is the finite difference's own `O(s^2)` truncation and not a divergence. The test now asks for a small residual at one step AND a fall of about 100 for a step ten times smaller (a real divergence would not fall).
2. **Circulation condition.** The test's own 8-point Gauss rule across the `X^-h` singularity of the power law was 1.13e-4 off at `h = 0.3` (the same error at every eta, which is what pointed at the reference and not at the library). The reference now integrates `sqrt(2) c_inf X^-h` exactly over `[0, X_b]` and the smooth remainder by quadrature. The exterior tail integral also moved from 4,000 trapezoid nodes (6.8 s in release) to 8-point Gauss panels of one unit of `ln X` each (136 nodes), because a debug build must stay far under ctest's 60 s limit.
3. **Peaks.** A grid of 160 by 97 samples under-read the vorticity peak by 0.36% (1,378.26 against 1,383.18 at one point), so "within 0.1% of the grid's maximum" was false for a sharp peak. The test now refines the best sample with a shrinking pattern search of its own and demands the library's `peak_speed` and `peak_vorticity` equal that refined maximum to 1e-5.

## How to cite it

"A scaling illustration of OpenAI's reported blow-up construction (not independently verified): the leading field only, no pulses, h = 0.005 (the construction's bound is h < 0.01). Colour is the angular velocity u_theta / r of the leading field (the paper's F, its Section 7.1), orange faster and teal slower; the paths are streamlines of each frame's instant, not particle paths. Unlike the paper's page figure, no path comes in from the outer skirts (the stand-in's inflow stops at X = 3, inside the paper's pure-swirl exterior, which starts at X = 4) and the stand-in core has no axial flow on the axis."

Whenever `h` is above 0.01 the picture also carries, on screen, exactly: "stretch exaggerated; the construction's bound is h < 0.01". Nothing in the picture is a measurement, a simulation of Navier-Stokes, or a check of the paper.

The film's card always carries "What it is" and "How to cite it" TOGETHER, never one alone: "What it is" holds the one statement that the claim is not verified here, and "How to cite it" holds what is and is not drawn. The card is shown as an OPENING TITLE CARD (the full text of both sections, with the stretch label when h is above 0.01, held about 9 s); after it every frame carries only the readout and the scaling line below.

## On-screen readout and scaling line

The film prints these strings; a test pins them to this record. The numbers in the readout are this library's: `tau` and `s` from the film's clock, `peak_speed(tau)`, `extent(tau).core_radius` and `core_aspect(tau)`.

Readout, four lines at the top left, the wording after each number fixed:

- "tau = <tau>   s = -ln tau = <s>"
- "peak swirl speed = <speed> (the construction's units: viscosity 1)"
- "core radius = <radius> (the paper's units)"
- "core half-height / radius = <aspect> (grows as tau^-h)"

Scaling line, one line under the card, the two sentences separated by a space:

"Streamlines of each frame's instant, coloured by angular velocity u_theta / r on one fixed log scale for the whole film." "Numbers: the blowup_viz field library."

One sentence of context: the colour scale is one fixed logarithmic scale of u_theta / r for the whole film (u_theta / r grows as tau^-(1 + h), about 1,000-fold from tau = 0.1 to 1e-4 on the axis at h = 0.005), so the colour moving from teal to orange is the growth; a still that puts a per-frame-peak scale beside it says so on the still.

## The paper's own figures

The paper (read 2026-11-23 for its figures and its wording of the quantity, from the announcement page's link) has no plot of a computed solution: its Figure 1 is a schematic of the central core at three times t1 < t2 < t3 (the region shrinks, "this difference is exaggerated in the schematic": the radius shrinks faster than the height), Figure 2 the oscillatory pulses (a schematic; not in this library), Figure 3 a radial-axial schematic and a pulse-amplitude plot, Figures 4 to 6 a stress-cone diagram and flow charts of the construction. The announcement page carries one figure, a diagram of a swirling vortex ("a snapshot of local incompressible motion; orange marks faster angular rotation, teal slower; the trajectories show inward spiralling and axial stretching"). The film follows that diagram's language from this library's leading field; it does not copy it. The paper's quantity is its angular velocity: Section 7.1 writes the base velocity as b e_r + V e_theta + G e_z and says "F = V / R ... Thus F is angular velocity"; in this library u_theta / r = q^-(1 + h) F(X, eta), finite on the axis (`Field::angular_velocity`, added with the film's re-founding).

Two differences of the stand-in from the page's figure, both of which the card states. (1) The meridional flow (u_r and u_z) is zero for X >= X_v = 3, measured exactly 0 there (and about 1e-60 at X = 2.99); the paper's own pure-swirl exterior (U = V0 = 0, E = c_inf X^-A H) starts at X_b = 4, so between X = 3 and 4 the stand-in is purely azimuthal where the paper's core profile need not be (X_v < X_b is a parameter, valid up to X_b). Streamlines therefore spiral inward and flow axially only inside r < sqrt(2 q X_v), 0.87 of the core radius, and none come in from the outer skirts as the page's mid-plane ribbons do. (2) u_z = 0 on the axis in the stand-in core (u_z ~ eta psi'(X) with psi'(0) = 0); smoothness of an axisymmetric flow does not force it, and the paper's text describes axial outflow near the axis, so this is the stand-in's simplification, not the paper's construction. Measured at h = 0.005, tau = 1e-2 (the ratios are the same at 1e-4): at the mid-plane u_r / u_theta is -0.03 (X = 0.5), -0.16 (X = 1.5), -0.10 (X = 2.5); u_z is outflow away from the plane for X below about 2 (3 to 28% of the swirl) and flows toward it for X from 2 to 3 (up to 86 to 187% of the swirl at X = 2.5); the largest |u_z| is 18% of the peak swirl. The parameters `u_amp` (0.3) and `x_v` (3) scale and extend this flow without any change to the library: u_amp 1.0 and 2.0 raise the mid-plane inflow ratios at X = 1.5 to -0.53 and -1.06, and x_v 3.9 carries inflow to X = 3.9.

## The velocity gradient, the Q-criterion and the tables a port reads

`Field::velocity_gradient_cyl(r, z, tau)` returns the nine components of G_ij = d u_i / d x_j in the cylindrical basis, and `q_criterion(x1, x2, z, tau)` returns Q = -1/2 tr(G squared), the Q of the Q-criterion, for the film's GPU pass. The gradient is analytic: the swirl and meridional velocities are known functions of (X, eta, tau), the chain rule through X, eta and q gives every component, and the profile derivatives use the same 5-point stencils as the vorticity. The d_z of the axial velocity comes from incompressibility (the trace is zero); the test compares it with a direct derivative of u_z.

What the tests pin (tests/test_blowup_viz.cpp, TheVelocityGradient...): each of the nine components against a Richardson-extrapolated central difference of the VELOCITY itself (the field's own derivative is never called) at a step of 1e-4 of the local scale, at 15 radii (the axis, the smooth step's edges at X = 2 and 4, the bump's edge at X = 3, far out at X = 40) by 6 values of eta by 3 times, for h from 0.005 to the exaggerated 0.45, and Q against the trace identity. The gradient is also trace-free to 1e-13, its curl is the library's vorticity (to 2e-6, the vorticity's own stencil width), and Q equals 1/4 |omega| squared minus 1/2 |S| squared. A NaN anywhere fails the test (a maximum over entries would otherwise hide it).

Measured while writing the test (a standalone scan over h, tau, X, eta): the worst case is the exaggerated h = 0.45 at X = 2.9, eta = 0.95; for h up to 0.3 the gradient agrees to 1.1e-8 of the largest entry and Q to 4.8e-11 of its scale; at h = 0.45, 6e-7 and 1.7e-9. The tests' tolerances are 5e-8 and 1e-9 (2e-6 and 1e-8 at h = 0.45). What is not claimed: agreement beyond the finite difference's own accuracy, and any claim about the field at points the scan did not visit.

`Field::gpu_tables()` hands a port what the Field builds privately, as const references: the two heat tables (ln of 1 - H for Z up to 1, ln H above, on a log grid from -40 to 35 in steps of 0.04, read by the 6-point Lagrange rule), the 25 Chebyshev-Lobatto values of kappa(d) (read by barycentric interpolation), and the parameters. The header's comment states the read rules; a test re-reads both tables with its own copies of the two rules and gets the library's H, defect and F to 1e-13.
