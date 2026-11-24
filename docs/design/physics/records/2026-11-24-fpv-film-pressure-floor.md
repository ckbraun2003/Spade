# The FPV film's pressure floor: why `--cg-floor 16`

Date: 2026-11-24 (box clock). Owner: Physics. Branch `physics/film-trim-throttle`; the probe is the opt-in test `GpuFpvTrim.PressureHealthAtTheFilmsSetup` on `physics/pressure-health` at 10faba96 (a one-off diagnostic, not merged: no gate runs it).

## The question

The film's 600-step probe at `--cg-floor 12` (ticket `spade-physics-film-probe-600-b7ffd9b1-b`) ended with the run's own health line "pressure loose on 597 steps (max|r|/max|b| up to 1.0e-4; a healthy solve ends near 2e-6)". `case.hpp` had said floor 12 turns the loose steps of the FPV box into healthy ones (measured on an earlier case). Is the loose pressure a start-up transient, what limits it, and does it change the forces the film and the trim depend on?

## What was run

The film's own case (LiveRun on the film box, 252 x 237 x 284 cells at 1.25 mm, 25 us a step, the four rotors as lines at the film's polar C and its 2.97-cell kernel, Cs 0.17, `--hover-start` at throttle 0.17817), 600 steps, at each CG floor, sampled every 50 steps (tickets `spade-physics-health-floor{12,8,16,24,32}-600`, class gpu, built by `spade-physics-health-build`). "Loose" is the LiveRun counter: a step whose residual ended between 2e-5 and 1e-4; it counts every step, not only the samples.

## Result

| CG floor | loose steps of 600 | residual max\|r\|/max\|b\| at the 12 samples (median / max) | mean CG iterations | s a step | unconverged steps |
|---|---|---|---|---|---|
| 8 (the engine's default) | 600 | 7.6e-05 / 9.7e-05 | 10.1 | 0.428 | 0 |
| 12 | 597 | 6.4e-05 / 8.4e-05 | 12.0 | 0.455 | 0 |
| **16** | **10** (2, 0, 5, 0, 3 in the first 250 steps, then 0) | 9.4e-06 / 1.9e-05 | 16.0 | 0.527 | 0 |
| 24 | 0 | 6.1e-06 / 9.4e-06 | 24.0 | 0.674 | 0 |
| 32 (the cap) | 0 | 6.6e-06 / 7.9e-06 | 32.0 | 0.813 | 0 |

A 9,400-step solve (to 0.235 s) is 67, 71, 83, 106 and 127 minutes at floors 8, 12, 16, 24 and 32.

- **Floors 8 and 12 are the stopping rule, not a transient.** Past its floor the CG stops at the 1e-4 mark, so a solve that takes 8 to 12 iterations leaves 5e-5 to 1e-4 for the whole run, every step, from step 1 to step 600.
- **Floor 16 clears by step 250**: the 10 loose steps all lie in the first 250 steps of the hover-start. The film's window is steps 8,000 to 9,400; the film's own health line must show no loose step inside it (the lead's rule: if pass 1 reports one, pass 1 is redone at floor 24 before pass 2).
- **The forces do not depend on the floor to the printed digits.** The lines' thrust at the 12 samples differs from floor 12's by at most 1e-5 N at floors 16, and not at all at floors 8, 24 and 32 (5.20856, 5.39191, 4.75843, 5.67202 ... N); the frame's air force (the wall-load y) differs by at most 9e-5 N at floor 8 and 1e-5 N at the others, against a weight of 5.55547 N (0.0016% at most). So the pressure floor changes the residual and the pressure picture, not the hover share, to about 2e-5 of the weight.
- **The share swings 0.90 to 1.16 between samples** (the instantaneous lines' thrust against the blades' phase, the same at every floor): a 516-step window of the trim averages 6.5 blade passes of it.

## What follows

- The film runs `--cg-floor 16` (the knee: 24 and 32 buy nothing inside the window but 23 and 44 minutes a solve).
- The hover trim is re-run at the film's exact settings, floor 16 and hover-start (section below), so the record states what ran: `flow_movie --hover-trim` refuses, by name, a film whose `cg_floor`, `cell_mm`, `step_us`, `start` or propeller file (`lines_hash`) differs from the record's. The first trim (ticket `spade-physics-fpv-trim-gpu-3628eec9`: omega 1053.766 rad/s, throttle 0.17817, share 0.99502, 13,416 steps) ran at the engine's floor 8 from rest and is replaced.
- Limits that remain, for any caption: this is 600 steps (15 ms) at the trim's throttle; the pressure health past step 600 is the film's own line, and a floor that is healthy here is measured nowhere else.

## The trim at the film's settings (ticket `spade-physics-fpv-trim-gpu-0e1735e4-f16hs`, 2026-11-24)

`GpuFpvTrim.HoverTrimOnTheFilmBox` at `SPADE_FPV_TRIM_FLOOR=16` and `SPADE_FPV_TRIM_HOVER_START=1`: LiveRun on the film box, the rotors starting at the first controls' speed (973.704 rad/s, the old chain trim), the throttle as the control, windows of 516 steps, gain 0.25, floor 12 windows, cap 16,000 steps (3,569 MiB peak device memory measured, about 0.53 s a step, 3,249 s). The run wrote its own record, `tools/flow_movie/data/openframe5f/hover_trim.txt`.

**SETTLED after 6,192 steps (12 windows, the floor): commanded speed 1058.294 rad/s (10,106 rpm), throttle 0.17921, duty 0.22025, share 1.00437.** The settling rule at the last window: the speed changed 0.042% from the window before (limit 0.25%), the share 0.099% (limit 0.5%), and the share is 0.437% from 1 (limit 1%).

| window (steps) | commanded speed, rad/s | throttle | lines, N | frame force, N | share |
|---|---|---|---|---|---|
| 516 | 973.704 | 0.15984 | 4.53080 | 0.18584 | 0.84901 |
| 1032 | 995.350 | 0.16478 | 5.12619 | -0.08909 | 0.90669 |
| 1548 | 1008.154 | 0.16770 | 5.36826 | -0.42154 | 0.89042 |
| 2064 | 1023.662 | 0.17126 | 5.51917 | -0.49191 | 0.90492 |
| 2580 | 1037.106 | 0.17434 | 5.67174 | -0.50598 | 0.92985 |
| 3096 | 1046.886 | 0.17659 | 5.82250 | -0.53014 | 0.95264 |
| 3612 | 1053.392 | 0.17809 | 5.94969 | -0.52880 | 0.97578 |
| 4128 | 1056.661 | 0.17884 | 6.03314 | -0.54301 | 0.98824 |
| 4644 | 1058.232 | 0.17920 | 6.09273 | -0.56293 | 0.99538 |
| 5160 | 1058.846 | 0.17934 | 6.13102 | -0.57108 | 1.00081 |
| 5676 | 1058.740 | 0.17932 | 6.14821 | -0.57396 | 1.00338 |
| 6192 | 1058.294 | 0.17921 | 6.16069 | -0.58096 | 1.00437 |

- The share rises from 0.849 to 1.004 because the downwash builds on the frame (the frame's force goes from +0.186 N to -0.581 N) while the lines' thrust rises 4.53 to 6.16 N; the controller moves the speed up from 973.7 to 1058.3 rad/s and the share crosses 1 at window 10. Its rise per window is still +0.1% at the end, so the plant had not stopped drifting at 6,192 steps (0.155 s); the rule's tolerances cover that, and the film's setup asserts the speed (the check below) rather than the share.
- Against the first trim (floor 8, from rest): the speed is 0.43% higher (1058.294 against 1053.766 rad/s) and the duty 0.22025 against 0.21926. That is more than the floor's own effect measured in the section above (about 2e-5 of the weight), so the difference is the start (hover-start from 973.7 against from rest) and the length of the run (6,192 against 13,416 steps), not the pressure floor; the trim is an equilibrium estimate with the stated tolerance, not a pin.
- The film's setup checks it: `flow_movie --hover-trim` refuses to start unless rotor_omega_for_duty(armed_duty(throttle)) gives 1058.294 rad/s within 0.25%, and `FlowMovieHoverTrim.TheCommittedRecordParsesAndTheFilmsSetupGivesItsOmega` runs that check on the committed record.
