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
- The hover trim (`2026-11-24`, `tools/flow_movie/data/openframe5f/hover_trim.txt`) is re-run at the film's exact settings, floor 16 and hover-start, so the record states what ran: `flow_movie --hover-trim` refuses, by name, a film whose `cg_floor`, `cell_mm`, `step_us`, `start` or propeller file (`lines_hash`) differs from the record's. The first trim (ticket `spade-physics-fpv-trim-gpu-3628eec9`: omega 1053.766 rad/s, throttle 0.17817, share 0.99502, 13,416 steps) ran at the engine's floor 8 from rest; the data above say its share would have differed by about 2e-5 of the weight at floor 16, and it is replaced by the re-run in any case.
- Limits that remain, for any caption: this is 600 steps (15 ms) at the trim's throttle; the pressure health past step 600 is the film's own line, and a floor that is healthy here is measured nowhere else.
