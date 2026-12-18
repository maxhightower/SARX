# SARX-4R closeout — acceptance record

Continuation of `docs/sarx_1_4_acceptance.md` (unchanged). Vocabulary: PASS / PARTIAL / FAIL / BLOCKED.
Visual results are `PENDING_USER_REVIEW` until the user has looked at them.
Base: PR #10 head `883c1c4d0b6039db8ac2d496948b3186c4d00a40`. Branch: `research/sarx-4r-closeout`.

The three registered failing tests stay registered, unchanged and visible:
`sarx_s2b_skin_error_gate`, `sarx_s4_B`, `sarx_s4_G`. No threshold, input or assertion of an
accepted S1–S4 test was changed in this closeout.

## Status

| Phase | Verdict | One line |
|---|---|---|
| R1 skeletal articulation | see R1 below | joints enabled in the canonical runtime; both rigs fall articulated with energy ratio 1.0000 |

(Table completed at the end of this document as phases close.)

## R1 — stable skeletal articulation

### R1-A root cause (reproduced, then fixed at source)

Baseline at `883c1c4` (`evidence/sarx_4r/r1/before/`): canonical S4-C fall of the Quaternius rig,
`tools/sarx_joint_diag --scenario scenarios/s4c_q_sever_stance.json`:

| configuration | energy max / energy at release | islands | bonds torn after release | farthest voxel |
|---|---|---|---|---|
| joints off (shipped in SARX-4) | 1.0000 | 2 | 0 | 0.91 m |
| joints on (legacy solver) | **164.7** | **140** | **2227** | **242.6 m** |
| ablation A: true cluster masses | 37.5 | 58 | 888 | 92.9 m |
| ablation B: articular lattice bonds not solved | 116.5 | 130 | 2272 | 133.4 m |
| ablation C: A + B | 33.4 | 44 | 952 | 72.1 m |
| ablation D: rigid pivot joints with inertia, zero-gap tissue bonds | 1.0000 | 2 | 16 | 1.14 m |

Minimal reproductions (`tools/sarx_joint_diag` chain mode, recorded in `tests/test_articulation.cpp`):
two bone segments with a tissue sheath, released statically at 60 deg, gained 6.95 J and 8.4 m/s in
the first substep with joints on *or* off; a free spinning body lost > 90 % of its angular momentum
in 2 s.

Causes, each isolated by an experiment before it was changed:

1. **Legacy joint solve is not a momentum-conserving constraint.** Translation-only corrections
   weighted by stack-scaled and grounded (x0.05) inverse masses, no rotational response
   (ablations A–D). Replaced by pivot joints solved on rigid fragments with mass and inertia.
2. **Release snap.** Tissue bonds have zero rest length in the rest lattice; a posed (skinned)
   body is therefore pre-strained, and the strain is released as kinetic energy when the rig lets
   go. Fixed with pose-aware bond rest gaps taken from the skeleton (6.95 J -> 6e-10 J).
3. **Per-voxel damping removed voxel spin**, which the bonds then took out of the body's rotation.
   Articulated bodies now damp only the non-rigid part of each voxel's corner velocities.
4. **Joint limits applied as uncorrected rotation-vector components are a circulatory force**
   (energy pump at large angles). Hinges are now true hinges (axis alignment + twist); ball joints
   map the excess through the left Jacobian of the exponential map.
5. **Limits/joints acting on light bone fragments alone** fought tissue and ground and gained
   47–75 % energy at impact. Joint and limit corrections act on whole segments (bone fragment plus
   the tissue that follows it by skin weight, with segment mass and inertia), bounded per pass.
6. **Untied frames.** Tissue between frames not linked by a solved joint had rest gaps that
   followed both frames and so resisted nothing (head drifted 4 m). Bonds are classified per
   topology: pose-aware only when both ends are tied through solved joints, plain lattice otherwise.
7. **Second-rig specifics** (found only on the brawler, which is why both rigs are in the gate):
   - its bones voxelise into several disconnected pieces per joint; 4-voxel floating pieces carried
     hundreds of tissue voxels with no joint (17 % of bonds untied at release). Whole authored
     pieces of one joint in one island are now one rigid fragment; fracture products stay separate.
   - its walk drives feet/toes up to 7.9 cm below the floor (16 cm in the video-6 collapse); on
     release the ground pushed them out in one substep (128 J, 16 m/s). Pre-existing penetration
     is now cleared at a bounded speed (`max_depenetration_speed`, 0.5 m/s).
   - lifting a penetrating bone fragment as a whole threw tissue at 13–35 m/s (energy x1.19).
     Replaced by a rigid contact response (translation + rotation by segment inertia), solved
     over all penetrating corners together.
   - 2-voxel toe fragments were turned ~160 deg past their limit by ground contact; the limit
     step (0.02 rad/pass) could not bring them back. Step is 0.1 rad/pass (1.0 pumps energy:
     x1.17; both recorded).
8. **Rest jitter** (also present at baseline: 0.86 J, 2.3 m/s corner speed "at rest"): island-island
   contact pushed overlapping voxels once per neighbour (overshoot) on alternate substeps (limit
   cycle). Articulated bodies resolve it every substep, under-relaxed (0.3), with an inelastic
   velocity pass; axial strain-rate damping along bonds (`strain_damping`, 0.2; central, so
   momentum-neutral) was added. Rest kinetic energy 2.9 J -> 0.002 J (Quaternius), 0.03 J (brawler).

A finding that is a property, not a defect: with limits disabled the joints pump energy
(brawler: 1350 J at "rest"), because skinned tissue offers no resistance to joint rotation and
collapses at extreme angles. Passive limits are structurally required; unauthored joints get a
0.45 rad cone.

### R1-B..E results at the candidate (`evidence/sarx_4r/r1/after/`)

| case | energy max / release | max joint gap | bonds torn | islands after release | finite |
|---|---|---|---|---|---|
| S4-C Quaternius stance sever | 1.0000 | 1.3 mm | 0 | 2 (unchanged) | yes |
| S4-G brawler stance sever | 1.0000 | 4.8 mm | 0 | 2 (unchanged) | yes |
| video-6 brawler 350 J counter-example | 1.0000 | 10.7 mm | 0 | 1 (unchanged) | yes |

- `sarx_articulation_tests`: 206/206 checks (isolated release 62, gravity/contact 16, joints 35,
  full-body falls 93: the three cases above plus S4-C sever at t = 2.25, 2.45, 2.85 s).
- ASan/UBSan (`build-asan`): isolated, contact and joints groups clean. The full-body group was not
  run under sanitizers (runtime); `sarx_joint_diag` on S4-C ran 300 s under ASan/UBSan without a
  report earlier in R1.
- Full CTest: 32/35; the only failures are the three registered ones, with unchanged messages
  (`evidence/sarx_4r/baseline/ctest_full.txt` vs `evidence/sarx_4r/r1/after/ctest_full.txt`).
- Videos with physical-skeleton overlay: `evidence/sarx_4r/videos/r1/` — `PENDING_USER_REVIEW`.

Recorded maxima and tolerances are in the test header and its output
(`evidence/sarx_4r/r1/after/articulation_tests.txt`).

### R1 limits that remain

- Fully dynamic stepping costs 90–165 ms per frame on this 4-vCPU container for a ~5.5k-voxel body
  (see R7); it is not a production-rate ragdoll.
- No self-contact inside one island: a folded limb passes through its neighbour segment (knee at
  its 140 deg limit puts the calf inside the thigh). Only limits stop it.
- Angular momentum in free flight is conserved to the PBD chord error, not exactly (see log).
- Discrete voxel contact; no friction model for the rigid bone contact pass.

## Correction log

Every place where a predeclared number, metric or fixture of this closeout was changed after
first being written. Accepted S1–S4 thresholds were never touched.

| # | Phase | What changed | Why | Original result kept |
|---|---|---|---|---|
| 1 | R1 | Angular-momentum tolerance: flat 5 % -> 5 % + 1.5·N·(w0·hs)^2/3 | the flat bound ignores the integrator's chord loss, which is a known function of spin and substep | 11 % loss at 5 rad/s failed the flat bound |
| 2 | R1 | Pendulum fixture uses upward gravity | the original swung the free segment into the held one / onto the hinge stop, testing contact rather than the joint | — |
| 3 | R1 | Energy bound written sign-safely; separate step config for the limit test | fixture errors (a negative reference energy made the ratio test vacuous) | — |
| 4 | R1 | Full-body penetration check split into "handed over by the animation" (reported, must clear at 0.5 m/s) and "added by the solver" (<= 0.25 h) | the rig-driven animation itself is up to 7.9 cm (Quaternius 4.5 cm, video-6 15.9 cm) below the floor at release; the single check measured the input, not the solver | single check failed at -1.8 h .. -6.4 h on every case |
| 5 | R1 | A placeholder check that could not fail was written and removed in the same sitting | mistake | — |
