# SARX-4R closeout — acceptance record

Continuation of `docs/sarx_1_4_acceptance.md` (unchanged). Vocabulary: PASS / PARTIAL / FAIL / BLOCKED.
Visual results are `PENDING_USER_REVIEW` until the user has looked at them.
Base: PR #10 head `883c1c4d0b6039db8ac2d496948b3186c4d00a40`. Branch: `research/sarx-4r-closeout`.

The three tests registered as failing at the start stay registered, unchanged and visible:
`sarx_s2b_skin_error_gate`, `sarx_s4_B`, `sarx_s4_G`. No threshold, input or assertion of an
accepted S1–S4 test was changed in this closeout. Two still fail; `sarx_s4_B` now passes (Status).

## Status

Final code commit: `2e29d52`. The documentation and evidence commits after it change no source file, except that the CI workflow gains a build type (correction log 18).

| Phase | Verdict | One line |
|---|---|---|
| R1 skeletal articulation | **PASS** | joints on in the canonical runtime; both rigs fall articulated (energy ratio 1.0000, no solver tears); now also clean under ASan/UBSan |
| R2 binding accuracy | **PARTIAL** | S2-B exceedances 22 → 12, all on Quaternius fingers below voxel size; brawler passes every S2-B threshold; `sarx_s2b_skin_error_gate` still fails |
| R3 resolution independence | **PARTIAL** | both rigs bind and fall stably at 2 / 2.5 / 3 / 5 cm and Unknown grants zero torque; Quaternius ankles not actuated at 2.5 cm (FAIL); Quaternius at 5 cm cannot stand (now reported as Unknown legs, post-R8 fix) |
| R4 contact / balance | **PARTIAL** | brawler margin −0.079 → −0.028 (PASS); slip 0.039 → 0.032 (FAIL vs 0.03); 350 J @ 3.0 s no longer falls but covers less distance |
| R5 predictive adaptation | **PARTIAL** | original S4-B passes 27/27 under its unchanged criterion; held-out no-fall 11/21; in 10/21 every candidate falls |
| R6 fall recovery | **PASS** | prone/supine × 2 rigs, injured and forearm-lost cases get up without a pose snap; a severed leg stays down with its reason |
| R7 CPU cost | **PARTIAL** | sleeping 0.015 ms (target < 0.1, PASS); intact 0.62–0.70, wounded 4.7–5.0, dynamic 90–114 ms p50 (targets 0.2 / 2 / 8, FAIL) |
| R8 certification | **PARTIAL** | clean rebuild 36/38, only the two remaining registered failures; lib-only and consumer builds pass; sanitizers 31/31; Windows CI matches; Ubuntu CI not concluded when this was written; videos `PENDING_USER_REVIEW` |

Registered failing tests at the end of the closeout:
* `sarx_s2b_skin_error_gate`: still failing (R2).
* `sarx_s4_G`: still failing (intact walk slip 0.032 > 0.03, R4).
* `sarx_s4_B`: **now passes** under its original, unchanged criterion (R4 heel bound + R5 prediction). It stays registered.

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

### R1 follow-up made during R2 (same gates, re-run)

Changing the binding (R2) exposed further settling defects in the R1 solver; all were fixed in
the solver, none by changing a gate. Each is in the correction log (6–10).

- rigid bone-floor contact had no friction: a limit correction that rotated a toe into the floor
  came back as sideways motion every substep (video-6 never slept). Coulomb-style friction at the
  rigid contact (`ground_friction`).
- sub-resolution bones (a joint whose whole authored bone is < 4 voxels; the brawler's toes are 2)
  are welded to the nearest ancestor bone; fracture chips are excluded.
- the substep ends on a rigid contact pass, after up to 8 contact/joint rounds (3 rounds left
  either a joint gap of 0.13–0.20 h or bone 0.25–0.38 h below the floor); the final per-voxel floor
  pass skips rigid bone instead of re-fitting it afterwards.
- passive joint damping (`joint_damping` 0.1: fraction of segment relative angular velocity
  removed per substep, central couple) — without it a calf kept swinging at 3.2 J two seconds
  after landing (S4-C at t = 2.25 s).

After these: `sarx_articulation_tests` 206/206; full CTest 32/35 with only the registered three.

## R2 — binding accuracy and coverage (thresholds unchanged)

Changes (`src/rig_binding.cpp`); the binding reads **no animation clip**, so every S2-B clip
(walk, idle, upper) is held out by construction:

1. **Skin-restricted weights.** Each skin vertex is owned by one voxel (nearest centre within one
   voxel size, preferring a voxel whose bone influences the vertex); a voxel that owns skin gets
   the area-weighted mean of the authored weights of that skin. Interior voxels keep the nearest
   visible surface point (SARX-2 rule). Mode switch `SARX_BIND_WEIGHT_MODE` (0 = SARX-2 rule,
   2 = default) kept for ablation.
2. **Thin-feature completion.** In a region where at least a quarter of the skin has no voxel
   within one voxel size (the feature is thinner than the lattice), empty cells holding such skin
   are grown outward from the body in rounds (order-independent, face-connected).

| measure (S2-B, thresholds unchanged) | baseline `883c1c4` | R2 |
|---|---|---|
| exceedances | 22 of 412 | **12 of 412** |
| Quaternius coverage (>= 85 %) | 80.5 % FAIL | **97.2 % pass** |
| Quaternius pelvis / thighs / upper arms | 9 exceedances | **0** |
| Quaternius hands (RMS <= 6.25 mm, p95 <= 12.5 mm) | RMS 7.1, p95 15.7 mm | RMS 6.8, p95 16.7 mm — **FAIL (12 checks)** |
| brawler limb voxels > 25 % foreign-limb weight (0) | 2 FAIL | **0 pass** |
| brawler upper/thorax max error (<= 50 mm) | 75.4 mm FAIL | **41.7 mm pass** |
| brawler, all S2-B thresholds | 3 exceedances | **0** |

Why the hands remain: the 4-influence truncation costs 0.7 % of weight on average (measured), so
it is not the cause. One weight vector per 2.5 cm voxel has to stand in for several fingers that
are thinner than the voxel and move independently. Fitting the weights to the evaluation clips
would beat the gate but would also be tuning on the held-out data, so it was not done.

| gate | verdict |
|---|---|
| R2-A held-out accuracy | PARTIAL — every threshold met except the Quaternius hands (12 checks) |
| R2-B both rigs | PARTIAL — brawler PASS on all S2-B thresholds; Quaternius hands FAIL |
| R2-C diagnostic error maps | PARTIAL — per-region tables and uncovered-skin-by-region report in `evidence/sarx_4r/r2/s2b_gate.txt`; no spatial heat map |
| R2-D visible wound deformation | PENDING — video in R8 |

`sarx_s2b_skin_error_gate` stays registered and failing.

Side observation recorded so it is not mistaken for progress: an intermediate R2 candidate that
also grew voxels on the Quaternius feet made `sarx_s4_B` pass, because the *ablation* fell
(3.23 m -> 1.86 m) while the adaptive run was unchanged (2.58 -> 2.59 m). With the final rule it
fails again (adaptive 2.58 m, ablation 3.27 m). This is input sensitivity of the S4-B comparison,
not an adaptation result (see R5).

## R3 — resolution-independent topology

New registered test `sarx_resolution_tests` (`tests/test_resolution.cpp`, gates written in its
header before the first run): both rigs at 2, 2.5, 3, 5 cm. Result: 164/164 checks
(`evidence/sarx_4r/r3/resolution_tests.txt`).

| rig, h | binds | modelled / Unknown actuators | articulated release: E ratio, max joint gap, bone error |
|---|---|---|---|
| Quaternius 2.0 cm | yes | 38 / 4 (ankles) | 1.0000, 0.31 h, 0.00 h |
| Quaternius 2.5 cm | yes | 38 / 4 (ankles) | 1.0000, 0.18 h, 0.00 h |
| Quaternius 3.0 cm | yes | 34 / 8 (ankles, elbows) | 1.0000, 0.07 h, 0.00 h |
| Quaternius 5.0 cm | **yes** (baseline: rejected, `left_hand` owned no voxels) | 6 / 36 | 1.0000, 0.02 h, 0.00 h |
| brawler 2.0 cm | yes | 36 / 6 (waist) | 1.0000, 0.21 h, 0.00 h |
| brawler 2.5 cm | yes | 42 / 0 | 1.0000, 0.18 h, 0.00 h |
| brawler 3.0 cm | yes | 38 / 4 (elbows) | 1.0000, 0.11 h, 0.00 h |
| brawler 5.0 cm | yes | 20 / 22 | 1.0000, 0.06 h, 0.00 h |

Changes: the R2 thin-feature completion is what lets the Quaternius bind at 5 cm; the capability
model gained a capsular joint path (a joint with no bony contact is carried by the tissue that
spans it, flagged `capsular`; Unknown if there is none). No joint needed it in this sweep.

**Quaternius ankles at 2.5 cm: not achieved.** Measured: within 2.5 voxels of the ankle pivot the
anatomy is bone and skin only (no muscle or tendon voxel) and the calf actuator ends more than
2.5 h above the joint, so no actuator can insert on the foot. Two capability-side anchor
fallbacks (insertion on distal soft tissue, insertion through the skin sheath) were tried; neither
found an attachment, and both were reverted rather than inventing one. Making the ankle actuated
needs the binder to create tendon tissue across the ankle (Achilles), which changes the anatomy
under every S2/S3 test; left as the open item. The ankles stay Unknown and grant zero torque.

| gate | verdict |
|---|---|
| R3-A both rigs bind at 2 / 2.5 / 3 / 5 cm | PASS |
| R3-B articulated physics stable at every resolution | PASS |
| R3-C Unknown fails closed (zero torque, reason) | PASS |
| R3-D Quaternius ankles functional at 2.5 cm | FAIL |
| (reported) capability does not survive coarsening: 6 of 42 actuators modelled on Quaternius at 5 cm | — |

Full CTest 33/36: only the three registered failures.

## R4 — contact, balance and phase robustness (thresholds unchanged)

**Verdict: PARTIAL.** The balance-margin failure is fixed at its source. Intact-walk foot slip is still 2 mm over the bound.
The predeclared timing trials show that the reactive injured gait was fragile under both the old and the new transfer.

### Root cause of the S4-G margin failure
The 4 × 4 debugging trace (`SARX_BAL_DEBUG`) showed what happens at each margin minimum (t ≈ 2.38, 3.98, 4.78 s), at the start of single support:
* the COM is **behind** the stance heel (for example COM z 0.412 with the sole from z 0.483), not to the side, which is why the earlier lateral-shift sweep changed nothing;
* weight transfer ends with the root 0.3 × stride behind its rest offset over the new stance contact.

The rigs differ in where the contact point sits on the foot:

| rig | root ahead of contact (rest) | heel behind contact | root after the old back-off |
|---|---|---|---|
| Quaternius | 0.052 m | 0.062 m | 0.056 m behind contact, inside the heel |
| brawler | 0.012 m | 0.013 m | 0.096 m behind contact, **0.083 m outside the heel** |

**Fix:** the back-off is bounded by the stance sole's heel. That is `clamp(ahead + heel − heel_margin, 0, 0.3·stride)`, with `heel_margin` 0.02 m. Both distances come from the rig's rest geometry, and `heel_margin` was fixed before any run.

### S4-G intact walk (`s4g_b_walk_turn_stop`), thresholds unchanged
| metric | threshold | baseline | now |
|---|---|---|---|
| min balance margin | ≥ −0.05 m | −0.079 | **−0.028 (PASS)** |
| planted-foot slip | ≤ 0.03 m | 0.039 | **0.032 (FAIL)** |

The remaining slip occurs during double support in turns. The trailing loaded foot is pulled up and back by 2–3 cm (d.y > 0) while its share is still above 0.5, because the trailing leg is overextended.
Two attempts were made and **reverted**; both are recorded here:
1. Early touchdown when the stance leg saturates. Healthy gait saturates routinely, so this fired everywhere and S4-G went from 2 to 5 failing checks.
2. Lowering the root during transfer to keep the trailing hip within 0.97 of leg reach. The deeper crouch collapsed the brawler at 0.3 m.

### Side effect on the e350 held-out case, reported rather than hidden
With the heel bound alone (reactive controller), `s4g_b_knee_e350` changed from walking to falling.
Its earlier pass had a minimum margin of −0.079 m, so it relied on a COM outside the support region. The R5 predictive controller restores it (see R5).

### Predeclared timing trials (`evidence/sarx_4r/r4/protocol.md`, written before running)
The protocol covers the brawler, a knee_L crush at 250/350/500 J, and injury times from 2.50 to 4.00 s, giving 21 pairs, each run as adaptive plus ablation.
Script: `tools/sweeps/r4_trials.py`.

| controller | adaptive no-fall | adaptive ≥ ablation distance | pre-injury margin ≥ −0.05 |
|---|---|---|---|
| legacy back-off, reactive | 6/21 | 16/21 | 0/21 |
| heel bound, reactive | 3/21 | 10/21 | 21/21 |
| heel bound, predictive (R5) | **11/21** | 13/21 | 21/21 |

**The 350 J at 3.0 s counter-example:**
* Reactive, legacy and heel-bound alike: the adaptive controller falls and covers less than the ablation.
* Predictive: it no longer falls, because every walking candidate falls in its rollout and the controller stops (no-fall PASS).
* It still covers less distance (1.16 m vs 1.55 m), because the ablation's distance includes its fall. Distance FAIL is kept as recorded.

R4-A (margin) PASS · R4-B (slip) FAIL · R4-C (counter-example) PARTIAL · R4-D (expanded trials) PARTIAL.
Evidence is in `evidence/sarx_4r/r4/`:
* `trials_legacy_backoff.log`
* `trials_heel_bound_reactive.log`

## R5 — predictive injury adaptation

**Verdict: PARTIAL.** The original S4-B criterion now passes and stays active, unchanged; the secondary protocol improved but is not solved.

### Design (frozen before held-out runs: `evidence/sarx_4r/r5/preregistration.md`, commit 31f02a6, code 59006f2)
**Trigger and rollout:**
* A damage replan while walking sets `prediction_pending`.
* `Scenario::predict` makes full-state copies with `rollout_copy()`: body, runtime and controller, with the past timeline only, so no future events.
* Each candidate is simulated for 3.0 s with the same physics.

**Candidate family**, varied on the most impaired leg:
* the reactive plan
* each stride scale at the reactive knee reserve
* each knee reserve at the reactive stride
* the unadapted gait
* stop

**Score**, lexicographic:
1. no fall
2. planted-foot drift ≤ ½ shortest sole length
3. distance minus drift growth

The ablation (`adapt: false`) never predicts. Development used S4-B only, in three recorded iterations; the held-out sets were S4-G, the R4 protocol, and the S4 suite.

### Results
| check | result |
|---|---|
| S4-B (original, active) | **PASS 27/27**. e500: adaptive 2.87 m vs ablation 1.82 m (falls). e700: 2.55 m vs 1.66 m (falls). Drift 0.102 / 0.134 m (bound 0.25) |
| S4-G e250 / e350 (held out) | PASS; e350 adaptive 2.31 m vs ablation 1.55 m (falls) |
| S4 suite A..H (held out) | 181/182; the only failure is S4-G intact slip (R4-B) |
| R4 protocol (held out) | no-fall 11/21 (reactive 3/21), adaptive ≥ ablation 13/21 |
| new group `sarx_s4_P` | 11/11: rollout copies continue bit-identically (state digest and controller), the ablation never predicts, the committed plan does not fall within its predicted horizon |

**Where it still fails:** in 10 of 21 trials **every** candidate falls, the stop option included. The injury lands while the injured leg is loaded, and the collapse follows within 0.15–0.35 s.
The candidate family only changes future steps. Catching these cases needs an in-step action, such as an immediate swing-foot plant or a step-back, and is not done.

**Cost:** 10 rollouts take 3.4–10 s of wall time per decision on this container. It is a research evaluator, not a real-time controller, and it is excluded from the R7 frame-time figures.

**Accidental-pass check:** the S4-B ablations now fall because of the R4 heel bound, which is applied identically to both arms of the comparison. Under the reactive controller with the heel bound, S4-B already ran with no failing checks before prediction was added (adaptive 2.56 / 2.22 m, ablations fell at 1.82 / 1.66 m).
Prediction is what fixes the e350 regression and raises the protocol no-fall rate. The S4-B pass does not rest on prediction alone.

## R6 — autonomous fall recovery

**Verdict: PASS** on the predeclared gates. The fidelity limit is stated below.

### Design (`src/recovery.cpp`, ADR in `docs/sarx_4r_architecture.md`)
The sequence is fall → settle → assess → plan → recover.

**Settle:** fastest voxel of the main body < 0.15 m/s for 0.5 s (timeout 6 s).

**Assess:** prospective capability, meaning the anatomy as it is with the "released = passive" blanket rule skipped and every anatomical rule kept, including fail-closed Unknown:
* Both legs must bear weight (not Invalid, not Unknown).
* There must be a squat that both legs hold within the commit margin, with the feet flat (≤ 0.15 rad).
* Depths are tried deepest first. With a weakened leg the assessment also tries giving that leg 35 % or 20 % of the weight, with the root moved toward the stronger foot.
* If nothing works the body stays down, and the reason names the leg or actuator.

**Re-acquire** (`AnatomyBody::reacquire_rig`):
* The voxels that held the rig at release regain it, but only those still in the largest root-bone component. Detached branches never regain it.
* Voxels simulated at release (wounds) stay simulated.
* Each re-driven voxel blends from its physical position into the ground-fitted skinned pose over 0.35 s, so there is no snap.

**Gather** (1.6 s): measured lying pose → squat. Joint-local rotations are slerped about each pivot, so the skeleton stays connected.
* The pelvis turns upright along the shortest arc, so prone gets up over the knees and supine sits up.
* The lowest driven voxel is held on the ground, and the COM horizontal stays where the body lay.

**Rise** (1.4 s): feet fixed and kept level; the root goes up to standing height, then control hands over to Stand.

### Results (`evidence/sarx_4r/r6/recovery_tests.txt`, `sarx_recovery_tests` 59/59 after R7 (53/53 at R6))
| scenario | outcome | max voxel move / frame (≤ 0.10) | lowest driven voxel (≥ −0.02) |
|---|---|---|---|
| Quaternius prone | recovers, squat 0.16 m, 40 % budget | 0.037 m | −0.006 m |
| Quaternius supine | recovers | 0.035 m | −0.003 m |
| brawler prone (second rig) | recovers, squat 0.11 m, 44 % | 0.039 m | −0.017 m |
| brawler supine | recovers | 0.028 m | −0.008 m |
| Quaternius, left knee 500 J then shoved | recovers favouring the right leg (left 35 %), 82–85 % budget | 0.039 m | −0.006 m |
| Quaternius, forearm severed then shoved | recovers; the forearm island is never driven | 0.036 m | −0.011 m |
| Quaternius, lower leg severed | **stays down**: "left_leg cannot bear weight (invalid: effector 0% attached)" | — | — |

Every recovery keeps standing ≥ 2 s at ≥ 95 % height (R6-D). Wound voxels stay simulated (R6-E).

**Limits:**
* The get-up is a kinematic plan gated by static torque feasibility, the same fidelity as the gait. It is not a dynamic simulation of pushing off the ground.
* Arms are not used for support.
* The flat-foot constraint limits the squat to 0.11–0.16 m on these rigs.
* One-legged get-up is not attempted.

**Effect on an existing fixture:** the solver test `video6` needs the body to fall. It now runs with the pre-4R controller (prediction, recovery and the heel bound off), which is the controller that produced that fall, so the solver gate is unchanged. A new check records that the current controller does **not** fall there: it stops after the injury and balances on one leg after the sever. See correction log 15.

## R7 — profiling and CPU cost

**Verdict: PARTIAL.** Sleeping meets its stretch target. Intact, wounded and fully dynamic do not.

### Method (`tools/sarx_runtime_bench.cpp`, target `sarx_runtime_bench`)
* Quaternius at 2.5 cm (5484 voxels), 60 Hz, shared worker pool, this 4-core container. Nothing else ran during a measurement.
* Four states, each prepared by an ordinary scenario before timing starts:
  * intact = walking, all voxels rig-driven;
  * wounded = walking after a 500 J knee crush (a simulated wound region);
  * dynamic = fully released, falling articulated body;
  * sleeping = released body at rest, every voxel asleep.
* Actor counts 1 / 10 / 50 (independent bodies stepped one after another). Three trials, interleaved: the order of (state, count) is rotated per trial.
* Reported per actor-step and per frame (all actors): p50 / p95 / p99 / max.
* **Core** timing (default) = `AdaptiveController::update` + `AnatomicalRuntime::step`, the per-frame cost a consumer pays.
  **Harness** timing (`--harness`) = `Scenario::advance`, which also records the per-frame test row. The pre-R7 baseline was measured in harness mode, so the before/after comparison below uses harness mode on both sides.
* Prediction (R5) and recovery (R6) are off in the bench scenarios. The R5 evaluator costs seconds per decision and is a research tool (R5 section).

### Changes (ADR-5)
* True sleep fast path: when every live voxel is asleep and no re-acquisition blend is running, `AnatomyBody::step` returns at once and the runtime skips its island refresh. Waking only happens through residency changes (`activate_sphere` from damage or impulses, `reacquire_rig`).
* Rig-driven voxels: the kinematic drive and the rig-target computation run on the shared pool (disjoint writes, so results are deterministic); corners are formed from three scaled frame columns.
* The grounded scan of bone clusters runs only when a cluster is dynamic; an all-kinematic body skips the active-bond rebuild.
* Island kinematics are computed in one fused pass (`voxel_center_velocity`, same arithmetic, bit-identical digests).

### Results, core timing (`evidence/sarx_4r/r7/after_core.tsv`), ms per actor-step
| state | actors | p50 | p95 | p99 | max | stretch target | verdict |
|---|---|---|---|---|---|---|---|
| intact | 1 / 10 / 50 | 0.697 / 0.621 / 0.624 | 1.004 / 0.974 / 0.831 | 1.377 / 1.670 / 1.134 | 1.792 / 3.833 / 3.259 | < 0.2 | FAIL |
| wounded | 1 / 10 / 50 | 4.787 / 4.994 / 4.730 | 5.876 / 6.167 / 6.305 | 6.448 / 7.310 / 7.409 | 6.597 / 13.397 / 13.527 | < 2 | FAIL |
| dynamic | 1 / 10 / 50 | 89.5 / 114.2 / 101.7 | 132.0 / 164.6 / 155.3 | 148.9 / 199.0 / 177.3 | 154.7 / 202.8 / 205.8 | < 8 | FAIL |
| sleeping | 1 / 10 / 50 | 0.015 / 0.015 / 0.015 | 0.020 / 0.026 / 0.024 | 0.039 / 0.035 / 0.045 | 0.079 / 0.123 / 0.137 | < 0.1 | PASS (p50–p99; the max exceeds 0.1 at 10 and 50 actors) |

Whole frame at 50 actors (p50): intact 31.6 ms, wounded 241 ms, dynamic 5.5 s, sleeping 0.80 ms.

### Before / after, harness timing (`baseline_harness.tsv` at 2d1f921, `after_harness.tsv`), p50 ms per actor-step
| state | actors | before p50 | after p50 | change | before p99 | after p99 |
|---|---|---|---|---|---|---|
| intact | 1 | 1.154 | 0.619 | -46 % | 1.983 | 0.906 |
| intact | 10 | 1.194 | 0.610 | -49 % | 1.976 | 0.904 |
| intact | 50 | 0.956 | 0.661 | -31 % | 1.530 | 1.516 |
| wounded | 1 | 5.075 | 4.767 | -6 % | 9.598 | 15.059 |
| wounded | 10 | 5.803 | 4.998 | -14 % | 9.872 | 12.098 |
| wounded | 50 | 5.734 | 4.870 | -15 % | 9.635 | 7.466 |
| dynamic | 1 | 92.263 | 94.514 | +2 % | 203.619 | 204.858 |
| dynamic | 10 | 124.056 | 113.968 | -8 % | 219.346 | 190.978 |
| dynamic | 50 | 113.163 | 97.315 | -14 % | 222.391 | 188.838 |
| sleeping | 1 | 0.405 | 0.020 | -95 % | 0.746 | 0.070 |
| sleeping | 10 | 0.417 | 0.020 | -95 % | 0.706 | 0.061 |
| sleeping | 50 | 0.510 | 0.021 | -96 % | 0.668 | 0.074 |

p50 change: intact −31 to −49 %, wounded −6 to −15 %, sleeping −95 %. The dynamic rows (−14 to +2 %) are within the spread between trials of the same build (the baseline itself ranges 92–124 ms), and no dynamic-path change was made, so no dynamic improvement is claimed. Wounded p99 is worse at 1 and 10 actors (9.6 → 15.1 ms, 9.9 → 12.1 ms) and better at 50; with 120 / 1200 samples the 1-actor p99 is set by about one frame, so this is reported, not explained.

### Where the time goes, and what was not done
* Fully dynamic: dominated by `move_cluster` inside the rigid joint loop (`solve_bone_joints_rigid`), which moves every follower voxel at every joint iteration. Restructuring it (segment frames only during iteration, one write-back) is the next step. It is not done here, and the joints-on solver was not weakened to save time.
* Wounded: the VGS/PBD solve of the wound region at full substeps.
* Intact: still touches every voxel every frame (8 corners each). Getting under 0.2 ms needs a skinning path that does not materialise per-voxel corners, which is a larger change than this closeout allows.

### Sleep and wake correctness (`sarx_recovery_tests`, `sleep_and_wake`)
* After the knockdown settles, the body sleeps, the fast path is taken, and the state digest is unchanged over 30 frames.
* Damage aimed at the lying body wakes it; it sleeps again; an impulse wakes it again.

### Bug fixed on the way (predates the closeout)
Damage applied to a released (passive) body was aimed using the skeletal pose from the moment of release, so on a body that had since fallen it could miss. `Scenario` now aims it at each joint's measured bone frame. This changed the `video6` articulation fixture: the scripted sever now lands on the fallen brawler and splits it (2 islands, 134 bonds parted by the damage command). The fixture's solver checks (no solver tears, no ejected islands) now subtract what the damage commands themselves did, and print both numbers. See correction log 17.

## R8 — certification

**Verdict: PARTIAL.** Every local gate passed, apart from the two registered failures that remain. Linux CI had not concluded when this was written, and the videos await user review.

| gate | result | evidence |
|---|---|---|
| Clean rebuild at the final code commit (`git archive 2e29d52`, fresh Release build dir) | builds, no errors | `evidence/sarx_4r/r8/clean_build.txt` |
| Full CTest | **36/38**; failing: `sarx_s4_G`, `sarx_s2b_skin_error_gate` (registered). `sarx_s4_B` passes | `evidence/sarx_4r/r8/full_ctest.txt` |
| Library only (`SARX_BUILD_TESTS=OFF SARX_BUILD_TOOLS=OFF`) | builds | `evidence/sarx_4r/r8/lib_and_consumer.txt` |
| Out-of-tree consumer (`examples/minimal_consumer`) | builds and runs (legacy XPBD 11 regions; anatomy 5484 voxels, walks 0.56 m) | same file |
| ASan + UBSan (`-fsanitize=address,undefined -fno-sanitize-recover=undefined`, leaks on) | **31/31**, no reports. Covers every test except the long S4 scenario groups B/C/F/G/H/P and the S2-B gate; includes articulation (full-body falls), resolution and recovery | `evidence/sarx_4r/r8/sanitizers_ctest.txt` |
| CI Windows (`windows-latest`, Release) at `2e29d52` | 36/38, the same two registered failures; job concludes "failure" because of them | Actions run 50371990732 |
| CI Ubuntu (`ubuntu-latest`) at `2e29d52` | **not concluded** when this was written. The workflow configured Ubuntu without a build type (unoptimised): at `77455d8` it took 81 min and showed only the registered failures; with the R5 evaluator and R6 scenarios the runs since `c5b4eb2` were still running after 2.5 h. The workflow now builds Release (correction log 18); the result of that run is not claimed here | Actions runs 50354010982, 50362713098, 50371990732 |
| Seven videos | rendered, **PENDING_USER_REVIEW** | `evidence/sarx_4r/videos/README.md` |

CI is never green on this branch: the registered failures make every job conclude "failure". That is expected and is not hidden.

### Findings made while certifying
* **Quaternius at 5 cm cannot stand.** In the layered-anatomy video, the controller drops the body on the first frame ("left_leg cannot hold single support"). This matches R3's recorded loss: only 6 of 42 actuators are modelled at 5 cm. But the capability panel still lists the legs as viable, and the reason text does not name the missing actuators. That diagnostic inconsistency was open at R8 and is **fixed after R8** (next section). The brawler at 5 cm walks.
* The sanitizer run covers the full-body falls that R1 listed as not yet run under sanitizers. That item is closed.

## Follow-up after R8: chain-level fail-closed capability

**Cause.** At 5 cm, every leg and arm actuator of the Quaternius is Unknown: only the 6 waist actuators are modelled. The chain summary skips Unknown actuators when it computes motor capacity. That rule exists so that Unknown ankles at 2.5 cm do not disable an otherwise modelled leg. With *no* modelled actuator left, though, the capacity stayed at its default of 100 % and the chains read "viable". The actions `stand`, `walk` and `support:*` then read viable too.

The motor skeleton made the Unknown leg axes passive, as fail-closed requires. The stride planner's IK therefore could not converge, and the controller dropped the body. Its message reported "needs 0 % of its budget", but the torque budget was never the limit.

**Fix** (`src/capability.cpp`, `src/adaptive_controller.cpp`, `tools/sarx_unified.cpp`):
* A chain whose actuators are all Unknown is now **Unknown**, with motor capacity 0 and the reason "no actuator modelled at this resolution (N unknown)". The actions on it inherit that: `stand` and `walk` are Unknown at 5 cm.
* Every chain reports `unmodelled_actuators`. The video panel shows it as "unk N", and Unknown chains get their own colour instead of the Invalid red.
* When the stride planner rejects a posture because the IK cannot reach it, the message now says "foot placement unreachable (IK error …, n of m joint axes have no modelled actuator)" instead of a torque percentage.
* On the 5 cm run the body still goes down on the first frame, which is correct with no modelled leg muscle. The reason is now "left_leg not drivable (no actuator modelled at this resolution (10 unknown)); no supporting limb remains".

**Scope.** Only chains with zero modelled actuators change. Across both rigs at 2 / 2.5 / 3 / 5 cm, that is the Quaternius at 5 cm (both legs, both arms) and nothing else. A chain with some Unknown actuators keeps its earlier status, and its count is now visible. Two cases:
* Quaternius ankles at 2.5 cm: "unk 2".
* Brawler legs at 5 cm: knees and ankles Unknown, "unk 4". It still walks on its modelled hips with passive knees. That is a fidelity limit and stays open.

**Test.** `sarx_resolution_tests` gained a per-chain check: the Unknown count must be reported, a chain with no modelled actuator must be Unknown with zero motor capacity, and no action on it may be Viable. The suite now runs 208 checks, up from 164. Run against the pre-fix capability code, 12 of the new checks fail, all on the Quaternius at 5 cm; with the fix, 208/208 pass. No existing check or threshold changed.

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
| 6 | R1/R2 | `strain_damping` 0.2 -> 0.5 | chosen on S4-C t = 2.25 s, where 0.2 left a 1.2 m/s flutter; 1.0 overshoots (1.7 m/s); evaluated on the full suite afterwards | 0.2 run kept in this log |
| 7 | R1/R2 | joint limit step 0.02 -> 0.1 rad/pass | 0.02 could not recover a 2-voxel toe turned ~160 deg past its limit by the floor; 1.0 pumped energy (x1.17) | both recorded |
| 8 | R2 | `joint_damping` 0.1 added | fixed before evaluation; motivated by a sustained 3.2 J calf swing | — |
| 9 | R2 | thin-feature growth limited to regions >= 25 % unrepresented | unrestricted growth added flapping single voxels on the Quaternius feet and broke rest checks | unrestricted run: 15 exceedances and two rest failures, kept in `evidence/sarx_4r/r2/ctest_full_first.txt` |
| 10 | R2 | second-pass limb exclusivity removed | it dropped authored inner-thigh blend weights (p95 13.7 mm, over the limit); the > 25 % foreign-limb gate holds without it (0) | — |
| 11 | R4 | double-support back-off bounded by the stance heel (`heel_margin` 0.02 m) | brawler COM 8 cm behind the heel at single-support start; Quaternius unchanged in kind | reactive e350 regression recorded (R4 section) |
| 12 | R4 | early touchdown, transfer crouch | tried and reverted (made S4-G worse) | logged in R4 section |
| 13 | R5 | rollout horizon 1.6 → 3.0 s; drift term; support-loss rule | dev-set (S4-B) iterations before freezing | all three iterations in `evidence/sarx_4r/r5/preregistration.md` |
| 14 | R5 | new test group `sarx_s4_P` | added; supersedes nothing | — |
| 15 | R6 | `video6` articulated-fall fixture runs with the pre-4R controller (`predictive:false, heel_margin:-1, recover:false`) | R4/R5 controller no longer falls there; the solver gate needs the fall; the new non-falling behaviour is its own check | the fixture's scenario file is unchanged |
| 16 | R6 | ground fit at re-acquisition | the first evaluation failed R6-C (2.3–3.1 cm under ground during the re-acquisition blend); fixed in code (blend rebased on the ground-fitted pose); gate unchanged | first-run numbers in this entry |
| 17 | R7 | `video6` solver checks subtract islands and parted bonds caused by damage commands issued after release | the passive-damage aiming fix (R7) makes the scripted sever land on the fallen body; it was missing before; solver-caused tears and ejections are still required to be 0 | damage effects printed by the test (2 islands, 134 bonds); solver tears 0 |
| 18 | R8 | CI configure step passes `-DCMAKE_BUILD_TYPE=Release` | Ubuntu (single-config generator) built unoptimised while Windows built Release; with the R5/R6 workload the Ubuntu job ran for hours | no test, threshold or input changed; runs before this commit are listed in R8 |
| 19 | post-R8 | chain capability fails closed when no actuator of the chain is modelled; planner reports IK failure as such | Quaternius 5 cm legs read "viable, motor 100 %" with every leg actuator Unknown (R8 finding) | R8 video 2 kept as rendered (old panel); `sarx_resolution_tests` 164 → 208 checks, pre-fix run fails 12 |
