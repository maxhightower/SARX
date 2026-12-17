# SARX-1..4 acceptance report

Branch `claude/great-brown-x1gqzo` (the handoff suggested
`research/sarx-1-4-unified-anatomical-motion`; this session may only push to the branch above).
Verdict vocabulary: PASS / PARTIAL / FAIL / BLOCKED. Numbers below were produced on a shared
4-vCPU Intel Xeon 2.10 GHz Linux VM, GCC, Release. No frame-rate or physical-realism claim is
made beyond the measurements listed.

| milestone | verdict | open items |
| --- | --- | --- |
| SARX-1 one authoritative runtime | **PASS** | Windows verified through CI only (see CI section) |
| SARX-2 rig-to-volume binding | **PARTIAL** | S2-B: 22 of 412 skin-error thresholds exceeded; Quaternius rejected at 5 cm |
| SARX-3 capability model | **PASS** | resolution-dependent abstractions listed below |
| SARX-4 adaptation / balance / action | **PARTIAL** | S4-B: one pre-declared criterion fails at 500 J; S4-G: two criteria fail on the second rig; one phase counter-example |

CTest (full build, 34 entries): **31 pass, 3 fail**. The three failures are the open gates kept
visible on purpose: `sarx_s2b_skin_error_gate`, `sarx_s4_B`, `sarx_s4_G`.
Library-only build (`-DSARX_BUILD_TOOLS=OFF`, 16 entries): 13 pass, the same 3 fail.
Logs: `evidence/sarx_1_4/logs/ctest_full.txt`, `ctest_library_only.txt`.

## SARX-1

| gate | verdict | evidence |
| --- | --- | --- |
| S1-A baselines and ancestry | PASS | nine input branches built fresh, all CTest exit 0 (`evidence/sarx_1_4/baselines/SUMMARY.txt`: m2e1c 18/18, v05 13/13, townward 18/18, v04b 11/11, m1 16/16, m2_1 16/16, m2c 16/16, m2d1 16/16, m2e1_pr8 16/16). All legacy tests are still registered and pass in the merged tree. |
| S1-B library-only + consumer | PASS | library-only configure/build/ctest; `examples/minimal_consumer` builds out of tree against the public headers and runs both the legacy `CharacterRuntime` calls and the unified runtime (`evidence/sarx_1_4/logs/minimal_consumer.txt`, exit 0). |
| S1-C rig-driven damage transaction | PASS | `sarx_unified_runtime_tests`: geometry damage -> material/connectivity change, detached island, region loss, rig authority revoked for the island only, identical event ids / digests on replay, membership and momentum checks, unrelated regions unchanged. |
| S1-D legacy regressions | PASS | M1/M2 gates including certified D1 and E1-B pass. **E1-A remains `BLOCKED_ON_AUTHORED_ELBOW_MOTION`** (`docs/m2e1_report.md`); nothing in this work closes it. |
| S1-E before/after cost | PASS (noise-limited) | table below |

One legacy fixture was *completed*, not weakened: the M2 viability fixture in
`tests/test_main.cpp` now declares pelvis/spine/arm regions, because the fail-closed fix makes an
undeclared region `Unknown` (previously it silently counted as capable).

V0.5 benchmark (`sarx_anatomy_bench`, 2 cm, 8004 voxels), baseline `752cc8f` vs this branch,
alternating runs (`evidence/sarx_1_4/bench/v05_before_after.txt`), p95 ms per frame:

| scene | before #1 | after #1 | before #2 | after #2 |
| --- | --- | --- | --- | --- |
| intact (0 dynamic) | 0.624 | 0.693 | 0.803 | 0.709 |
| wounded (1036 dynamic) | 4.564 | 5.564 | 6.057 | 6.092 |
| dynamic (8004) | 17.002 | 16.599 | 16.225 | 16.108 |
| corpse (8004) | 18.380 | 18.681 | 19.024 | 17.160 |

Pass 1 shows +22% on "wounded", above the 15% investigate line; pass 2 shows +0.6% with the
baseline itself moving 33% between passes. Conclusion: run-to-run spread on this VM exceeds the
difference; no consistent regression was found. One behaviour change in this legacy scene: the
corpse now falls asleep within the 240 measured frames (0 voxels still simulated, was 8004).

## SARX-2

| gate | verdict | evidence |
| --- | --- | --- |
| S2-A two rigs from config | PASS | Quaternius (authored glTF, T-pose) and `sarx_brawler` (procedurally generated GLB, A-pose, different joint names and hierarchy) bind from their schema files; invalid rig / schema inputs give actionable errors (`sarx_rig_binding_tests`). |
| S2-B animated skin error | **FAIL (open)** | thresholds fixed before measuring: per region RMS <= 0.25 h, p95 <= 0.5 h, max <= 2 h, coverage >= 85%, no limb voxel > 25% weighted to another limb. 22 of 412 exceeded (`evidence/sarx_1_4/logs/s2_rig_binding.txt`): Quaternius coverage 80.5%; hands RMS 7.1 mm / p95 15.6 mm; pelvis RMS 6.4 mm, max 61 mm; thighs max 51 mm; upper arms p95 13.1-13.5 mm in the upper-body clip; brawler: 2 limb voxels above the foreign-weight bound, thorax max 75 mm in Wave. |
| S2-C world-space damage on the animated body | PASS | partial vs complete cut differ (brawler: 4 bonds / 0 islands vs 18 bonds / 1 island of 166 voxels); the loose island inherits 0.46-0.58 m/s, falls 0.63 m in 40 frames, never re-attaches; unrelated rest cell ids and material histograms unchanged. |
| S2-D continuous render | PASS (visual authority: Max) | `video1_layers_animation_damage.mp4`: external and cutaway of the same state, inspected. |
| S2-E cost and determinism | PARTIAL | deterministic import digests at every accepted resolution; Quaternius 3 cm 3128 voxels / 103 ms, 2 cm 10656 / 220 ms; brawler 5 cm 677, 3 cm 3280, 2 cm 10883 / 408 ms. **Quaternius at 5 cm is rejected by the binder** ("contact region 'left_hand' owns no voxels") and reported as REJECTED, not skipped. |

Definition changes made while building the S2-B metric (before the gate numbers above were
taken): a vertex is matched to a voxel within one voxel and prefers a voxel of its influencing
bone; "shares attachment" was changed from "any foreign weight" to "> 25% foreign weight"
(weights are smooth across the groin and armpit by construction of linear-blend skinning).
Different limbs are never bonded (`bond_group`).

## SARX-3

`sarx_capability_tests`: 539 checks pass (`evidence/sarx_1_4/logs/s3_capability.txt`).

| gate | verdict | evidence |
| --- | --- | --- |
| S3-A unit model | PASS | intact = 1.00; parting 2/9, 5/9, 7/9, 9/9 load-path bonds gives exactly 0.778, 0.444, 0.222, 0 (brawler 7 bonds likewise); 50% hit points on every bond -> 0.50; severed load path with > 80% of muscle volume present -> 0 (bottleneck, not volume); antagonist unaffected; Unknown / empty snapshot / unknown ids grant zero torque. |
| S3-B same command, graded injury | PASS | raise both arms holding 10 kg; left deltoid crushed: |

| crush J | capacity | budget N m | realised elevation deg (command 0) | intact right arm |
| --- | --- | --- | --- | --- |
| 0 | 1.000 | 85.0 | 0.0 | 0.0 |
| 60 | 0.872 | 74.1 | 0.0 | 0.0 |
| 120 | 0.744 | 63.2 | 0.0 | 0.0 |
| 180 | 0.616 | 52.4 | -27.7 | 0.0 |
| 260 | 0.445 | 37.9 | -50.1 | 0.0 |
| 400 | 0.147 | 12.5 | -78.2 | 0.0 |

| gate | verdict | evidence |
| --- | --- | --- |
| S3-C location / material | PASS | the same 500 J blow: front of thigh -> extensor -0.54 / flexor -0.09; back of thigh -> flexor -0.58 / extensor -0.03; arm -> no leg change. The same bullet spends 62 J through thigh muscle and 441 J through the femur. Read back through `evaluate()` only. |
| S3-D repeated injuries | PASS | four injuries while walking: capacities only fall, torque within budget on every frame and DOF, severed segment has zero authority, identical digest and snapshot on replay. |
| S3-E inspection | PASS | per-frame TSV exposes budgets, torques, chain capacities; thresholds, mirrored-injury symmetry (0.564 / 0.564), commit/abort hysteresis band (refuse from 18.0 kg, abort from 21.0 kg). |

Stated abstractions (also in the architecture document): `shared_cuff` and `soft_anchor`
fallbacks are flagged per actuator; Quaternius ankle actuators are `Unknown` at 2.5 cm and the
ankles are passive; at 2.5 cm one bullet through the femur removes the leg's whole bone load path
(the femur is 1-2 voxels across).

## SARX-4

All cases are scenario files in `scenarios/` played by one binary (`sarx_adaptive_tests`, the same
runner as `sarx_unified run`). Thresholds were written into `tests/test_adaptive.cpp` before the
held-out severities were first run. Development severities (seen while building): knee crush
50, 150, 400, 600, 800, 1000, 2500 J on Quaternius; 200, 300, 400, 600 J on the brawler.
**Held-out, first run recorded in `evidence/sarx_1_4/logs/s4_first_run/`:** Quaternius 500 and
700 J, brawler 250 and 350 J, all at t = 3.5 s.

| gate | verdict | result |
| --- | --- | --- |
| S4-A intact walk / turn / stop | PASS | 2.70 m, planted-foot drift 0.012 m, heading +1.01 rad for 1.00 commanded, stops and stands, 0 replans, min balance margin -0.044 m (fall threshold -0.05). |
| S4-B mid-stride partial impairment | **PARTIAL** | 700 J (capacity 0.224): adaptive keeps walking (stride x0.45, stiff knee, 1.08 m after injury, drift 0.005 m); the ablation falls 0.55 m later. 500 J (capacity 0.446): adaptive keeps walking (stride x0.80, 1.43 m after injury, drift 0.005 m, height >= 0.96); the ablation does **not** fall and covers **2.08 m** with 0.158 m foot drift and a sag to 0.83 of standing height. The pre-declared criterion "adaptive covers at least the ablation's distance" therefore **fails at 500 J**. 26 of 27 checks pass. |
| S4-C loss of support | PASS | stance leg severed mid-stride: fall begins 0.017 s later, body centre of mass ends at 0.10 m (1.02 m walking), severed leg is its own island, rig released, no recovery claimed. |
| S4-D partial upper-limb impairment during reach | PASS | 15 kg loaded reach; shoulder crush 200 J (arm motor capacity 0.58): the committed arm completes; 320 J (0.33, hand still attached): abandoned for the stated torque reason, the other arm completes. |
| S4-E arm lost during a committed reach | PASS | with a reachable target the other arm completes within 3 cm; with an unreachable one the action reports failure naming the arm and "out of reach", and the character stands. |
| S4-F second / third injuries | PASS (see counter-example) | two schedules with mirrored sides and shifted phase: identical state digest, per-frame record and decisions on replay; each injury replanned; torque within budget; planted-foot drift 0.148 / 0.157 m (bound 0.25). |
| S4-G second rig | **PARTIAL** | brawler: 250 J and 350 J held-out injuries adapted (1.69 m / 1.56 m after injury; ablation falls after 0.47 m / 0.41 m); support loss -> fall (COM 0.09 m); reach alternatives pass. **Fail:** intact walk-turn-stop has planted-foot drift 0.039 m (> 0.03) and balance margin -0.079 m (< -0.05, for less than the 0.2 s fall timer). 62 of 64 checks pass. |
| S4-H infeasible requests | PASS | unreachable target and 60 kg payload: failure with reason, no arm committed; walk with one leg: never walks, balances on the remaining leg; both knee extensors destroyed: falls with "no supporting limb remains". |

**Counter-example found while rendering video 6 (not a gate, reported because it bears on S4-F/G):**
the brawler with the same 350 J injury applied at t = 3.0 s instead of 3.5 s replans (stride x0.60)
and then collapses 1.1 s later. Adaptation on the second rig is phase-sensitive.

### History of the first run (nothing was relaxed)

First run of the matrix: D passed; A, B, C, E, F, G, H each had failing checks.

| finding | kind | action |
| --- | --- | --- |
| turn realised 0.59 rad of 1.00 commanded (threshold 0.6) | controller defect: heading advanced only during swing | swing now covers the turn commanded for the whole step period; threshold unchanged; rerun 1.01 rad |
| replay check compared TSV including wall-clock columns | test instrument | `Scenario::tsv(false)` omits the two timing columns |
| "root ends below standing height" read the kinematic root, which is abandoned on release | test instrument | measures the physical body (largest island COM) |
| reach error read after the arm had returned to neutral | test instrument | uses the error at completion |
| torque over budget in the first falling frames | defect: stale motor torque reported after release | motors are relaxed when the rig is released |
| released bodies gained energy and flew apart | solver defect (pre-existing in the integration) | bone frames follow the rig, bone bound rigidly, bone ball joints off for rig-bound bodies (architecture: "Known solver limits") |
| a light crush on a moving limb tore the limb off one tick later | solver defect (animated bone anchors unrotated) | fixed as above; S4-D depends on it |
| 500 J: ablation out-walks the adaptive gait | real result | kept as a failing check |
| brawler intact gait drift / margin | real result | kept as failing checks |

Earlier design changes (before any acceptance run): ground reaction through the centre of mass
with a friction cone (a purely vertical reaction overstated hip torque), authored torques
rescaled for the 97.6 kg body, lateral weight transfer slowed, balance measured against the
sole-footprint hull, weak-leg handling by torque feasibility instead of a rule.

## Media

`evidence/sarx_1_4/videos/` (each with `.tsv`, `.summary.json` including seed, state digest,
scenario digest and source SHA, `.scenario.json`; `SHA256SUMS`). All six were inspected as
contact sheets of 8 frames each plus single frames around the events. Max is the visual authority.

| file | content | notes from inspection |
| --- | --- | --- |
| `video1_layers_animation_damage.mp4` | split external / cutaway; walk, partial thigh cut, forearm severed, stop | layers visible in cutaway; forearm drops and stays down |
| `video2_graded_same_command.mp4` | one walk command, knee crushed 150 + 150 + 150 + 200 J | capacity 84% -> 67% -> 41% -> 5%; stride shortens, finally stops on one leg; one 154 ms physics spike at frame 284 |
| `video3_walk_injury_adapted_gait.mp4` | intact walk, 700 J knee injury, adapted gait, stop | stride x0.45 with a stiff knee |
| `video4_loss_of_support_fall.mp4` | stance leg severed, fall | body collapses and settles; soft (no bone joints) |
| `video5_reach_progressive.mp4` | loaded reach repeated under progressive shoulder injury; other arm; other arm severed; failure | crush debris on the floor |
| `video6_second_character.mp4` | brawler: walk, 350 J at t = 3.0, replans, collapses | shows the counter-example above; the fallen body looks rubbery |

## Cost (unified runtime, 2.5 cm; `evidence/sarx_1_4/bench/unified_*.tsv`)

| scene (Quaternius, 5418 voxels) | control ms median / p95 | body step ms median / p95 | dynamic voxels |
| --- | --- | --- | --- |
| intact walk | 0.043 / 0.059 | 0.948 / 1.064 | 0 |
| damaged walk (400 J knee) | 0.079 / 0.143 | 8.277 / 10.925 | 295 |
| fully dynamic fall | 0.001 / 0.001 | 40.943 / 55.119 | 5418 |
| settled, severed forearm asleep | 0.062 / 0.087 | 2.622 / 3.047 | 36 |

| entities (intact walk) | frame ms median / p95 | per entity |
| --- | --- | --- |
| 1 | 1.631 / 1.927 | 1.631 |
| 10 | 10.753 / 11.681 | 1.075 |
| 50 | 56.374 / 78.469 | 1.127 |

Brawler (5628 voxels): intact 0.994 / 1.246, damaged 1.837 / 2.207, fall 31.874 / 41.512,
settled 1.792 / 2.353; 1 / 10 / 50 entities 1.598, 12.682, 63.757 ms median.

## CI

`.github/workflows/ci.yml` runs configure/build/ctest on ubuntu-latest and windows-latest for
`claude/**` (the matrix no longer cancels one system when the other fails). Windows cannot be
run locally; what CI showed:

* commits up to `0c6e63b`: MSVC compile error in the recorder tool (`popen`/`pclose`), fixed in `3bb5d86`;
* `dd871c5` on Windows: 29 of 34 passed. The three open gates failed with the same messages as on
  Linux, and the import digests and S4 numbers matched Linux. Two further tests crashed only on
  Windows (`sarx_rig_binding_tests`, `sarx_capability_tests`). Both were memory errors **in the
  test code** (indexing with the unused-weight-slot sentinel; a pointer into a temporary
  snapshot), reproduced locally with AddressSanitizer / UBSan / libstdc++ assertions and fixed.
  The library tests and S4 groups A, C, D, H are clean under those sanitizers.
* `60b5d99` on Windows: 30 of 34; `sarx_capability_tests` still aborted because the scenario
  loader treated `D:/...` as a relative path (library defect, fixed in `1b21216`);
* **`1b21216`: ubuntu-latest 31 of 34, windows-latest 31 of 34.** On both systems the only
  failures are the three open gates, with identical messages and numbers.

CI stays red on both systems for as long as the three open gates stay registered as tests.

## Rerun

```bash
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
ctest --test-dir build --output-on-failure
cmake -S . -B build-lib -DSARX_BUILD_TOOLS=OFF && cmake --build build-lib -j && ctest --test-dir build-lib
cmake -S examples/minimal_consumer -B build-consumer && cmake --build build-consumer
./build/sarx_adaptive_tests B          # one S4 group
./build/sarx_unified run scenarios/video3_walk_injury_adapted_gait.json --out out --video --view external
./build/sarx_unified bench assets/anatomy/quaternius_humanoid.json
```

## Open issues

1. S2-B skin error (hands, pelvis, coverage) and the 5 cm rejection on Quaternius.
2. S4-B 500 J: the unadapted gait is faster (and sloppier) than the adapted one.
3. Second rig: marginal intact balance, phase-sensitive adaptation.
4. Bone ball joints disabled for rig-bound bodies; root cause of the energy gain not isolated.
5. No get-up / recovery behaviour after a fall; ankles passive on Quaternius.
6. Fully dynamic bodies cost 30-55 ms per frame; occasional spikes above 100 ms in damaged gait.
7. E1-A remains BLOCKED_ON_AUTHORED_ELBOW_MOTION.
