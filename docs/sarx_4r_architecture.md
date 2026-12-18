# SARX-4R closeout — architecture of the unified runtime

This document covers the state of the runtime after the closeout phases R1–R7. It **amends**
`docs/sarx_1_4_architecture.md`; that document is kept unchanged as the record of SARX-1..4.
Statements there that no longer hold are listed under "Superseded" below.

Acceptance evidence for every claim here is in `docs/sarx_4r_acceptance.md`.

## One body, one runtime

**Data flow, top to bottom:**
1. `Scenario`: timeline events (intents, damage, knock-downs); predictive rollouts (R5).
2. `AdaptiveController`: capability-planned gait, reach, balance, fall, **recovery** (R6).
3. `MotorSkeleton`: torque-limited PD per DOF, root solved from planted contacts.
4. `AnatomicalRuntime`: islands, regions, damage commands, events, revision counter.
5. `AnatomyBody`: the single canonical voxel body.
   * hybrid residency: rig-driven, simulated or asleep;
   * articulated passive solver (R1);
   * rig release, and re-acquisition (R6).

`CapabilityModel` reads the body (tissue, bonds, attachment to the rig island) and feeds both
the controller and the motors. Unknown anatomy grants zero torque (fail closed).

There is still exactly one authoritative anatomical body per entity. The legacy XPBD backend
and its tests are untouched.

## ADR-2 (R1): articulated passive solver for rig-bound bodies

**Context:** bone ball joints were disabled for rig-bound bodies because a released walking
body gained energy (×164, 140 islands).

**Decision:** joints are on. The released skeleton is solved as rigid segments joined at pivots:
* each segment is the bone fragment plus its skin-weighted followers, with segment mass and inertia;
* joint rest gaps are pose-aware;
* hinge and ball limits are true limits;
* capsular joints are used where no bony contact exists;
* contact against the ground is rigid, with friction, bounded depenetration of the handed-over penetration, and strain and joint damping.

**Root causes:** eight separate causes were isolated by experiment; see acceptance R1-A.

**Consequences:**
* A released body falls with an energy ratio ≤ 1.0 and no ejected pieces.
* Self-contact inside one island is not modelled.
* A fully simulated body costs about 90–115 ms per step (R7 p50).

## ADR-3 (R4/R5): balance is honest; adaptation is evaluated, not only estimated

**Decision 1:** weight transfer never parks the root behind the stance heel. The bound comes
from rig geometry (sole extent, root-over-contact offset).

**Consequence 1:** a gait that only survived with its COM outside the support no longer survives.
The reactive planner's static estimates are not enough for an injured leg under load.

**Decision 2:** after a damage replan, the `Scenario` (owner of the simulation) evaluates a fixed
candidate family by **3 s rollouts on full state copies**. A copy knows only the past timeline.
The candidate is chosen by: no fall, then planted-foot drift within half a sole, then distance minus drift.
The copy API is `Scenario::rollout_copy`, and copies continue bit-identically.

**Consequences:**
* Each decision costs 3–10 s of wall time. This is a research evaluator, not a real-time controller.
* When every candidate falls (injury on a loaded leg), there is no in-step action yet.

## ADR-4 (R6): **whole-rig passive release is temporary; detached-branch loss is irrevocable**

This replaces the SARX-4 statement "the rig is released to the dynamic solver; there is no get-up behaviour".

* `release_rig()` records which voxels held rig authority and which were simulated.
* `reacquire_rig()` restores authority, but **only** to those voxels that are still in the largest root-bone component.
  * A branch that detached, before or during the fall, never regains authority; component rebuilding revokes it again.
  * Voxels that were simulated at release (wounds) stay simulated.
  * Every re-driven voxel blends from its physical position into the skinned pose (0.35 s), so there is no snap.
* Capability for the decision is *prospective*: the blanket "released = passive" rule is skipped, and every anatomical rule still applies, including fail-closed Unknown.
* Recovery is decided once the body has settled:
  * It requires two weight-bearing legs and a flat-footed squat within the commit margin.
  * It may favour the stronger leg.
  * Otherwise the body stays down, with a reason.
* The get-up itself is a kinematic gather (joint-local blend about pivots, pelvis upright along the shortest arc, held on the ground) and a rise (feet fixed).
  * This is the same fidelity as the gait: no dynamic push-off, and arms are not used for support.

**Detached islands never receive skeletal motors.** This holds in every path: walking, falling and recovery.

## ADR-5 (R7): cost structure and the sleep fast path

* **Sleeping:** when every live voxel sleeps, `AnatomyBody::step` returns at once, and the runtime skips its island refresh.
  * Waking happens only through residency changes: `activate_sphere` (damage, impulses) or `reacquire_rig`.
  * Covered by tests: sleeping leaves the state digest unchanged, and damage or an impulse wakes the body.
* **Animated (intact) bodies:**
  * the kinematic drive and the rig targets run on the shared worker pool (disjoint writes, deterministic);
  * corners are formed from three scaled frame columns;
  * animated bone fragments skip the ground scan;
  * an all-kinematic body skips the active-bond rebuild;
  * island kinematics are computed in one fused pass.
* **Fully dynamic bodies** are dominated by `move_cluster` inside the rigid joint loop, which moves every follower voxel at every joint iteration.
  * Restructuring that (frames only during iteration, one write-back) is the next optimisation. It is **not** done in this closeout.
* Damage aimed at a passive body uses each joint's measured bone frame (it lies where it fell). Before R7 it used the pose from the moment of release, so it could miss.

## Superseded statements in `sarx_1_4_architecture.md`

* "There is no get-up behaviour" → ADR-4.
* "Bone ball joints are off for rig-bound bodies" → ADR-2.
* "A fully dynamic body costs 30-55 ms per frame" → R7 measured 90–114 ms per actor-step (p50, core timing, 1–50 actors) on this container with joints on. That is costlier, because articulated passive solving now runs; see `evidence/sarx_4r/r7/`.

## Open limits (carried into the final report)

* E1-A remains `BLOCKED_ON_AUTHORED_ELBOW_MOTION`.
* Quaternius ankles at 2.5 cm have no contractile tissue across the joint (R3-D FAIL; Unknown, zero torque).
* S2-B: 12 exceedances on the Quaternius hands (sub-voxel fingers); registered failure kept.
* S4-G: intact brawler walk planted-foot slip is 0.032 m against the 0.03 m bound; registered failure kept.
* Get-up is kinematic; arms are not used; no one-legged get-up.
* Fully dynamic frames are about 100 ms, far from the 8 ms stretch target.
