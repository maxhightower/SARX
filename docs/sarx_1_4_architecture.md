# SARX-1..4 architecture

One C++20 library (`sarx`), one closed loop:

```
intent ──► AdaptiveController ──► MotorSkeleton (torque-limited DOFs)
              ▲   plan / replan        │ joint transforms (pose target)
              │                        ▼
   CapabilityModel ◄── AnatomicalRuntime (voxel body: tissue, bone, bonds, islands)
     (actuators, chains,     ▲ damage commands (blade, cut disc, bullet, crush, strain)
      actions; fail closed)  │ contact / topology / integrity read back
```

| layer | header | role |
| --- | --- | --- |
| rig import | `rig_asset.hpp` | glTF skinned mesh + clips (`load_schema_rig`), procedural second rig exporter |
| binding | `rig_binding.hpp` | schema-driven voxelisation, tissue layers, weight transfer, regions, chains (`bind_rig_anatomy`) |
| body | `anatomy.hpp` | V0.5 voxel lattice solver (unchanged contract; hooks for the runtime) |
| runtime | `anatomical_runtime.hpp` | authoritative state: transactional damage, islands with stable ids, events, regions, rig authority, digests, snapshot JSON |
| backend contract | `runtime_backend.hpp` | `RuntimeBackend` with two implementations: `AnatomyRuntimeBackend` and `LegacyRuntimeBackend` (the XPBD `CharacterRuntime`, kept as the reference backend) |
| capability | `capability.hpp` | continuous per-actuator capacity from the damaged body; chains; actions |
| motors | `motor.hpp` | per-DOF second-order dynamics with directional torque budgets, load feed-forward, contact-solved root, IK |
| control | `adaptive_controller.hpp` | intents, gait / reach planning by static torque feasibility, balance, fall |
| scenarios | `scenario.hpp` | deterministic timeline runner used by tests, benchmark and recorder |

## ADR-1: one authoritative runtime, legacy solver kept behind a thin contract

*Context.* The input branches carried two bodies: the XPBD particle `Body`/`CharacterRuntime`
(M1/M2, Townward consumer) and the V0.5 voxel `AnatomyBody`. Motion-viability code read region
tables that could be absent, which made "no data" look like "capable".

*Decision.* `AnatomicalRuntime` is the single authoritative state for anatomical characters. The
legacy runtime is not deleted or rewritten: it stays as `LegacyRuntimeBackend` behind the same
`RuntimeBackend` contract (step, apply damage, summary, anatomy availability) so the M1/M2 gates
and the Townward-facing calls keep running unchanged. Missing or unknown regions are `Unknown`
and fail closed everywhere (`motion_viability`, `CapabilitySnapshot::torque_limit`).

*Consequences.* Damage is transactional (one command -> one contiguous event id range, state
revision, island update); islands have persistent ids and never re-attach; rig authority can only
be revoked; replay of the command log reproduces the state digest; pose targets are interpolated
with quaternions between steps so detached tissue inherits a continuous velocity.

## Capability model

For every DOF direction, `capacity = min(f_loadpath, f_origin, f_insertion) * f_joint`:

* the actuator's muscle/tendon voxels are sliced along the path origin -> pivot -> insertion;
  `f_loadpath` is the smallest hit-point-weighted fraction of bonds still connecting consecutive
  slices through tissue that is itself still connected to both ends (a bottleneck, not a volume);
* `f_origin` / `f_insertion` are the surviving attachment bonds to the proximal and distal bone;
* `f_joint` is the bone continuity of the lever (0 when the distal segment is not attached).

Available torque = authored nominal torque x capacity. Chains aggregate their actuators
(`motor_capacity`), the bone load path (`support_capacity`), and the attached fraction of the
contact regions. Stated abstractions, visible per actuator in the snapshot:

* `shared_cuff`: where one antagonist side cannot be separated at this resolution the unsplit
  tissue cuff is used for both directions;
* `soft_anchor`: an attachment that ends in soft tissue instead of bone;
* an actuator the model cannot evaluate is `Unknown` with zero torque. At 2.5 cm the Quaternius
  ankles are in this state (no tendon voxels reach the foot); the controller treats such a joint
  as passive and ground-conforming under load, never as a motor.

## Motors and controller

Each DOF integrates `I q'' = tau_motor + tau_load - c q'` at 240 Hz; `tau_motor` is a PD term plus
load feed-forward, clamped to the directional budget. The root is solved from the planted
contacts and the *realised* joint angles, so a joint that cannot hold its load visibly yields.
Ground reaction: vertical force by weight share with the line of action through the centre of
mass, friction cone 0.6.

The controller never plays stiff overlays. It plans with static feasibility: a stride / knee
reserve pair is accepted when every DOF's holding torque stays within `budget / margin`
(commit margin 1.15, abort margin 1.0 = hysteresis). On every capability change it replans,
retargets a step in flight, shortens stance on the weak leg, crouches less, switches arms, or
stops. Balance is the signed distance of the centre of mass to the convex hull of the planted
sole footprints; below -0.05 m for 0.2 s, or a root below 78% of standing height, is a fall:
motors are relaxed and the rig is released to the dynamic solver. There is no get-up behaviour.

## Known solver limits (found during SARX-4, see the acceptance report)

* **Bone ball joints are off for rig-bound bodies** (`AnatomyStepConfig::bone_joints`, set by the
  `BoundAnatomy` constructor of `AnatomicalRuntime`). With them on, a body released in a walking
  pose gained energy (fragments metres away within 2 s). Calibrating the joint anchor to the
  activation pose reduced but did not remove it; the root cause is not isolated. Articulations
  are carried by ligament bonds and surrounding tissue, so a fallen body is softer than a
  jointed skeleton would be. The legacy V0.5 path keeps the joints.
* Bone is bound rigidly to one joint; animated bone fragments expose rig-following frames to the
  solver; a fragment's rotation estimate starts from its own voxel frame.
* Tear strain between two rig-driven voxels is measured against the animated spacing, so
  skinning stretch around a bent joint is not counted as mechanical strain.
* A fully dynamic body costs 30-55 ms per frame at 5.4k voxels on the test machine (table in the
  acceptance report); intact animated bodies cost about 1 ms.
* A planted foot of a leg that is giving way can drift from its planted point (up to 0.16 m
  measured) because the root is solved kinematically from the contacts.
