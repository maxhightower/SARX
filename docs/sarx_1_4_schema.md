# SARX-1..4 data formats

Two JSON documents drive the unified runtime. Both are parsed by `sarx/json.hpp`
(strict: unknown value types, missing required keys and out-of-range numbers are
reported with the key path).

## 1. Anatomy schema (`sarx.anatomy`, version 1)

Files: `assets/anatomy/quaternius_humanoid.json`, `assets/anatomy/sarx_brawler.json`.
Loader: `load_anatomy_schema(path)` / `parse_anatomy_schema(json, base_dir)`.
Nothing in the binder, capability model or controller refers to a joint, region
or chain by a fixture name; everything below is data.

| key | meaning |
| --- | --- |
| `schema`, `version` | must be `"sarx.anatomy"` and `1`; other versions are rejected with the supported list |
| `name` | label used in logs and digests |
| `asset_root` | directory (relative to the schema file) that `rig.character` / `rig.animations` resolve against |
| `rig` | `{kind: "gltf", character, animations?, unit_scale}`; `character` is a `.glb`/`.gltf` skinned mesh |
| `forward`, `root_joint` | character forward axis in rest space; joint whose bone confers rig authority |
| `voxel_size` | lattice spacing in metres (default 0.025; 0.02 / 0.03 / 0.05 are exercised by S2-E) |
| `allow_open_mesh` | accept a non-watertight skin (winding-number occupancy); open edges are reported |
| `tissue` | `skin_thickness`, `fat_thickness` (> 0), `marrow_fraction`, `tendon_half_length` |
| `regions[]` | `{name, joints[], bone_fraction}`: joints whose tissue forms the region; `bone_fraction` is the bone radius as a fraction of the limb radius |
| `bone_shells[]` | `{joint, center, radii, thickness}` ellipsoidal bone shells (skull, rib cage) |
| `organs[]` | `{tissue, joint, center, radii}` ellipsoids of organ tissue |
| `articulations[]` | `{name, joint, dofs[]}`; each DOF is `{name, axis, limits_deg:[lo,hi], torque:[positive,negative]}` with `axis` in rest-world space (axes of one articulation must be orthogonal) and `torque` the intact directional budget in N m |
| `chains[]` | `{name, type: "leg"|"arm", side, articulations[], effector_joint, contact_regions[]}` |
| `neutral_pose_deg` | DOF name -> neutral angle (e.g. arms lowered from a T-pose) |
| `clips` | names of the authored clips used by the S2-B animation checks (`walk`, `idle`, `upper`) |

Validation errors are actionable, for example: unknown joint name (with the list of
rig joints), a contact region that owns no voxels at the chosen resolution, a
non-orthogonal DOF axis pair, `fat_thickness <= 0`, an unsupported version.

## 2. Scenario (`sarx_unified run`, `Scenario::load`)

Files: `scenarios/*.json`.

```json
{
  "name": "s4b_q_knee_e500",
  "schema": "../assets/anatomy/quaternius_humanoid.json",
  "duration": 7.0, "fps": 60, "seed": 0,
  "voxel_size": 0.025,
  "controller": {"adapt": true, "step_length": 0.36},
  "events": [
    {"t": 0.3, "label": "walk",  "intent": {"kind": "walk", "speed": 1, "turn_rate": 0}},
    {"t": 3.5, "label": "crush", "damage": {"type": "crush", "articulation": "left_knee",
       "along": -0.5, "offset": [0, 0, 0.05], "radius": 0.07, "energy": 500}}
  ]
}
```

* `schema` is relative to the scenario file. `seed` is recorded for provenance only: the
  runtime has no random source (the summary says so in `seed_note`).
* `controller.adapt = false` is the ablation: the same motors and budgets, no replanning.
* Intents: `{"kind":"stand"}`, `{"kind":"walk","speed","turn_rate"}` (rad/s),
  `{"kind":"reach","target":[x,y,z],"arm":"<chain>","payload":kg}` with the target relative
  to the root at the time of the event.
* Damage is body-relative and resolved against the *current* pose when it fires:
  `articulation` names the anchor, `along` moves along the limb segment (negative = proximal
  segment, fraction of its length), `offset` is in the limb's rest frame.
  * `crush`: `radius`, `energy` (J, shared over the bonds in the sphere), optional `impulse`, `core_fraction`
  * `cut`: a blade stroke: `edge`, `travel`, `length`, `start`, `depth` (negative = stops short of the axis)
  * `sever`: a full cut disc of `radius` across the limb
  * `bullet`: `direction`, optional `standoff`, `speed`, `mass`, `radius`
* Outputs (`--out DIR`): `<name>.tsv` (one row per frame: mode, stance/swing, root, COM,
  balance margin, speed, stride scale, per-chain support/motor capacity, per-DOF angle, target,
  torque, load, available torque in both directions, events, wall-clock ms),
  `<name>.summary.json` (final state, digests, capability snapshot, controller events, damage
  results, timing, source SHA, scenario digest), `<name>.scenario.json` (the input),
  and with `--video` `<name>.mp4` (`--view external|cutaway|split`).

## 3. Capability snapshot (`CapabilitySnapshot::to_json`)

`actuators[]` (`name`, `status`, `direction`, `nominal_torque`, `available_torque`, `capacity`,
`f_loadpath`, `f_origin`, `f_insertion`, `f_joint`, `f_integrity`, `shared_cuff`, `soft_anchor`,
`rest_voxels`, `connected_voxels`, `reason`), `joints[]` (bone continuity, distal attachment,
per-DOF stiffness), `chains[]` (`status`, `effector_fraction`, `support_capacity`,
`motor_capacity`, `reach`, `reason`), `regions[]` (`intact_fraction`, `attached_fraction`,
`bond_condition`), `actions[]` (`action`, `status`, `bound`, `reason`).
Status thresholds: Viable >= 0.90, Degraded, Invalid < 0.05; `Unknown` means the model could
not evaluate the actuator and grants zero torque.
