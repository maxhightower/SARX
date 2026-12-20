# SARX-4R certification videos (R8)

All seven are **PENDING_USER_REVIEW**. None has been accepted by the user.

* Rendered from source `2e29d52` (the final code commit of the closeout) by `tools/sweeps/r8_videos.py`.
* Every clip is an ordinary `sarx_unified run` of a scenario file:
  * scenarios from `scenarios/` are used as they are;
  * scenarios derived from them are in `specs/`, and each one's `purpose` states what was changed.
* `clips/` keeps each clip's run summary (`.log`, `.summary.json`), scenario (`.scenario.json`) and per-frame record (`.tsv.gz`).
  * The individual clip MP4s are not committed. Re-running the script recreates them.
* Only the title cards are added in post. Every other pixel comes from the renderer.
* The "physics" figure in each frame's overlay is the measured step time of that frame.
  * Videos 1–6 were rendered while other jobs ran, so those figures are loaded numbers.
  * Video 7 was rendered with nothing else running.

| file | content | what it shows |
|---|---|---|
| `sarx4r_v1_stable_articulated_fall.mp4` | `s4c_q_sever_stance`; `video6` brawler with the pre-4R controller pinned (as in `sarx_articulation_tests`) | articulated falls without explosion or tearing (R1) |
| `sarx4r_v2_layered_anatomy_two_rigs.mp4` | `video1` events on Quaternius and brawler at 2.5 cm and 5 cm, split external / cutaway | layered anatomy at both resolutions (R2/R3). **Quaternius at 5 cm cannot stand.** Only 6 of 42 actuators are modelled (R3), and the controller drops the body on the first frame. In this render (made before the fix) the capability panel still shows the legs as viable. That mismatch was fixed after R8 (acceptance record, correction log 19); see `sarx4r_v2b_quaternius_5cm_after_fix.mp4`. The brawler at 5 cm walks. |
| `sarx4r_v3_brawler_gait_counterexample.mp4` | `s4g_b_walk_turn_stop`; R4 protocol trial 350 J at 3.0 s, adaptive vs ablation | intact brawler gait (margin PASS, slip FAIL), and the counter-example: adaptive stops at 1.16 m without falling; ablation reaches 1.55 m and falls |
| `sarx4r_v4_adaptive_vs_ablation.mp4` | `s4b_q_knee_e500/e700` and their ablations side by side | S4-B: adaptive 2.87 / 2.55 m walking; ablations collapse at 1.82 / 1.66 m |
| `sarx4r_v5_heldout_partial_injuries.mp4` | `s4g_b_knee_e250/e350` with ablations; `s4d_q_reach_partial_e200/e320` | held-out partial injuries: brawler adaptive 2.74 / 2.31 m walking vs ablations down at 1.58 / 1.55 m; reaches completed with an impaired shoulder |
| `sarx4r_v6_fall_and_getup.mp4` | seven `r6_*` scenarios | get-up prone and supine on both rigs, injured, forearm lost; severed leg stays down with its reason (R6) |
| `sarx4r_v7_performance.mp4` | `r6_q_staydown_severed` plus the R7 benchmark table | per-frame cost: animated walk, then dynamic fall, then asleep (fast path); benchmark p50/p95/p99/max (R7) |

Note: after videos 1–6 were rendered, the title-card line spacing was reduced (8 → 6 px) so that the video-7 table fits. The script in the repository has the reduced spacing.
