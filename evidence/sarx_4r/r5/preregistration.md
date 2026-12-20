# R5 predictive adaptation: design frozen before held-out evaluation

Frozen at 2026-12-18T17:37Z at commit 59006f2 (code); the file itself was committed first in 31f02a6.

Development set used to design the scoring: **S4-B only** (Quaternius, 500 J and 700 J at 3.5 s).
Three dev iterations were run and all are recorded here:

| iteration | horizon | score | S4-B result |
|---|---|---|---|
| 1 | 1.6 s | distance | e500 adaptive picks "unadapted", falls at 6.1 s (outside horizon) |
| 2 | 3.0 s | distance − slip growth | e700 picks a gait whose trailing foot lifts 0.23 m (drift 0.255 > 0.25 bound) |
| 3 | 3.0 s | as 2, plus drift > ½ shortest sole length ranks as support loss | all 27 checks pass |

Frozen design (iteration 3):
* Trigger: a damage replan while walking (`ControllerConfig::predictive`, adaptive controller only; the ablation never predicts).
* Candidates, fixed family around the reactive plan for the most impaired leg:
  - the reactive plan
  - every listed stride scale at the reactive knee reserve
  - every knee reserve {1, 0.5, 0} at the reactive stride
  - the unadapted gait (1, 1)
  - stop
  - de-duplicated, up to 10 in total
* Rollout: a full copy of the body, the controller and the past timeline only; no future events. Simulated for 3.0 s with the same physics.
* Score (lexicographic, larger is better):
  1. no fall
  2. planted-foot drift ≤ ½ the shortest sole length
  3. distance covered minus growth of the foot drift
* Ties keep the earlier candidate; the reactive plan comes first.

Held-out evaluation, run once after this file was written:
* S4-G (brawler) as registered.
* The R4 predeclared 42-run timing protocol (`evidence/sarx_4r/r4/protocol.md`), with the same script.
* S4-A..H full suite for regressions.
No parameter above changes after these runs. If held-out results are poor, they are reported as they are.
