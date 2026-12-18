# R4 predeclared trial protocol (written before any trial was run)

Rig: brawler (`assets/anatomy/sarx_brawler.json`). Base scenario: `scenarios/s4g_b_knee_e350.json`;
only the damage energy and time change.

| factor | levels |
|---|---|
| crush energy on knee_L | 250 J, 350 J, 500 J |
| injury time | 2.50, 2.75, 3.00, 3.25, 3.50, 3.75, 4.00 s |
| controller | adaptive, ablation (`adapt: false`) |

That makes 3 × 7 × 2 = 42 runs, each run once, deterministic (seed 0).

Outcomes per (energy, time) pair, all fixed in advance:
1. The adaptive controller does not fall (S4-G partial-impairment criterion).
2. Adaptive distance ≥ ablation distance (S4-B / S4-G criterion).
3. Minimum balance margin before the injury ≥ −0.05 m (S4-G intact criterion, applied to the pre-injury segment).

The trials are reported in aggregate as counts over all 21 pairs. No trial is dropped or re-run with other parameters,
and no controller parameter is chosen from these results.
