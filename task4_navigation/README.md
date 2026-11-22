# Task 4 — GNSS-independent navigation

Error-budget and sensitivity scripts plus the design notes for Task 4.
The estimator pseudocode is in `design_notes/round4_estimator_pseudocode.md`; the
loop and integrity-ladder flowchart is `../figures/t4_estimator_flow.png`.

## Scripts (`calcs/`)

Plain Python (stdlib + scipy); each prints its numbers to stdout.

| Script | What it computes |
| --- | --- |
| `calcs.py` | mission timing and first-pass drift budget |
| `calcs2.py` | magnetometer heading error and sensor-level budgets |
| `calcs_round1.py` | waypoint error model `e = RSS(sfix, s·L, L·sin dψ, r·L, m)` |
| `calcs_round2.py` | corridor map storage and flight-controller integration |
| `calcs_round3.py`, `calcs_round3_rev2.py` | integrity thresholds (χ²) and endurance check |
| `calcs_round4.py` | IMU noise (Epson M-G370PDS0) converted to SI for the estimator |
| `calcs_round5.py` | test-plan statistics (attitude coupling, binomial pass criteria) |
| `calcs_round6_sensitivity.py` | **reproduces the modelled 33–58 m at the 10 km waypoint** and the per-input margins |
| `calcs_dl.py` | compute estimate for the map-fix network |

```bash
cd calcs
python calcs_round6_sensitivity.py
```

## Design notes (`design_notes/`)

| File | Topic |
| --- | --- |
| `sensor_plan.md` | sensor selection for a ≤5 kg multirotor |
| `round1_architecture.md` | architecture decisions |
| `round2_fc_integration.md` | how the estimate reaches and is used by the flight controller |
| `round3_integrity.md` | detecting unreliable navigation and the UAV's response |
| `round4_estimator_pseudocode.md` | navigation estimator pseudocode |
| `round5_test_plan.md` | safe test plan |
| `dl_design.md` | deep-learning map-fix network |
