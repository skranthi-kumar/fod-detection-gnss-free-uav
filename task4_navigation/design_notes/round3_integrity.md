# Round 3: Detecting Unreliable Navigation and What the UAV Does (Task 4, part 3)

Prepared 2026-11-21. This is analysis to support the candidate's decisions, not submission text.

> **Revision 2 note:** these sections are superseded by `round3_rev2_and_industry.md` Part A:
> - §0 energy and §5 (budget must use *cruise* endurance; the energy note is reversed);
> - §1.2 UNRELIABLE row (a T15 hypothesis open is now an entry condition);
> - §2 (new T15; T7 Lua method);
> - §3 (T15 column);
> - §4 (new HYPOTHESIS_ARBITRATION state);
> - §7(b) (the true fix is rejected about 60 % of the time under the old rule).
>
> Source set 2 is kept after a source check of ArduPilot's EKF failsafe (Part A2).

**Tags:**
- **[S:x]** sourced (§10)
- **[P]** physics/math (`calcs/calcs_round3.py`)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED
- **"Start value"** = a threshold that must be tuned in round 5 testing; the reasoning is given.

**Terms used throughout:**
- **NIS** (normalised innovation squared): d² = νᵀS⁻¹ν, where ν is the difference between a measurement and its prediction, and S is the predicted covariance of that difference. If the model is right, d² follows a χ² distribution with as many degrees of freedom as the measurement has components.
- **NEES**: the same idea applied to the estimation error. It can only be computed when the truth is known, so in flight we use windowed NIS as the proxy.
- **Protection level (PL)**: a radius the system claims contains the true position with a stated probability.
- **RAIM** (receiver autonomous integrity monitoring): GNSS's method of checking itself using redundant satellites. We don't have an equivalent.

---

## 0. Two facts that constrain this round

1. **Time reserve is tiny.**
   - Nominal mission time: 20 km at 19 m/s cruise, plus climb at 4 m/s and descent at 3 m/s = **1 228 s** [P].
   - With a **25-min** battery and a 10 % landing reserve, the contingency budget is **122 s**. With **30 min**, it is **392 s** [P].
   - Endurance is NV and the most important airframe number for this round. Every manoeuvre in the ladder must be time-boxed against it (§5).
2. **The FC-side watchdog is feasible in Lua.** ArduPilot scripting has [S:L1]:
   - `mavlink:register_rx_msgid` and `mavlink:receive_chan`, which return the raw bytes, channel and receive timestamp, so the FC can see the companion's `ODOMETRY` and `HEARTBEAT` directly;
   - `ahrs:set_posvelyaw_source_set`, `vehicle:set_mode`, `param:set`, `millis`;
   - `vehicle:has_ekf_failsafed`, `visual_odom:healthy`, `visual_odom:quality`;
   - `ahrs:get_variances`, which returns the **square roots of EKF innovation test ratios** [S:L2]. The mapping of its five Lua return values is NV.
   - Caveat: `visual_odom:healthy` keeps reading true while samples are quality-rejected (round 2 finding [S:B2]). So the watchdog must use receive timestamps and content checks, not `healthy()`.

---

## 1. Integrity levels

### 1.1 Protection level

**PL₉₅ = 2.45 · σ_h,adj + Δr · L_fix** [P]

| Term | Meaning |
|---|---|
| 2.45 | Radius that contains 95 % of a circular 2-D Gaussian: r = σ·√(−2 ln 0.05) [P] |
| σ_h,adj | σ_h · max(1, √(NIS̄/3)). The companion's horizontal σ, inflated when the windowed mean NIS (NIS̄) says the filter is overconfident (expected value 3 for 3-dof fixes) [P] |
| Δr · L_fix | Allowance for VIO drift worse than modelled: Δr = 1 % (the gap between the assumed 2 % and the tolerable 3 %, round 1 §3.2) × distance since the last accepted fix [E] |

The residual map offset (6–15 m) is already inside σ_h, because m̂ is a filter state.

**What it can and cannot guarantee:**
- It is a **model-consistency bound**, not an aviation-grade integrity guarantee.
- It assumes Gaussian errors, correct models, and fixes that are independent of VIO.
- Unlike GNSS RAIM, there is **no redundant absolute source** to exclude a faulty measurement with a known missed-detection probability.
- It **cannot** bound "both agree but both wrong" (failure mode 2), because both map and VIO would share the bias. That case is handled by design and accepted as residual risk (§3).

### 1.2 Levels

**Derivation of the σ_h thresholds [P]:**

| σ_h | PL₉₅ | 3σ search window radius | Meaning |
|---|---|---|---|
| 40 m | 98 m | 120 m | Requirement 100 m: last level where PL₉₅ ≤ 100 m |
| 60 m | 147 m | 180 m | Window ≈ one 346 m footprint; also where ArduPilot's 100 m clamp starts to matter (1.5·σ_h = 90 m) |
| 120 m | 294 m | 360 m | Window > one footprint, so local matching is no longer meaningful and retrieval is needed. PL₉₅ is also well above the 200 m home requirement |

| Level | Entry (any one) | Exit (hysteresis) | PL₉₅ | FC source set | `quality` | `VISO_VEL_M_NSE` |
|---|---|---|---|---|---|---|
| **NOMINAL** | σ_h,adj ≤ 40 m, no unresolved test failure, distance since last fix ≤ L₄₀ | — | ≤100 m | 1 (ExtNav pos/vel/yaw) | 100·(1 − σ_h/100), so 60–100 | 0.25 m/s |
| **DEGRADED** | 40 < σ_h,adj ≤ 60 m; **or** a soft test failure (T5, T6, T10, T12, matcher rate <0.1 Hz); **or** distance since fix > L₄₀ | → NOMINAL when σ_h,adj ≤ **35 m** after ≥2 consecutive accepted fixes and NIS̄ inside its band (5 m hysteresis [E]) | 100–150 m | 1 | 40–60 | 0.25 |
| **UNRELIABLE** | 60 < σ_h,adj ≤ 120 m; **or** a hard test failure (T4 cap exceeded, T8 divergence, two fixes rejected at d² > 16.27, competing hypotheses in the hypothesis manager); **or** VIO invalid (water, featureless, camera swap) | → DEGRADED when σ_h,adj ≤ **50 m** and hypotheses resolved | 150–300 m | **2** (ExtNav vel/yaw only; fixes via `MAV_CMD_EXTERNAL_POSITION_ESTIMATE`) | ≥1 (velocity still fused) | **0.5** (VIO valid) or **1.0** (IMU + drag only) |
| **LOST** | σ_h,adj > 120 m; **or** the particle filter (PF) has no dominant mode (weight <0.9) after the re-acquisition time box; **or** both cameras failed | Only via the re-acquisition state with a PF dominant mode >0.9 + ≥3 diverse fixes | >300 m (claimed unknown) | 2 if velocity is valid, else 3 | ≥1 if velocity valid, else −1 + set 3 | 1.0 |
| **COMPANION DEAD** | FC watchdog: no valid `ODOMETRY` for >3 s, or frozen output (T7) | Companion recovers *and* re-initialises (manual or a long-timeout policy) | — | **3** (IMU + baro + compass) → `FS_EKF_ACTION` = 1, Land | — | — |

**Distance-since-fix thresholds** follow from σ(L) = √(20² + (kL)²), with **k = √(r² + sin²0.5° + s²)**: drift + heading (0.5°) + LRF scale (0.17 %). **At r = 2 %, k ≈ 2.19 %** (21.9 m/km) [P]. Leaving out the heading term would give 1.73 / 2.83 / 5.92 km instead:

| r | σ reaches 40 m after | σ reaches 60 m after | σ reaches 120 m after |
|---|---|---|---|
| 1 % | 2.6 km | 4.2 km | 8.8 km |
| 2 % | **1.6 km** | **2.6 km** | **5.4 km** |
| 3 % | 1.1 km | 1.8 km | 3.8 km |

We use the 2 % row, so L₄₀ = 1.6 km, L₆₀ = 2.6 km and L₁₂₀ = 5.4 km [P]. These timers are an *independent* check: they don't trust the filter's own σ.

---

## 2. Detection tests

| # | Test | Detects | Statistic | Threshold and derivation | Covers FM | False-alarm / missed-detection notes |
|---|---|---|---|---|---|---|
| **T1** | Fix NIS gate | Gross wrong fixes; overconfident fix covariance | d² for (x, y, ψ), **3 dof**; for **horizontal-only fixes** (no reliable yaw) use **2 dof** | 3 dof: reject if d² > **11.34** (χ²₃ at 99 %), hard reject if > **16.27** (99.9 %). 2 dof: **9.21 / 13.82** [P] | 1, 3 | False alarm 1 % per fix by construction (if calibrated). **Weak after gaps:** S grows, so the gate loosens (σ = 65 m → a 150 m wrong fix still passes). That is why T2–T4 exist |
| **T2** | Ambiguity ratio | Periodic aliasing | Score ratio ρ = s₂/s₁ between the best and second-best candidate locations that are >d_sep apart (d_sep = 0.5 × field width ≈ 30 m) | Accept as a *candidate* only if ρ ≤ **0.7** (start value [E]; same idea as a descriptor ratio test). Tune on season-held-out data so that ≤5 % of aliased pairs pass | 1 | Rejects genuinely ambiguous scenes, lowering availability over uniform crops. That is acceptable, because the timers and ladder handle missing fixes |
| **T3** | Spatial-diversity acceptance after a gap | Periodic aliasing that agrees with VIO | (i) ≥2 candidates separated along-track by ≥**D_div**; (ii) at least one on a "distinctive" tile (precomputed fixability class: village, junction, canal bend); (iii) their relative displacement agrees with VIO, d² ≤ 9.21 (χ²₂, 99 %) | D_div = **max(500 m, 3 × field period)** [E]. A periodic alias stays self-consistent only while the periodicity persists; requiring a texture-class change breaks it. Applies whenever σ_h > 40 m or after a reset | 1, 9 | Delays acceptance by about 30–60 s of flight (500 m–1 km at 18 m/s) [P]. Misses aliasing that spans *distinctive* tiles too (rare, accepted) |
| **T4** | Correction cap | Implausibly large single correction | ‖Δp‖ of the accepted correction | Reject if ‖Δp‖ > **min(3·σ_pred, 150 m)**. 150 m ≈ PL₉₅ after the worst *planned* outage (2 km water: σ ≈ 65 m → 2.45 × 65 = 159 m) [P]. Larger corrections are allowed only via PF re-acquisition (LOST path) | 1, 3 | Could block a *true* large correction after an unplanned long outage. That case is correctly routed to PF re-acquisition |
| **T5** | VIO–LRF–baro consistency and scale | Silent scale drift; LRF fault; terrain inconsistency (weak position check) | (a) **Scale:** s = v_VIO / (ω_flow · h_LRF) over a 10 s window. (b) **Height:** e = h_baro − h_DEM(x̂) − h_LRF | (a) |s − 1| > **3 %** for >10 s means DEGRADED (the budget tolerates r up to about 3 %). (b) \|e\| > 3σ, σ = 2.5 m bare ground / 10.3 m with canopy (DEM is a DSM) [P], so **8 m bare / 31 m canopy**, using the DEM land-cover class | 3, 7 | (b) is weak over flat terrain (TRN degrades there [S-summ:R76]). Mainly a fault detector |
| **T6** | LRF1 vs LRF2 | Rangefinder fault | Median over 2 s of \|h₁ − h₂\| | σ_diff = √(0.5² + 1²) = 1.1 m, so 3σ = 3.4 m [P]. Different spot sizes (2.6 m vs 0.18 m [P sensor-plan C12]) over canopy edges, so use **5 m** start value. Persisting >10 s means a fault, and T5(b) identifies the bad unit | 7 | Edges cause brief spikes; the median and persistence window suppress them |
| **T7** | Frozen or stale output | Companion crash or freeze | FC Lua: (a) age of the last `ODOMETRY` (`receive_chan` timestamp); (b) frozen content: ‖Δp_ODOM‖ over 1 s < 1 m while FC ‖v‖ > 5 m/s; (c) `time_usec` not advancing | (a) >**1 s** (30 missed samples) = warning; >**3 s** = COMPANION DEAD. (b) for >**2 s** = DEAD. (c) any non-monotonic step = DEAD. Frozen for 2 s at 18 m/s = 36 m [P], below the budget | 6 | Brief companion hiccups (<1 s) are tolerated. The companion also runs an internal hardware watchdog (Orin, NV) |
| **T8** | FC vs companion divergence | FC rejecting ExtNav (gate), clamp effects, interface bug | ‖p_FC − p_CC‖ after accounting for `reset_counter` | Expected small when the FC tracks at 30 Hz. Threshold **max(20 m, 0.5·σ_h)** for >2 s (start value [E]) | 5, 6 | Must ignore the ≈1 s transient after each reset |
| **T9** | GNSS spoof residual | GNSS reappearing (genuine or spoofed) | r = ‖p_GNSS − p̂‖ and its trend ṙ | Flag "inconsistent" if r > 3·√(σ_h² + σ_GNSS²) (σ_GNSS 5 m [E]). Flag "carry-off suspected" if ṙ > 0.5 m/s for 30 s [E]. **Never fused either way** | 8 | Informational only, so no false-alarm cost to navigation |
| **T10** | Windowed NIS (NEES proxy) | Silent degradation: r > assumed, gyro bias, map-offset change | NIS̄ over the last N = 10 accepted fixes (30 dof) | 95 % band **[1.68, 4.70]** [P]. Above it means overconfident: inflate (σ_h,adj) and go DEGRADED. Below it means overly pessimistic (log only) | 2 (partial), 3 | 10 fixes ≈ 10–20 km at fix-every-1–2 km, so it is slow. Use N = 5 (band **[1.25, 5.50]**) for faster reaction [P] |
| **T11** | Fix-age and distance timers | Expected outages becoming excessive; a filter σ that is wrong | Distance since last accepted fix | L₄₀ = 1.6 km → DEGRADED; L₆₀ = 2.6 km → UNRELIABLE; L₁₂₀ = 5.4 km → LOST [P] | 3, 5, 9 | Independent of the filter's σ |
| **T12** | Sensor and compute health | Camera, IMU, matcher, thermal faults | Camera frame interval and feature count; Epson vs FC IMU residual; matcher latency and rate; SoC temperature | Camera: frame gap > **200 ms** or features <N_min for >1 s → swap. IMU: \|ω_E − Rω_FC\| > **0.5 °/s** for 1 s (start value), voting with the camera's rotation. Matcher latency > **2 s** (the OOSM buffer) or rate <**0.1 Hz** → DEGRADED | 7 | Thresholds tuned in HITL (round 5) |
| **T13** | Magnetometer gross check | Heading blunder, 180° errors | \|ψ_mag − ψ̂\| after declination | > **10°** for >5 s [E]. Typical magnetometer error is about ±2° [S:R42], plus local anomalies | 1 (partial: heading), 2 (partial) | Villages and power lines cause spikes, so it alarms only and never corrects |
| **T14** | Energy and point-of-no-return (PNR) monitor | Running out of time while recovering | M(t) = T_end − t − (d_ret / v_ret + T_desc + T_landres) | M < 0 → forced ABORT-RETRACE or LAND. M < the time box → skip re-acquisition (§5) | 10 | Needs a measured endurance (NV) |

**Also checked (low weight):** the gyro bias from the map-yaw innovation trend. It can only detect drifts above about **1.9 °/h after 10 fixes** (5.3 °/h after 5) [P], so it is a slow sanity check, not primary.

---

## 3. Failure-mode coverage matrix

**D** = detects, **P** = partially, blank = no.

| FM | T1 | T2 | T3 | T4 | T5 | T6 | T7 | T8 | T9 | T10 | T11 | T12 | T13 | T14 | Note |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 Aliasing, confident wrong fix | P | **D** | **D** | P | | | | | | P | | | P | | Layered. A residual slips through only if the alias also spans a distinctive tile |
| 2 Both agree, both wrong | | | | | P | | | | P | P | | | P | | **Accepted residual risk.** Mitigations: a per-scene map-offset state; diverse fixes; on the return, outbound same-day keyframes vs satellite map act as an independent cross-check [E] |
| 3 Silent degradation (r, gyro bias, scene offset) | P | | | P | **D** (scale) | | | | | **D** | **D** | | | | Gyro bias is detectable only above about 1.9 °/h [P] |
| 4 Quality ≠ health alarm | | | | | | | **D** | **D** | | | | | | | Handled by design: every "stop fusion" also switches source set; T7 watches content, not `healthy()` |
| 5 FC overconfidence above σ_h 67 m | | | | | | | | **D** | | | **D** | | | | By design: σ_h > 60 m → set 2, so the clamp never applies |
| 6 Companion crash or freeze | | | | | | | **D** | **D** | | | | | | | Lua watchdog → set 3 → `FS_EKF` |
| 7 Sensor faults | | | | | **D** | **D** | | | | | | **D** | | | Camera swap; LRF vote; IMU vote |
| 8 GNSS reappears | | | | | | | | | **D** | | | | | | Policy: never fused |
| 9 Water / featureless (expected) | | | P | | | | | | | | **D** | **D** | | | The route plan predicts it; the timers bound it |
| 10 Energy | | | | | | | | | | | | | | **D** | Requires a measured endurance |

Every row has at least one **D**, except row 2, which is an explicit accepted risk.

---

## 4. Response ladder

```mermaid
stateDiagram-v2
  [*] --> NOMINAL_CRUISE
  NOMINAL_CRUISE --> DEGRADED_CONTINUE: σh>40 | soft test | L_fix>1.6 km
  DEGRADED_CONTINUE --> NOMINAL_CRUISE: σh≤35 after ≥2 fixes & NIS̄ in band
  DEGRADED_CONTINUE --> REACQ_TURN: σh>60 | hard test | VIO invalid | L_fix>2.6 km
  REACQ_TURN --> DEGRADED_CONTINUE: fix accepted (T1–T4), σh≤50
  REACQ_TURN --> REACQ_CLIMB: no fix in 30 s
  REACQ_CLIMB --> DEGRADED_CONTINUE: fix accepted
  REACQ_CLIMB --> REACQ_LOITER_PF: no fix after climb
  REACQ_LOITER_PF --> DEGRADED_CONTINUE: PF dominant mode >0.9 & ≥3 diverse fixes
  REACQ_LOITER_PF --> ABORT_RETRACE: time box expired | M(t) low
  DEGRADED_CONTINUE --> ABORT_RETRACE: M(t) < reserve
  ABORT_RETRACE --> LAND_SAFE: home reached | M(t)<0
  ABORT_RETRACE --> LOST_DR_HOME: σh>120 & no fix | both cameras failed
  LOST_DR_HOME --> ABORT_RETRACE: PF/keyframe fix re-established
  LOST_DR_HOME --> LAND_SAFE: M(t)<0
  NOMINAL_CRUISE --> COMPANION_DEAD: T7 (stale>3 s / frozen>2 s)
  DEGRADED_CONTINUE --> COMPANION_DEAD: T7
  ABORT_RETRACE --> COMPANION_DEAD: T7
  COMPANION_DEAD --> FC_FAILSAFE_LAND: set 3 → EKF variances → FS_EKF_ACTION=1
  LAND_SAFE --> [*]
  FC_FAILSAFE_LAND --> [*]
```

| State | Action | Executor | Commands (round 2 interfaces) | Time / energy cost | Exit |
|---|---|---|---|---|---|
| NOMINAL_CRUISE | Fly the AUTO mission | FC | `ODOMETRY` (set 1, q 60–100) | 0 | → DEGRADED on entry conditions |
| DEGRADED_CONTINUE | Continue on VIO; matcher at max rate (1 Hz); search window = 3σ; prefer the route's "anchor tiles" | Companion | `ODOMETRY` with lower `quality`; no mode change | 0 (compute only) | Hysteresis as in §1.2 |
| REACQ_TURN | **Turn toward the nearest pre-planned anchor tile** (fixability map; planned every ≤2 km) if it lies within ±30° of track, else continue | Companion | `MAV_CMD_SET_EKF_SOURCE_SET` 2; `PARAM_SET VISO_VEL_M_NSE` 0.5/1.0; `MAV_CMD_DO_SET_MODE` GUIDED + `SET_POSITION_TARGET_GLOBAL_INT` toward the anchor | ≤30 s; detour ≤ (1/cos 30° − 1) = **15 %** of leg length [P] | Fix accepted → DEGRADED (back to AUTO and set 1 once σ_h ≤ 50 m) |
| REACQ_CLIMB | Climb **300 → 400 m**: footprint 346 → 462 m (**×1.33 width, ×1.78 area**); GSD 0.24 → 0.32 m [P]; GRF-500 at its reliable limit (≈400 m), so the 1535 nm LRF becomes primary. 500 m gives ×2.78 area but 67 s of climb and GRF-500 out of range [P] | Companion | GUIDED altitude target | **33 s** at 3 m/s [P] (+33 s later descent); ≈2.7 Wh [P] | Fix accepted |
| REACQ_LOITER_PF | Loiter (velocity-aided in set 2); corridor retrieval + particle filter over the corridor ± 3σ | Companion (FC loiters) | `MAV_CMD_NAV_LOITER_UNLIM` or GUIDED hold | **Time box 60 s** (25-min battery) / 120 s (30-min) | PF dominant >0.9 + ≥3 diverse fixes → `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` → DEGRADED |
| ABORT_RETRACE | Abandon remaining waypoints; **retrace the outbound path** against same-day keyframes back to home | Companion | Mission re-upload (reversed remaining path) + `MAV_CMD_DO_SET_MODE` AUTO, or GUIDED retrace | Saves the remaining outbound time | Home reached → LAND_SAFE |
| LOST_DR_HOME | Fly the reciprocal of the outbound track on IMU heading + VIO/drag velocity ("degrade toward the known"); keep trying keyframe matches | Companion | GUIDED velocity/heading targets (refresh <3 s [S:A9]) | Error grows 28–56 m/km (VIO valid → less) [P] | Keyframe fix → ABORT_RETRACE; M(t) < 0 → LAND_SAFE |
| LAND_SAFE | Land at the current position or the nearest pre-planned safe area (open field, not a village) within reach | Companion → FC | `MAV_CMD_NAV_LAND` | Descent ≈100 s from 300 m [P] | Landed |
| COMPANION_DEAD | Lua switches to set 3; FC has IMU + baro + compass only | **FC Lua** | `ahrs:set_posvelyaw_source_set(2)` (= tertiary) [S:L1]; `gcs:send_text` | Detection 1–3 s (18–54 m flown) [P] | EKF variance → `FS_EKF_ACTION` = 1 (Land) [S:B11]; time-to-trigger NV |

**Never used: RTL mode.** It would fly straight to "home" on an estimate we have just declared untrustworthy.

---

## 5. Mission reserves and the point of no return

- **Budget:** T_cont = T_end − T_mission − T_landres. That is 122 s at 25 min and 392 s at 30 min [P].
- **Time boxes per mission** (25-min case): 1 × REACQ_TURN (30 s) + 1 × REACQ_CLIMB (33 s) + 1 × LOITER (60 s) = **123 s, the whole budget**. With 30 min: 2 full ladder passes.
- **PNR rule:** continuously compute M(t) = T_end − t − (d_ret / v_ret + T_desc + T_landres), with:
  - d_ret = remaining *retrace* path length to home;
  - v_ret = cruise speed minus the forecast headwind component (conservative);
  - T_desc ≈ 100 s;
  - T_landres = 10 % of T_end.
- **Actions on M(t):**
  - M < time box of the next ladder step → skip that step.
  - M < 60 s → force ABORT_RETRACE.
  - M < 0 → LAND_SAFE.
- **Energy note:** multirotor power is *higher* in hover than in moderate forward flight (power "slightly decreases at increasing speeds from hover" [S:R84]). So **loitering is the most expensive** ladder step per second. Prefer re-acquiring while moving: turn, then climb.

---

## 6. Redundancy arbitration

| Pair | Primary | Disagreement statistic | Resolution | Switch when |
|---|---|---|---|---|
| Cameras | Main (pre-tilted) for VIO + matching; level camera for climb, landing and home anchors | Frame gap, feature count, VIO rotation vs IMU | Third reference: IMU rotation. The camera whose rotation disagrees with the IMU is faulty | Main camera gap >200 ms or features <N_min >1 s. **Backup is oblique in cruise (20–40°)**, so expect r ≈ 3 % and fewer fixes |
| LRFs | GRF-500 ≤400 m; 1535 nm LRF >400 m | T6 | Vote with baro − DEM (T5b) | >10 s persistent disagreement. Excluding a unit means scale from the remaining one |
| IMUs | Epson for the companion; FC IMU for FC control | \|ω_E − Rω_FC\|, specific-force residual | Vote with camera rotation (homography) | Epson faulty → companion propagates on FC IMU data (lower rate, NV) → heading budget worse → DEGRADED |
| Heading | Map yaw + Epson hold | T13 vs magnetometer | Magnetometer is a gross check only | Never switches to magnetometer except in set 3 |

---

## 7. Worked scenarios

**(a) 2 km water crossing, then aliasing.**
1. At water entry: σ_h = 33 m (NOMINAL).
2. Over water VIO is invalid (T12, no features), so velocity comes from IMU + drag at e_v 0.5 m/s. σ_h(L) = √(33² + (0.5·L/18)²) reaches 40 m early (DEGRADED). It exceeds 60 m at L ≈ 1.8 km, so UNRELIABLE: set 2, `VISO_VEL_M_NSE` = 1.0.
3. Water exit: σ_h = **65 m**, PL₉₅ = 159 m [P]. Search window radius = 195 m.
4. First match over periodic paddy: ρ = 0.9, rejected by T2.
5. 300 m later, a village: ρ = 0.5, becomes candidate 1.
6. 600 m after that, a road junction: candidate 2. VIO-relative d² = 2.1 < 9.21, and D_div ≥ 500 m with a class change, so T3 passes.
7. Correction 48 m < min(3σ, 150 m) passes T4, and >5 m triggers `reset_counter`.
8. σ_h drops to about 20 m. Two more fixes with σ ≤ 35 m bring it back to NOMINAL and set 1.
9. Cost: **no manoeuvre**, about 50 s at UNRELIABLE.

**(b) Confident wrong fix in periodic farmland.**
1. Nominal: σ_pred = 30 m.
2. The matcher locks one field period (60 m) east. If T2 is fooled (ρ = 0.6), NIS ≈ (60/33.5)² = **3.2** per axis, which passes T1 [P]. That shows T1 alone is insufficient.
3. A second aliased candidate 400 m later fails T3: same texture class and <500 m.
4. A village fix 1.2 km later is distinctive and sits at the true location. It conflicts with the pending pair, so the hypothesis manager keeps the true one.
5. *If* the wrong pair had been accepted, the error would be 60 m, still inside the 100 m budget. The next true fix would then give d² ≈ (60/18)² = **11.1** on one axis [P]. That is a hard reject, T10 rises, and the system goes DEGRADED. The particle filter then evaluates both hypotheses, and the distinctive tile resolves them.

**(c) Companion freeze.**
- **Crash, stream stops:** Lua sees no `ODOMETRY` for 1 s and warns (`gcs:send_text`). At 3 s it calls `ahrs:set_posvelyaw_source_set(2)` (set 3). With no horizontal aiding, EKF variances rise, `FS_EKF_ACTION` = Land fires (timing NV), and the vehicle lands in place. Distance flown during detection: ≤54 m [P].
- **Frozen but valid-looking:** the position stays constant while the FC IMU shows 18 m/s. T7(b) fires at 2 s (36 m [P]) and the same path follows.
- **Why land:** there is no other velocity source. Consumer-IMU-only drift is about 7 km per 20 min per mg [sensor-plan C3].

**(d) GNSS reappears near the far waypoint.**
- σ_h = 30 m and r = 25 m, so it is "consistent". It is logged and **not fused**.
- If r later climbs steadily at 1 m/s (a carry-off attempt), T9 flags "spoof suspected" after 30 s. Still no navigation action.
- If r = 400 m: flagged inconsistent immediately.
- **Rationale:** a capable spoofer first mimics our estimate, then drags it. Consistency cannot prove authenticity, and our budget doesn't need GNSS.

**(e) Main camera failure on the return leg, 6 km from home.**
1. T12 sees a 200 ms frame gap and swaps to the level backup camera.
2. The backup is about 20–40° oblique in cruise, so VIO degrades to r ≈ 3 %. Matching oblique images against nadir keyframes and ortho works less well: SatFix single-oblique median is 45.7 m on a benchmark [S:R83b]. Take σ_fix = 30 m with fixes every 3 km.
3. Home error ≈ √(30² + 90² + 26²) = **98 m**, inside the 200 m home requirement [P]. State: DEGRADED, continue the retrace.
4. If the backup also fails: LOST_DR_HOME. IMU + drag drifts 278–556 m per 10 km, so the vehicle lands at M(t) < 0, close to the home area.

---

## 8. End state and its justification

**Principle:** *never fly a confident path on an untrusted position.* When re-acquisition fails, the UAV **degrades toward the known**:
1. retrace (same-day keyframes);
2. dead-reckon toward home;
3. **land in a pre-planned safe area, or in place, when the reserve runs out.**

**Trade-offs, stated honestly:**

| Option | Upside | Downside |
|---|---|---|
| **Land in place / nearest safe area** (chosen) | Bounded risk to people and property; no wandering into restricted airspace; predictable | Likely loss of the UAV (and its data) in hostile territory |
| Keep flying a dead-reckoned heading until the battery is exhausted | More chance of reaching friendly ground | Uncontrolled crash location; possible fly-over of populated areas; may cross borders |
| Loiter until a fix returns | Maximises recovery time | Loiter is the most power-hungry state [S:R84]; the outcome is the same if no fix comes |

**Mitigation:** pre-planned safe landing areas along the corridor (open fields from the map). Data-at-rest protection (encrypted map and logs, wipe on landing) is a security requirement to raise; its design is out of scope (NV).

---

## 9. Pre-flight go/no-go checklist

| # | Check | Pass criterion | Basis |
|---|---|---|---|
| 1 | Epson static gyro calibration | Residual bias σ ≤ **0.15 °/h** (ARW limit 0.10 °/h for 5 min [P R1 §3.4]); ΔT < 2 °C during calibration; stationary (accel variance) | [P], [S:R3] |
| 2 | Pad GNSS vs an **independent** check (rev 2) | GNSS is used for the origin only if \|p_GNSS − p_check\| ≤ **20 m**, where p_check = the surveyed pad and/or the home-anchor map fixes from the spiral climb. If not, a **spoof alarm**: use the survey. With no survey, the in-air gate (#8) must confirm the origin with map fixes, or the vehicle lands at the pad | [E] |
| 3 | Heading | Surveyed azimuth vs magnetometer (with declination) within 5°; vs dual-antenna GNSS if available | [E] |
| 4 | Sensors on ground | LRF1 ≈ LRF2 ≈ 0 m; baro stable; both cameras streaming with timestamps synced (TIMESYNC jitter <5 ms) | [E] |
| 5 | Matcher self-test | Pad image vs map: match found, latency <1 s, GPU temperature OK | [E] |
| 6 | FC state | `SET_GPS_GLOBAL_ORIGIN` and home set; EKF3 source set 1; ExtNav being fused (`EKF_STATUS_REPORT`); Lua watchdog running | [S:A7, B1b] |
| 7 | Energy | Battery and endurance model gives M(t) ≥ 60 s at the far waypoint with the forecast wind; wind ≤5 m/s | §5 |
| 8 | **In-air gate after the spiral climb** | ≥5 accepted fixes, NIS̄ in band, σ(m̂) ≤ **15 m**, heading consistent ≤0.5°. If it fails: 60 s more climb or loiter, then **abort and land at the pad** | round 2 §4.2 |

---

## 10. Open risks and NV items

| # | Item | Impact |
|---|---|---|
| 1 | **Battery endurance** (25 vs 30 min) | Sets the whole contingency budget (122 vs 392 s) |
| 2 | Ratio-test ρ, D_div, and the T8, T12, T13 thresholds are start values | Must be tuned on season-held-out data and in HITL (round 5) |
| 3 | Calibration of the DL covariance (NIS̄ band assumes it) | If miscalibrated, T1 and T10 mislead. That is why T2–T4 are independent of covariance |
| 4 | Time from set 3 to `FS_EKF_ACTION` (EKF variance growth, `posRetry` timers) | Companion-dead landing latency; SITL |
| 5 | Lua `ahrs:get_variances` return mapping (5 Lua values vs 6 C++ outputs) | Only needed if the Lua watchdog uses it; NV |
| 6 | Copter mode numbers (other than RTL = 6) for `vehicle:set_mode` and `DO_SET_MODE` | NV |
| 7 | Statistics of Indian field periodicity (field widths, how often texture classes change) | Sets D_div |
| 8 | Failure mode 2 (both biased) | Accepted residual risk |
| 9 | Data-at-rest protection on landing in hostile territory | Out of scope; raise it |

---

## 11. Likely interviewer questions

**Integrity levels and protection level**
1. *"Do you have RAIM-like integrity?"*
   No. There is no redundant absolute source to exclude faults with a known probability. Our PL is a model-consistency bound (2.45·σ_h,adj plus a drift allowance), inflated by observed NIS. We say clearly that it can't bound a common-mode bias.
2. *"Where do 40, 60 and 120 m come from?"*
   - 40 m: PL₉₅ ≤ 100 m, the requirement.
   - 60 m: the search window reaches one camera footprint, and ArduPilot's 100 m clamp starts to bite (1.5σ ≈ 90 m).
   - 120 m: the window exceeds a footprint, so global retrieval is needed. The same σ(L) model gives the distance timers.

**Detection (aliasing)**
1. *"Two wrong fixes that agree with each other and with VIO: how do you catch that?"*
   With three independent layers:
   - an ambiguity ratio between the best and second-best location (rejects periodic scenes);
   - spatial diversity (≥500 m apart and a texture-class change, so periodicity can't persist);
   - a correction cap (150 m, from the worst planned outage).
   If one slips through, the next distinctive fix gives a hard NIS reject and the particle filter re-adjudicates.
2. *"Why isn't the χ² gate enough?"*
   After a 2 km gap σ ≈ 65 m, so S is huge and a one-field-width alias passes easily (d² ≈ 3). The gate scales with uncertainty, which is exactly when aliasing is most dangerous.

**Response ladder**
1. *"Why not RTL when navigation degrades?"*
   RTL flies straight to home *using the estimate we just declared untrustworthy*. Retracing against same-day keyframes uses known-good imagery and known-good fix points.
2. *"Why climb, and why not to 500 m?"*
   300 → 400 m gives ×1.78 footprint area in 33 s, and the GRF-500 is still at its reliable limit. 500 m gives ×2.78 but takes 67 s, needs the 1535 nm LRF as sole scale sensor, and coarsens the GSD to 0.40 m.
3. *"What if the companion dies?"*
   A Lua watchdog on the FC (it can receive MAVLink in Lua) sees `ODOMETRY` stale for >3 s or frozen for >2 s. It switches to source set 3, EKF variances grow, and `FS_EKF_ACTION` lands the vehicle. We don't rely on `visual_odom:healthy()`, because quality-rejected samples keep it "healthy".

**Reserves and end state**
1. *"How much time do you have to recover?"*
   About 2 minutes with a 25-min battery, about 6.5 minutes with 30. Every step is time-boxed, and a point-of-no-return monitor forces the retrace or landing.
2. *"Isn't landing in place just losing the drone?"*
   Often, yes. The alternative is flying a confident path on an untrusted position over villages and possibly borders. We bound the harm and pre-plan safe landing areas.

---

## 12. Sources

| Tag | Title | URL |
|---|---|---|
| L1 | ArduPilot source: AP_Scripting docs.lua (mavlink:receive_chan, register_rx_msgid, ahrs:set_posvelyaw_source_set, vehicle:set_mode, param:set, millis, gcs:send_text, gcs:last_seen, visual_odom:healthy/quality, vehicle:has_ekf_failsafed, ahrs:get_variances, arming:is_armed) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Scripting/docs/docs.lua |
| L2 | ArduPilot source: AP_NavEKF3_Outputs.cpp (getVariances returns sqrt of innovation test ratios) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Outputs.cpp |
| A7, A9, B1, B1b, B2, B11 | See `round2_fc_integration.md` §9 | |
| R3, R42, R76, R83b, R84 | See `sensor_plan.md` §9 | |

Chi-square quantiles, PL factors and all budget numbers come from `calcs/calcs_round3.py` (scipy.stats).
