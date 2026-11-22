# Round 4 Revision 2 + Round 5: Safe Test Plan (Task 4, parts 4 and 5)

Prepared 2026-11-21. This is analysis to support the candidate's decisions, not submission text.

**Tags:**
- **[S:x]** sourced (§C)
- **[P]** physics/math (`calcs/calcs_round5.py`, `calcs/calcs_round4.py`)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED

Part A supersedes the named sections of `round4_estimator_pseudocode.md`.

---

# PART A: Round 4 revision 2

## A0. Changelog

| # | Change | Round 4 sections |
|---|---|---|
| 1 | **Every measurement used once.** The front-end becomes **visual-only homography odometry**: IMU only in the ES-EKF; rangefinder only in the front-end (scale); ES-EKF uses the rangefinder for T5/T6 checks only; barometer is the ES-EKF height source. **Replaces round 1 D3's "MSCKF-class VIO with range update"**: an MSCKF fuses the same Epson IMU internally, so feeding its output to an IMU-propagated ES-EKF double-counts the IMU | §1, §2, §3.3 → `visual_odom_update`, §3.4, §3.13, §5, §6, §7 |
| 2 | **Measurement frame fixed:** Δp is expressed in the clone's **gravity-aligned heading frame** (yaw-only rotation) on both sides; h(x) and the Jacobian are given | §3.3 |
| 3 | **The origin is never moved.** The FC origin O_d is permanent; the companion sends positions relative to O_d, so FC global position = true position | §3.1, §3.11, §4, go/no-go |
| 4 | `b_r` removed (the rangefinder is no longer an ES-EKF measurement), so the **error state is 28**; compute cost recomputed; `ahrs:get_posvelyaw_source_set()` marked NV; company location reworded | §1, §5, §3.12 |

## A1. Revised §1 state table (rows changed)

| Nominal | Dim | Error | Dim |
|---|---|---|---|
| p, v, q, b_g, b_a, k_g | 3, 3, 4, 3, 3, 3 | δp, δv, δθ, δb_g, δb_a, δk_g | 18 |
| Wind w | 2 | δw | 2 |
| Map offsets m_j, m_{j−1} | 4 | δm | 4 |
| Clone c = (p_c, ψ_c) | 4 | δc | 4 |
| ~~Rangefinder bias b_r~~ | — | removed | — |
| **Total** | | **δx** | **28** [P] |

## A2. Revised §2 noise rows: front-end model

**σ_Δp² = (2·σ_px·GSD/√N_in)² + (‖Δp‖·σ_z/z_agl)² + (r·‖Δp‖)²** [P], with:
- σ_px = 0.3 px matching noise [E];
- factor 2 for homography conditioning [E];
- N_in = RANSAC inliers;
- σ_z = rangefinder σ (0.5 m GRF-500 [S:R23]; 1.0 m for the 1535 nm unit);
- r = residual drift, 1–2 % (the budget assumption).

At a 0.5 s keyframe spacing (‖Δp‖ = 9 m at 18 m/s) [P]:

| h | GSD | N_in | Geometric term | Scale term | r-term (2 %) | σ_Δp |
|---|---|---|---|---|---|---|
| 300 m | 0.24 m | 50 | 0.020 m | 0.015 m | **0.180 m** | 0.182 m |
| 500 m | 0.40 m | 50 | 0.034 m | 0.009 m | **0.180 m** | 0.183 m |

**Reading:** the matching geometry and rangefinder noise are tiny. The r term dominates, so r stands in for *unmodelled* effects: lens distortion residuals, non-planar terrain, rolling relief, and homography bias. **That is exactly why r must be measured (round 5 stage 3/7).**

## A3. Revised §3.3 `visual_odom_update()` (≈20 Hz frames, keyframe ≈0.5 s)

**Clone heading frame:** H_c = R_z(ψ_c), a gravity-aligned rotation by yaw only.

```
function visual_odom_update(x, P, img_k, img_c, z_agl):
    # Front-end: VISUAL ONLY. Uses the ES-EKF attitude to rectify (the one residual coupling)
    # and the rangefinder for metric scale. No IMU inside: the IMU is used once, here in the ES-EKF.
    R_rect_k := R(q_k)·R_BC ; R_rect_c := R(q_c)·R_BC       # MEASURED attitude at each frame
    H := homography(rectify(img_c, R_rect_c), rectify(img_k, R_rect_k))   # two nadir views
    if inliers(H) < N_min or texture_low: return drag_update(...)         # water / featureless
    t_px, dψ := decompose(H)                                  # in-plane translation and rotation
    Δp_Hc := (z_agl · t_px / f_px) expressed in H_c           # gravity-aligned clone-heading frame
    z := [Δp_Hc.x, Δp_Hc.y, dψ]
    h(x) := [ R_z(ψ_c)ᵀ (p − p_c) ]_xy  ⊕  (ψ − ψ_c)
    # Jacobian (s = sin ψ_c, c = cos ψ_c, d = p − p_c (horizontal)):
    #   ∂h_xy/∂δp_xy  =  R_z(ψ_c)ᵀ = [[ c, s], [−s, c]]
    #   ∂h_xy/∂δp_c   = −R_z(ψ_c)ᵀ
    #   ∂h_xy/∂δψ_c   = [[−s, c], [−c, −s]] · d
    #   ∂h_ψ/∂δθ_z = +1 ;  ∂h_ψ/∂δψ_c = −1      (yaw error ≈ δθ_z for small roll/pitch [S:E1])
    R := diag(σ_Δp², σ_Δp², σ_Δψ²)                            # §A2 model
    standard_update(x, P, z − h(x), H_jac, R)
    reclone(x, P)
```

**The residual coupling, quantified** [P]: a 0.1° attitude error shifts the rectified ground point by h·tan 0.1° = **0.35 / 0.52 / 0.87 m** at 200 / 300 / 500 m. It is common to consecutive frames, so it largely cancels in Δp. ARW-driven attitude change over a 0.5 s keyframe is 3.5e-4°, which gives **0.002 m** at 300 m. That is negligible next to σ_Δp = 0.18 m, so the coupling is weak.

**Trade-offs vs VIO:**
- Less robust through blur or fast rotation. That is small here: image rate is 0.04–0.1 rad/s, and exposure is ≤1 ms [P sensor-plan C6c, C7].
- No IMU bridging inside the front-end. The ES-EKF bridges instead.
- Homography odometry accuracy at 200–500 m is **unpublished**, the same evidence gap as VIO's r.

## A4. Revised §3.4 `lrf_baro_update()` (checks only for the rangefinder)

```
function lrf_baro_update(x, P, r1, r2, baro, dem):
    baro_update(x, P, z = baro_alt − baro_alt_origin, h = −x.p_D, R = 0.5²)   # ES-EKF height source
    # Rangefinder: NOT an ES-EKF measurement (used once, as front-end scale)
    T6: if |median2s(r1) − median2s(r2)| > 5 m for > 10 s: exclude the unit disagreeing with (baro − DEM)
    z_agl := active_range · cos(tilt_measured)                   # passed to visual_odom_update
    T5b: e := (−x.p_D + h_origin − dem(x.p_xy)) − z_agl ; flag if |e| > 8 m (bare) / 31 m (canopy)
    T5a: s := v_frontend / (ω_flow · z_agl) ; flag if |s − 1| > 3 % for > 10 s
```

## A5. Revised §3.1 / §3.11: origin never moved

```
# preflight_init (changed part)
O_d := survey.pad if survey.available else gnss_pad              # DECLARED origin, sent once, never moved
send SET_GPS_GLOBAL_ORIGIN(O_d); send MAV_CMD_DO_SET_HOME(O_d)
d_OP := 0                                                        # NED offset of the true pad P from O_d
companion frame N is anchored at the TRUE pad P (equals O_d while validated)

# In-air gate (end of spiral climb):
if not survey.available:
    P_map := pad position from ≥5 home-anchor map fixes (map frame) − m̂   # m̂ prior σ 25 m (NV)
    if |P_map − O_d| > 20 m:                                     # provisional origin was wrong (e.g. spoofed)
        raise SPOOF_ALARM
        d_OP := NED(P_map relative to O_d)                       # e.g. (−300, 0) m
        reset_counter += 1                                       # one planned jump; exempt from T4 (frame
                                                                 # correction, gate-evidenced, not a fix)
        send MAV_CMD_DO_SET_HOME(P_map)                          # HOME may move; the ORIGIN may not [S:A7]

# fc_output (changed part)
local := x.p + d_OP                                              # FC global = O_d + local = true position
ODOMETRY.x, .y := local.N, local.E ; z unchanged (baro-relative; height from FC baro)
```

**Worked example (300 m provisional-origin error) [P]:**
- No survey. Pad GNSS was spoofed 300 m north, so O_d sits 300 m north of the true pad.
- At the gate, home anchors place the pad at (−300, 0) m relative to O_d, so d_OP = (−300, 0).
- The vehicle is 50 m east of the true pad: x.p = (0, 50). The companion sends **local = (−300, 50)**.
- The FC computes global = O_d + (−300, 50) = **true position**, so WGS84 waypoints are flown correctly.
- `reset_counter`++ (a 300 m jump). PosControl shifts its targets, so there is no lurch [S:B5].
- **Honest caveat:** without a survey, P_map inherits the map-offset uncertainty (prior σ 25 m, NV). The waypoint error budget then includes m in full (round 1 §3.1: 42–58 m nominal).

**Revised go/no-go #2 / #8:**
- #2 (pad GNSS) is unchanged.
- #8 (in-air gate) adds: if there is no survey, compute P_map. If |P_map − O_d| > 20 m: spoof alarm, set d_OP, re-set HOME, and proceed only if σ(P_map) ≤ 25 m.

## A6. Other revised items

- **§3.12:** `ahrs:get_posvelyaw_source_set()` is **NV**; only the setter is verified [S:L1]. The watchdog tracks the set it commanded itself.
- **§3.13 threads:** the VIO thread becomes **FRONT-END** (visual-only homography on 2–3 cores). It posts Δp_Hc / Δψ to the time-ordered queue; RT0 applies them.
- **§5 compute:** 28-state propagation = 4·28³·200 = **17.6 MFLOP/s**; a 1 s rewind = 17.6 MFLOP [P]. Homography front-end 5–15 ms per frame on CPU (NV).
- **§6 flags:** ⚑3 is **resolved** (double use removed). New flag: homography-odometry accuracy at altitude is unpublished.
- **§7 new answer:** *"Why not a full VIO?"* Because the ES-EKF already integrates the Epson IMU. A visual-inertial front-end would use the same IMU twice and make the filter overconfident. The visual-only front-end keeps every sensor in exactly one place.
- **Company:** "Zoid Technologies: Delhi NCR (job location Noida; registered address reported as Delhi)."

---

# PART B: Round 5, safe test plan

## B0. What testing must prove

| Unknown | Assumed | Budget sensitivity |
|---|---|---|
| **U1** Map-fix availability and accuracy | σ_fix ≈ 20 m; a fix every ≤2–3 km | Nominal 33–58 m; fails if fixes are sparser than about 4.5 km at r = 2 % |
| **U2** Residual drift r of the visual front-end | 1–2 % | Tolerable to about 3 % with fixes every ≤3 km; fails above about 5 % [P R1 §3.2] |
| **U3** Endurance at cruise (18–20 m/s) | NV | Contingency budget −250 to +392 s [P R3-rev2 A3] |

Plus the SITL and NV items from rounds 2–4 (mapped in §B2).

## B1. Test ladder

**Terms:**
- **SITL** (software-in-the-loop): the real ArduPilot firmware runs on a PC against a simulated vehicle and world.
- **HITL** (hardware-in-the-loop): real flight electronics on the bench, with a simulated world.
- **Replay:** recorded flight data fed back through the software.
- **WCET:** worst-case execution time.

| # | Stage | Purpose | Setup | Measures | Pass / fail (derivation) | Safety | If it fails |
|---|---|---|---|---|---|---|---|
| 1 | **Component bench** | Validate sensor assumptions | Lab; rotation table; thermal chamber; RF-quiet bench | Epson static-calibration repeatability; camera–IMU sync; rangefinder vs reflectance and range (soil, canopy, water, 200–500 m on a ground range); Orin WCET and thermal at 40–45 °C; MAVLink latency | Calibration σ(b_g) ≤ **0.15 °/h** (go/no-go #1). Sync jitter ≤ **1 ms**, i.e. ≤0.02 m and 0.03° (C17). `VISO_DELAY_MS` known to ±5 ms (0.09 m). Rangefinder 1σ ≤ **0.5 m at 300 m** (scale 0.17 %, C11) and ≤ **1.5 m at 500 m** (0.3 %). Detection ≥99 % at ≤400 m over farmland. Matcher p99 latency ≤ **2 s** (OOSM buffer); front-end p99 ≤ 50 ms (20 Hz); propagation p99.9 ≤ 2 ms; matcher rate ≥ **0.1 Hz at 45 °C** (DEGRADED threshold) | Eye-safety for the rangefinder (Class 1/1M) | Change the rangefinder or altitude band; heatsink or power mode; drop RoMa for LightGlue or the classical matcher |
| 2 | **Offline DL matcher evaluation** | Settle U1 offline | Season-held-out splits; synthetic nadir renders from ortho + DEM; Indian imagery handled per DST 2021 [S:R67] | Fix rate per km; error CDF; calibration (NIS mean, 95 % ellipse coverage); ratio-test ROC; false-fix rate on periodic farmland; classical vs LightGlue | Median accepted-fix error ≤ **20 m** (σ_fix assumption). Fix opportunities ≥1 per **2 km** on route corridors (nominal budget). 95 % ellipse coverage in **[93, 97] %**. False-fix rate after T1–T4 ≤ **1 %** of accepted fixes [E, from integrity]. T2 at ρ ≤ 0.7 passes ≤5 % of aliased pairs (round 3 T2) | No flight | Retrain, raise the T2/T3 strictness, add seasons; if fix rate is low, densify the route's anchor tiles |
| 3 | **Replay harness** | Settle U2 and integrity on real data | Recorded flights (stage 6–7 data; GNSS truth withheld) through the full companion stack | r; σ_fix in flight; fix availability; level transitions; **PL₉₅ coverage** | r ≤ **2 %** pass; 2–3 % conditional (fix spacing ≤3 km required); >3 % fail [P R1 §3.2]. PL₉₅ contains truth in ≥ **95 %** of epochs (±1.4 % with 1 000 independent epochs [P]). NIS̄ inside its band. No undetected error >PL₉₅ while NOMINAL (HMI) | No flight | r > 3 %: denser fixes, better front-end; PL undercoverage: raise inflation (σ_h,adj) |
| 4 | **SITL** (ArduPilot SITL + rendered nadir imagery over Indian-like ortho + DEM) | Settle the interface and ladder items; Monte Carlo | ArduPilot SITL [S:T1]; camera rendering (tool NV); wind, map offset, water gaps, aliasing randomised | Source set 2 vs `FS_EKF_ACTION` (**test #1**); relative-aiding `has_position`, AUTO; stale position ratio at 1→2; `reset_counter` jump (target shift); covariance mapping (FC innovation ratios); fault injection (§B4) | **Set 2 for 300 s: zero EKF-failsafe triggers.** Reset jump: commanded position change = reset delta ±1 m and no attitude spike. Nominal FC position test ratio **<1**. Monte Carlo: ≥95 % of runs within 100 m (waypoint) and 200 m (home) at 90 % confidence, so **≥45 runs with 0 failures, or 77 with ≤1** [P]. Integrity: HMI ≤1 % per run at 95 %, so **≥299 runs** with 0 HMI [P] | Simulation | Set 2 trips: use `FS_EKF_THRESH` = 1.0 (round 3 fallback). Lurch: smooth the reset. Monte Carlo failure: revisit thresholds or route planning |
| 5 | **HITL** | Real timing on real hardware | Orin NX + FC + cameras + IMU on the bench; simulated world video injected | Thread timing; Lua watchdog CPU and detection latency; thermal; TIMESYNC | Stale detection ≤ **3 s**, frozen ≤ **2 s** (T7). FC scheduler with no added overruns (Lua load NV). OOSM rewind <5 ms | Bench | Move the watchdog to firmware (C++) |
| 6 | **Captive / low-risk flight** | Conventions on a real vehicle | Tether or a small green-zone area **≤120 m AGL** [S:T2] | Frame conventions, `ODOMETRY` sign and orientation, `reset_counter` behaviour, rangefinder at low height, time sync in vibration | Hover drift ≤ σ predictions; reset produces no lurch; vibration within IMU and camera limits (camera rotational blur ≤0.65 px, C6c) | Safety pilot, tether, geofence | Fix integration bugs before going higher |
| 7 | **Open-air truth flights** (GNSS/RTK logged, **not fused**) | Settle U1, U2, U3 in the real envelope | Progressive out-and-back 2 → 5 → 10 km over farmland, roads, villages, water; repeated each season; 200–500 m AGL **requires permission** (above the 120 m green zone [S:T2]) | Error vs truth at waypoint and home; r; σ_fix; fix availability; **cruise power → endurance** | At each distance: error ≤ budget model e(L) and within PL₉₅. 10 km: ≤ **100 m** waypoint, ≤ **200 m** home. Endurance gives contingency ≥ **123 s** (one full ladder pass [P R3]) | Safety pilot; independent geofence and flight termination (stage 8 monitor); airspace permission | U3 short: reduce mission length/speed or change the airframe; U1/U2 short: as stages 2/3 |
| 8 | **Software-denied GNSS flights** | The whole system in its mode, safely | GNSS excluded from all source sets (as designed) **plus an independent safety monitor**: a separate GNSS receiver and antenna feeding a separate microcontroller with its own geofence and flight-termination output; **no data path to the companion or the FC estimator** | Full ladder behaviour; HMI events; level transitions vs truth | Same as stage 7 and the §B3 acceptance criteria | The independent monitor terminates on a breach. The FC's own fence uses the *vision* position, so it **is not independent** [S:T3] | — |
| 9 | **Software spoofing / jamming emulation** | T9, pad cross-check, GNSS policy | Inject false `GPS_RAW_INT` / receiver faults in SITL or HITL (simulated GPS), or a **conducted** (cabled, non-radiating) GNSS simulator into the receiver | Spoof alarm at the pad; T9 flags (inconsistent, carry-off); zero effect on navigation | Pad: a 300 m spoof triggers an alarm and the d_OP path (A5). In flight: GNSS never enters the estimator; carry-off flagged within 30 s at 1 m/s (T9) | No radiation | Fix the policy or the alarm |
| 10 | **Authorised RF trials** (with Zoid's anti-jam antennas) | Real EW environment | Only after stages 1–9 pass; a government or defence range | End-to-end under real jamming and spoofing | Same acceptance as stage 8 | **Private use of jammers is barred.** Only State/UT governments, Defence Forces and Central Police Organisations may procure and use approved models [S:T4] (radiating spoofers likewise NV), so this must run with or under a Defence Forces / government agency. Airspace permission is also required | — |

**Why this order:** cheapest and least risky first. Each stage retires a specific unknown before money or safety is spent on the next. Replay (3) sits before SITL (4) because real-data r is the biggest unknown and a recorded flight costs nothing to re-run. Captive flights (6) generate the first real data for replay.

## B2. Mapping unknowns and NV items to stages

| Item | Settled by stage |
|---|---|
| U1 map-fix availability and accuracy | 2 (offline), 3 (replay), 7 (flight) |
| U2 residual drift r (homography odometry) | 3, 7 |
| U3 cruise endurance | 7 (power logging), plus a dedicated endurance flight |
| Set 2 vs `FS_EKF_ACTION`; relative-aiding `has_position`; AUTO in relative aiding; stale position ratio | **4 (test #1)**, then 8 |
| `reset_counter` jump behaviour | 4, 6 |
| Covariance mapping (FC innovation ratios <1) | 4, 6 |
| `deadReckonDeclare_ms`, `posRetry` timers, set-3 → failsafe latency | 4 |
| Lua CPU load; `get_variances` return order; `get_posvelyaw_source_set` | 5 |
| Orin WCET, thermal | 1, 5 |
| `VISO_DELAY_MS`, TIMESYNC jitter | 1, 5 |
| Rangefinder over water, canopy, 400–500 m | 1, 7 |
| Compass not fused when YAW = ExtNav | 4, 6 |
| DL calibration (NIS band), T2/T3 thresholds, field periodicity statistics | 2, 3 |
| Pad spoof rule and d_OP correction | 9, 4 |
| Homography accuracy at altitude | 3, 7 |

## B3. Acceptance criteria

**Accuracy:** a run passes if waypoint error ≤ **100 m** and home error ≤ **200 m** (1 % of 10 / 20 km).

**Confidence claim:** "≥95 % of missions meet the budget, at 90 % confidence."

| Evidence | Runs needed [P] |
|---|---|
| SITL Monte Carlo, zero failures | **≥45** |
| SITL Monte Carlo, ≤1 failure allowed | ≥77 |
| SITL Monte Carlo, ≤2 failures allowed | ≥105 |
| Real flights, 0 failures in 10 / 20 / 30 flights | 90 % lower bound on success = **0.79 / 0.89 / 0.93** only |

So **flights alone cannot prove 95 %**. The claim must combine SITL and replay statistics with a smaller set of real flights that validate the simulation (residuals between real and simulated error distributions within their uncertainty) [E].

**Integrity:**
- **PL₉₅ coverage:** truth inside PL₉₅ in ≥95 % of independent epochs. ±1.4 % precision needs about 1 000 independent epochs; decorrelate by sampling one epoch per fix interval [P].
- **Hazardous misleading information (HMI):** error > PL₉₅ while the level is NOMINAL. Target ≤1 % of runs, which needs **≥299 runs with zero HMI** at 95 % confidence (SITL) [P].
- **Detection:** each injected fault (§B4) detected, reaching the expected level within its stated time, in ≥95 % of trials.
- **False alarms:** UNRELIABLE or LOST when truth error < 40 m in ≤5 % of epochs (start value [E]).

## B4. Fault-injection matrix

| Fault | Stages | Expected level / response | Pass criterion |
|---|---|---|---|
| Wrong fix, one field period (60 m) on periodic farmland | 2, 3, 4 | T2/T3 reject; if accepted, T15 opens a hypothesis on the next distinctive fix | Never NOMINAL with error >PL₉₅; resolved within 90 s |
| Two consistent wrong fixes (aliasing) | 4 | T3 blocks (same class, <500 m) | No acceptance |
| 2 km water crossing | 4, 7 | DEGRADED → UNRELIABLE (σ > 60 m at about 1.8 km), set 2 | No EKF failsafe; error at exit ≤ 2.45·σ |
| Companion crash (stream stops) | 4, 5, 8 | Lua: warn at 1 s; dead at 3 s → set 3 → Land | Detection ≤3 s; landing initiated |
| Companion frozen (valid-looking) | 4, 5 | Lua: position ratio (set 1) or counter (set 2) → dead within 2 s | ≤2 s |
| Main camera dropout | 4, 5, 7 | Swap to backup within 200 ms; DEGRADED | Home error ≤200 m (round 3 scenario e: 98 m) |
| Both cameras out | 4 | LOST_DR_HOME → LAND_SAFE at M(t) < 0 | No RTL; landing within reserve |
| Rangefinder fault (stuck or biased) | 4, 5 | T6 vote + T5b; exclude the bad unit | Excluded within 10 s; scale error ≤0.3 % |
| Epson IMU fault | 4, 5 | T12 vote with the camera rotation | Detected ≤1 s; DEGRADED |
| Matcher overrun / thermal throttling | 1, 5 | Latest-image drop; classical fallback; DEGRADED if <0.1 Hz | EKF/RT0 never misses a deadline |
| GNSS reappears, consistent / spoofed / carry-off | 4, 9 | Logged; T9 flags; never fused | Zero effect on the estimate; carry-off flagged ≤30 s |
| Pad spoofed by 300 m (no survey) | 4, 9 | Alarm; d_OP correction at the gate | FC global = truth ±σ(P_map) |
| Map offset changes at a scene boundary | 3, 4 | m re-inflated; NIS̄ transient | No HMI |
| Endurance shortfall (low battery) | 4, 7 | M(t) forces ABORT_RETRACE / LAND_SAFE | Lands with ≥10 % reserve |

## B5. Data and tooling

- **Per flight:**
  - raw images (both cameras, with timestamps);
  - Epson IMU at full rate;
  - both rangefinders;
  - FC dataflash logs (EKF3, VISO, `fail_count`);
  - companion state, P, NIS, level, ladder state;
  - GNSS/RTK truth (separate logger);
  - power and battery;
  - weather.

  Roughly 10–40 GB per flight, dominated by images (NV).
- **Replay harness:** deterministic re-run of the companion stack from the logs, with GNSS withheld. Every algorithm or model change re-runs the full flight library (a regression suite).
- **Map pipeline QC:** GCP-based georeference error per scene; tile and index build reproducibility; signed packages.
- **Version control:** each flight log records the map package hash, model hash and parameter set. Seasonal regression: a new season's data must not degrade older-season results.
- **Data handling:** imagery finer than 1 m stays on Indian-owned, India-hosted storage [S:R67].

## B6. Safety and regulatory

| Item | Finding | Tag |
|---|---|---|
| Green zone | Up to **400 ft / 120 m AGL**, no permission needed. Yellow zone needs ATC permission (AAI or IAF); red zone needs Central Government permission; check the Digital Sky airspace map before each flight | [S:T2] |
| **Our 200–500 m AGL envelope** | Above the green-zone ceiling, so **permission is required** for test flights at operational altitude (exact process NV) | [S:T2] + [E] |
| Prototype / R&D drones | The rules define a "prototype drone" for R&D or airworthiness; the specific R&D exemptions are NV | [S:T2] (draft text) |
| Military certification | CEMILAC/IMTAR for military UAS and their software | [S:I12 round 3] |
| Jamming / spoofing | Private entities cannot procure or use jammers. Only State/UT governments, Defence Forces and Central Police Organisations (approved models) may; nodal authority is the Office of the Secretary (Security), Cabinet Secretariat; Indian Wireless Telegraphy Act 1933 | [S:T4] |
| Radiating spoofers, RF trial authorisation details | NV, so run under a Defence Forces / government range | NV |
| Flight-safety measures (all stages) | Safety pilot with manual override; **independent** geofence and flight termination (stage 8); NOTAM/airspace coordination; range safety officer for stage 10 | [E] |

## B7. One-page summary (no dates)

1. **Bench (1):** prove the sensors and timing meet the numbers the budget assumed (sync ≤1 ms, rangefinder ≤0.5 m at 300 m, calibration ≤0.15 °/h, matcher p99 ≤2 s at 45 °C).
2. **Offline matcher (2):** prove fixes are accurate (≤20 m) and honest (95 % coverage), and that aliasing is rejected, on held-out seasons.
3. **Replay (3):** measure the residual drift r and the PL₉₅ coverage on real recordings.
4. **SITL (4):** settle every ArduPilot interface question (above all, set 2 vs the EKF failsafe), and run ≥45–299 Monte Carlo missions with fault injection.
5. **HITL (5):** prove real-time behaviour and the Lua watchdog on real hardware.
6. **Captive flight (6, ≤120 m):** frames, resets, vibration.
7. **Truth flights (7, permitted airspace):** 2 → 5 → 10 km, all terrain types, each season. Measure r, fix availability and **cruise endurance**.
8. **GNSS-denied flights (8):** the full system with an independent GNSS-based safety monitor.
9. **Spoof emulation (9):** non-radiating spoofing and jamming tests.
10. **Authorised RF trials (10):** only with defence or government authority, with Zoid's antennas.

**Gate rule:** never advance a stage with an open fail from an earlier one.

## B8. Open risks and NV items

| # | Item |
|---|---|
| 1 | Homography-odometry r at altitude (unpublished); the cornerstone unknown |
| 2 | Cruise endurance (may make the mission infeasible with any contingency) |
| 3 | Rendering tool for SITL imagery and its realism gap |
| 4 | R&D exemption and permission process above 120 m; radiating-test authorisation |
| 5 | Lua load; `get_variances` order; the getter function |
| 6 | DL timings and thermal on the Orin NX |
| 7 | Data volume per flight |
| 8 | Without a survey, the true-pad estimate inherits the map-offset uncertainty (25 m prior, NV) |

## B9. Likely interviewer questions

**Bench and offline**
1. *"How do you know your matcher's covariance is honest?"*
   On season-held-out data: the 95 % ellipse must contain the truth 93–97 % of the time, and the NIS mean must sit in its χ² band. That calibration is what makes the round 3 gates meaningful.
2. *"Why measure the rangefinder at 500 m on the ground?"*
   Scale error = σ_r / h. We need ≤0.3 % at 500 m, so ≤1.5 m 1σ, and the GRF-500 spec there is preliminary.

**Replay and SITL**
1. *"Why replay before simulation?"*
   r is the biggest unknown and only real imagery reveals it. A recorded flight can be re-run against every algorithm change at zero cost and risk.
2. *"How many simulations are enough?"*
   To claim 95 % success at 90 % confidence with zero failures, 45 runs. To bound hazardous misleading information at 1 % with 95 % confidence, 299 runs.
3. *"What's your first SITL test?"*
   300 s in source set 2 after a degraded set 1 phase, checking that ArduPilot's own EKF failsafe doesn't land the drone. The design depends on it.

**Flights**
1. *"How do you fly GNSS-denied safely?"*
   GNSS is excluded from navigation by configuration, but a *separate* GNSS receiver and microcontroller run their own geofence and flight termination, with no data path to the estimator. The FC's own fence uses the vision position, so it can't be the safety net.
2. *"Can 20 flights prove 95 %?"*
   No. Twenty clean flights give only an 89 % lower bound at 90 % confidence. Flights validate the simulation; the simulation carries the statistics.
3. *"Can you test against real jamming?"*
   Not as a private company. Indian rules restrict jammers to government and defence bodies. So we test with conducted (cabled) simulators and software injection, then do the final trials on a defence range with Zoid's antennas.

---

## C. Sources (new)

| Tag | Title | URL |
|---|---|---|
| T1 | ArduPilot documentation (SITL is part of the standard ArduPilot dev tooling; the specific camera-plugin page is NV) | https://ardupilot.org/dev/ |
| T2 | PIB / Ministry of Civil Aviation: Drone Rules 2021 and airspace map (green zone up to 400 ft / 120 m; yellow zone ATC permission; red zone Central Govt) | https://pib.gov.in/PressReleasePage.aspx?PRID=1757850 ; https://www.pib.gov.in/PressReleseDetailm.aspx?PRID=1749154 |
| T3 | ArduPilot Copter geofencing (fence acts on the vehicle's position estimate) | https://ardupilot.org/copter/docs/common-geofencing-landing-page.html |
| T4 | DoT advisory on use of jammers and boosters; Cabinet Secretariat jammer policy | https://dot.gov.in/sites/default/files/Advisory%20on%20use%20of%20jammer%20and%20booster.pdf?download=1 ; https://cabsec.gov.in/writereaddata/circular/policyonjammer/english/1_Upload_4143.pdf |
| E1 | Solà, arXiv:1711.02508 | https://arxiv.org/abs/1711.02508 |
| R23, R67 | See `sensor_plan.md` | |
| A7, B5 | See `round2_fc_integration.md` | |
| L1 | See `round3_integrity.md` | |
