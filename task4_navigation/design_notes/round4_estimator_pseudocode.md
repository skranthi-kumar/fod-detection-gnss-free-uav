# Round 4: Navigation Estimator Pseudocode (Task 4, part 4)

Prepared 2026-11-21. This is analysis to support the candidate's decisions, not submission text. It implements rounds 1–3 as settled.

> **Revision 2:** these sections are superseded by `round5_test_plan.md` Part A:
> - **visual-only homography front-end** (the IMU is used once, the rangefinder once), replacing the MSCKF-class VIO;
> - measurement in the clone's gravity-aligned heading frame;
> - **origin never moved** (companion sends position + d_OP);
> - error state **28** (b_r removed);
> - the Lua getter is NV.
>
> Affected sections: §1, §2, §3.1, §3.3, §3.4, §3.11–§3.13, §4, §5–§7.

**Tags:**
- **[S:x]** sourced (§9)
- **[P]** physics/math (`calcs/calcs_round4.py`)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED
- **⚑** = an inconsistency across rounds, flagged rather than silently resolved

**Round 3 corrections applied** (in `round3_rev2_and_industry.md` and `round3_integrity.md`):
1. Pad GNSS is used only if it agrees within 20 m with an independent check (survey and/or map-matched home anchors). Otherwise a spoof alarm, and the survey is used.
2. T15 arbitration consumes no contingency time.
3. B1 notes: Honeywell VAN was shown on an AW139/E170; Indian trial items are "reported"; company is **Zoid Technologies Private Limited**. The brief says Noida, while public listings give a Delhi address (flagged).

---

## 1. State, error state, frames

**Error-state Kalman filter (ES-EKF):** the filter carries a *nominal* state, integrated nonlinearly from the IMU, and a small *error* state δx with covariance P. Updates estimate δx, which is injected into the nominal state and then reset to zero. This keeps the linearisation accurate and handles attitude without quaternion-normalisation problems [S:E1].

**Frames:**
- **N**: local NED, origin at the validated pad (the same point sent to the FC as its EKF origin).
- **B**: body FRD, at the Epson IMU.
- **C**: main camera. Fixed extrinsic T_BC, including the pre-tilt.
- **M**: map frame, where p_M = p_N + m_j for satellite scene j.

**Quaternion convention:** Hamilton, q_NB rotates B to N [S:E1].

| Nominal state | Symbol | Dim | Error state | Dim |
|---|---|---|---|---|
| Position (N) | p | 3 | δp | 3 |
| Velocity (N) | v | 3 | δv | 3 |
| Attitude | q_NB | 4 | δθ (global angle error) | 3 |
| Gyro bias | b_g | 3 | δb_g | 3 |
| Accel bias | b_a | 3 | δb_a | 3 |
| Gyro g-sensitivity residual (per axis, (rad/s)/(m/s²)) | k_g | 3 | δk_g | 3 |
| Horizontal wind (N) ⚑ | w | 2 | δw | 2 |
| Map offsets, current and previous scene (horizontal) | m_j, m_{j−1} | 4 | δm | 4 |
| Active rangefinder bias | b_r | 1 | δb_r | 1 |
| VIO clone of (p, ψ) at the last VIO keyframe | c = (p_c, ψ_c) | 4 | δc | 4 |
| **Total** | | | **δx** | **29** [P] |

⚑ **Wind:** Round 1 listed wind only as a *candidate* state (#4). The settled water-gap budget (e_v 0.5 m/s via the rotor-drag model) needs it, so it is included here.

⚑ **Clone:** the VIO interface is a *relative pose*. Fusing it correctly needs a stochastically cloned pose (§3.3). This adds 4 states, not counted in round 2's summary.

**Standard ES-EKF form** [S:E1], used by reference below:
- Propagation: δx̂ ← 0, **P ← F P Fᵀ + G Q Gᵀ**
- Update: **K = P Hᵀ (H P Hᵀ + R)⁻¹**, δx̂ = K ν, **P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ** (Joseph form, for numerical safety)
- Then x ← x ⊕ δx̂ (with q ← q ⊗ Exp(δθ)), and the reset Jacobian G_r is applied to P [S:E1]

---

## 2. Noise and parameter table

| Item | Value | Source / tag |
|---|---|---|
| Gyro angular random walk (ARW) | 0.03 °/√h = **8.73e-6 rad/√s** | [S:R3], converted [P] |
| Accel velocity random walk (VRW) | 0.025 (m/s)/√h = **4.17e-4 (m/s)/√s** | [S:R3] [P] |
| Gyro bias instability | 0.8 °/h = 3.88e-6 rad/s | [S:R3] [P] |
| Accel bias instability | 12 µG = 1.18e-4 m/s² | [S:R3] [P] |
| Gyro bias random-walk density (Q) | **2.2e-7 rad/s/√s** (drift ≈ bias instability over 300 s) | [E], derived [P] |
| Accel bias random-walk density | 6.8e-6 m/s²/√s | [E] [P] |
| Gyro turn-on repeatability | 36 °/h (1.75e-4 rad/s). Removed by the static calibration, so P₀(b_g) ≈ (0.10 °/h)² after 5 min | [S:R3]; [P R1 C21] |
| Initial g-sensitivity prior | 18 (°/h)/G per axis (datasheet value), σ(k_g) = 30 % of that | [S:R3]; [E] |
| VIO relative-pose noise | σ_Δp = r·‖Δp‖ with r = 2 % (1–2 % range); σ_Δψ = 0.02° per keyframe | [E] (round 1 §3.2: r is an assumption) |
| Rangefinder noise | GRF-500 0.5 m (1σ); 1535 nm 1.0 m | [S:R23], [S:R25 vendor] |
| Rangefinder bias random walk | 0.01 m/√s | [E] |
| Barometer (relative) | 0.5 m; plus a weather drift state is *not* carried (bounded by fixes) | [S:R28] (DPS310 class; the FC's actual baro is NV) |
| DEM (COP-DEM, a DSM) | 2.4 m (1σ) bare ground; +10 m canopy class | [S:R69] [P] |
| Map-fix covariance | From the NLL head after calibration; floors σ_xy ≥ 5 m, σ_ψ ≥ 0.3° | [E] |
| Map-offset prior per scene | σ = 25 m (Cartosat-3 "<25 m RMSE", NV); process noise 0 within a scene; **re-inflated to 25 m on entering a new scene** | [S-summ:R68], [E] |
| Wind process noise | 0.05 (m/s)/√s | [E] |
| Drag model (water/VIO-invalid only) | Body-x/y specific force = −k_d·(v_air); k_d learned in the climb; noise ⇒ e_v ≈ 0.5 m/s | [S:R30] concept; values [E] |
| Gates and thresholds | T1 11.34 / 16.27 (3-dof (x,y,ψ) fixes; 9.21 / 13.82 for horizontal-only 2-dof fixes); T2 ρ ≤ 0.7 (distinctive ≤ 0.5); T3 500 m + class change; T4 min(3σ, 150 m); T15 d²_h > 9.21; levels 40 / 60 / 120 m (hysteresis 35 / 50); timers 1.6 / 2.6 / 5.4 km (from σ(L) = √(20² + (kL)²), k = √(r² + sin²0.5° + s²) ≈ 2.19 % at r = 2 %); reset threshold 5 m | Rounds 3 / 3-rev2 |
| Output mapping | posErr = 1.5·σ_h (clamp 100 m); quality = clamp(100(1 − σ_h/100), 1, 100) | Round 2 rev 2 |

---

## 3. Pseudocode modules

### 3.1 `preflight_init()`
```
function preflight_init(survey, map_pkg):
    # Static gyro calibration (5 min). Vertical axis: Earth rate Ω·sin(lat) is independent of yaw,
    # so no heading needed. Horizontal axes: Earth rate projected by heading → need the SURVEYED
    # AZIMUTH to separate bias from heading (0.5° azimuth error → 0.125 °/h) [P R1 §3.4]
    b_g, b_a, P0_bias := static_calibration(epson_stream, T=300 s)
    require σ(b_g) ≤ 0.15 °/h and ΔT_imu < 2 °C          # go/no-go #1

    # Origin: pad GNSS only if it agrees with an INDEPENDENT check (rev-2 rule).
    # Anti-jam ≠ anti-spoof.
    gnss := mean(GPS_RAW_INT over 60 s)
    if survey.available:
        if |gnss − survey.pad| ≤ 20 m: origin := survey.pad   # survey is still the reference
        else: raise SPOOF_ALARM; origin := survey.pad
    else:
        origin := gnss; origin_provisional := true            # to be confirmed by home anchors in the climb gate
    heading0 := survey.azimuth if survey.available else gross_heading(mag, dual_ant)  # σψ0 ≤ 0.5° target

    send SET_GPS_GLOBAL_ORIGIN(origin)                       # cannot be moved afterwards [S:A7]
    send MAV_CMD_DO_SET_HOME(origin)
    x := {p=0, v=0, q=q(roll,pitch from accel; yaw=heading0), b_g, b_a, k_g=0,
          w=0, m_j = 0 with σ 25 m, b_r = 0, clone=(0, heading0)}
    P := diag(P0)
    start TIMESYNC(1 Hz); start alive_counter(5 Hz)
    require matcher_selftest(pad_image, map_pkg) and both cameras streaming   # go/no-go #4, #5
    return x, P, origin_provisional
```

### 3.2 `imu_propagate()` (200 Hz)
```
function imu_propagate(x, P, ω_m, a_m, dt):
    # g-sensitivity: gyro error proportional to the change in specific force since calibration (1 G);
    # needed because cruise pitch of 20–40° raises body-z specific force by 6–31 % [P R1 C21]
    ω := ω_m − b_g − k_g ⊙ (a_m − a_cal)
    a := a_m − b_a
    x.p += x.v·dt + ½(R(q)·a + g)·dt²;  x.v += (R(q)·a + g)·dt;  x.q ⊗= Exp(ω·dt)
    F, G := error_state_jacobians(x, ω, a, dt)              # standard form [S:E1]; m, w, b_r, clone are constant
    P := F P Fᵀ + G Q Gᵀ
    history.push(t, x, P, ω_m, a_m)                         # 2 s ring buffer (400 entries) for delayed fixes
    alive_counter_source := t                               # the counter is incremented from THIS thread
    return x, P
```

### 3.3 `vio_update()` (≈20 Hz): stochastic cloning
**Choice:** state augmentation with a single pose clone, also called stochastic cloning: copy the pose at keyframe k into the state, together with its cross-covariances.

**Why:** VIO reports Δ(p, ψ) between keyframes. Treating that as an absolute or independent measurement without the clone would ignore the correlation between the two poses and double-count information [E; the standard construction in VIO literature, NV citation].

**Alternative rejected:** fusing VIO velocity as a direct measurement. It is simpler, but VIO velocity is itself filtered and time-correlated, and it discards the yaw increment [E].
```
function vio_update(x, P, Δp_B, Δψ, Σ_vio, valid):
    if not valid: return mark_vio_invalid()               # water / featureless → drag mode (below)
    # Measurement: z = (R_ψc⁻¹ (p − p_c), ψ − ψ_c), i.e. displacement in the clone's yaw frame
    z := (Δp_B, Δψ);  h(x) := (R(ψ_c)ᵀ (x.p − x.c.p), x.ψ − x.c.ψ)
    R := Σ_vio inflated to at least diag((r·|Δp|)², (0.02°)²)    # r = 2 %, the budget assumption
    ν := z − h(x); H := ∂h/∂δx (nonzero on δp, δθ_z, δc)
    standard_update(x, P, ν, H, R)
    reclone(x, P)                                           # c := (p, ψ); copy covariance rows and columns
    return x, P

function drag_update(x, P, a_m):                            # only when VIO is invalid
    z := a_m.xy;  h(x) := −k_d · (R(q)ᵀ (x.v − [x.w, 0])).xy
    standard_update(x, P, z − h(x), H, R=σ_drag²)           # tuned so e_v ≈ 0.5 m/s
```

### 3.4 `lrf_baro_update()` (10 Hz): scale, height, T5/T6
```
function lrf_baro_update(x, P, r1, r2, baro, dem):
    # T6: rangefinder vote (median over 2 s); spot sizes differ, so use 5 m, not 3.4 m [P R3]
    if |median(r1) − median(r2)| > 5 m for > 10 s: exclude the unit disagreeing with (baro − DEM)
    r := active_range (GRF-500 ≤ 400 m, else 1535 nm)
    tilt := angle(R(q)·(T_BL · ê_beam), down)               # MEASURED attitude, not the assumed pre-tilt
    # Height above the DSM surface at the beam footprint:
    z_agl := r·cos(tilt) − x.b_r
    h(x) := (−x.p_D) + h_origin − dem(x.p_N, x.p_E, ê_beam)
    R := σ_r² + σ_dem(class)²                                # 2.4 m bare / 10.3 m canopy
    gate: χ² with 1 dof at 99 % (6.63) → reject spikes at roof and canopy edges
    standard_update(x, P, z_agl − h(x), H, R)               # couples p_D with horizontal p through the DEM slope
    baro_update(x, P, z = baro_alt − baro_alt_origin, h = −x.p_D, R = 0.5²)
    # T5(a) scale check: v_VIO vs flow × h_LRF over a 10 s window
    integrity.T5.scale := |v_vio / (ω_flow · z_agl) − 1|    # > 3 % for > 10 s → DEGRADED
    integrity.T5.height := residual of the LRF update / sqrt(S)
```
⚑ **Rangefinder role:** round 1 D3 said the rangefinder enters *VIO* as a range update (the range-VIO idea [S:R60]). Here it is applied in the ES-EKF as a height-above-DSM update, *and* the VIO front-end gets r for its scale. If the VIO front-end also fuses r internally, **the companion double-uses the rangefinder**. **Pick one in implementation:** either VIO is range-aided and the ES-EKF skips the rangefinder update (using it only for T5/T6), or the reverse. Recommended: range-aided VIO only; the ES-EKF uses the rangefinder only for checks [E].

### 3.5 `map_fix_pipeline()` (0.1–1 Hz, GPU, non-blocking)
```
function map_fix_pipeline(img, t_img, x_hist, level):
    x_i, P_i := history.at(t_img)                           # the prior at IMAGE time
    # Rectify to nadir with the MEASURED camera attitude (wind changes pitch per leg)
    img_n := warp_to_nadir(img, R(q_i)·R_BC, z_agl_i)
    σ_h := sqrt(P_i.xx + P_i.yy)
    if σ_h ≤ 120 m and not retrieval_forced:                # local search window = 3σ
        tiles := map.tiles_within(x_i.p + m̂_j, radius = 3σ_h)
    else:
        tiles := map.retrieve_topk(dinov2(img_n), corridor, k=5)   # corridor retrieval
    matcher := lightglue if (deadline_ok and gpu_ok) else classical_orb_ransac   # bounded-time fallback (B3)
    cands := []
    for tile in tiles (by season-closest first):
        H, inliers := ransac_homography(matcher(img_n, tile))
        if inliers < N_min: continue
        (x_M, y_M, ψ) := decompose_similarity(H, tile.georef)
        Σ := calibrate(nll_head(img_n, tile), conformal_scale)       # floors 5 m / 0.3°
        cands.append({z_M=(x_M,y_M,ψ), Σ, score=inliers, cls=tile.class, scene=tile.scene})
    best, second := top2_by_score(cands, min_separation = 0.5·field_width)
    ρ := second.score / best.score  (0 if none)
    # Map-frame → true frame: subtract the scene offset (a state, uncertain)
    best.z := (best.z_M.xy − m̂[best.scene], best.z_M.ψ)
    return {fix=best, ρ, t_img, latency = now − t_img}
```

### 3.6 `hypothesis_manager()`
```
function hypothesis_manager(fix, x_i, P_i, state):
    if fix.latency > 2.0 s: drop                             # outside the OOSM buffer
    if fix.ρ > 0.7: drop                                     # T2 ambiguity
    ν, S := innovation(fix, x_i, P_i)                         # H includes δp_xy, δψ, and δm_scene
    dof := 3 if fix.has_yaw else 2                           # (x,y,ψ) fixes: 11.34/16.27; horizontal-only: 9.21/13.82
    d2 := νᵀ S⁻¹ ν;  d2h := horizontal part
    distinctive := fix.cls in DISTINCTIVE and fix.ρ ≤ 0.5

    if state.arbitration_open:                               # T15 in progress
        for k in {H1, H2}: w_k *= N(fix; p̂_k, S_k)
        normalise w; count diverse supporting fixes (T3 rule) per hypothesis
        if max(w) > 0.95 and supporters(argmax) ≥ 2: resolve(argmax)   # winner applied as a reset
        elif elapsed > 90 s or dist > 1.6 km: hand both to particle_filter_reacquire()
        return

    if distinctive and d2h > 9.21:                           # T15: don't accept, don't reject
        open_hypothesis(H2 = fix, H1 = current); request(SOURCE_SET_2); return

    if d2 > chi2(0.99, dof): reject; if d2 > chi2(0.999, dof): hard_rejects += 1; return   # T1
    need_diversity := σ_h(P_i) > 40 m or since_reset
    if need_diversity:                                       # T3
        pending.add(fix)
        if not exists pair in pending with along-track sep ≥ max(500 m, 3·period)
               and class change and VIO-relative d² ≤ 9.21: return
    Δ := predicted_correction(fix, P_i)
    if |Δ| > min(3·σ_h, 150 m): reject → flag T4; return      # larger only via the particle filter
    apply_fix_at_image_time(fix)
    if |Δ| > 5 m: reset_counter += 1                          # FC EKF3 hard-resets NE; PosControl shifts targets [S:B4,B5]
```
**No oscillation:** a hypothesis is opened only by a *distinctive* conflict. Weights accumulate multiplicatively (they are not re-decided per fix). Resolution needs w > 0.95 **and** ≥2 diverse supporters. Only one arbitration can be open at a time, and the loser is deleted [E].

### 3.7 `apply_fix_at_image_time()`
```
function apply_fix_at_image_time(fix):
    k := history.index(fix.t_img)
    x_k, P_k := history[k]
    standard_update(x_k, P_k, ν(fix, x_k), H, fix.Σ)          # update where the image was taken
    for j in k+1 .. now:                                      # re-propagate with stored IMU samples
        x_j, P_j := imu_propagate(x_{j−1}, P_{j−1}, history[j].ω_m, history[j].a_m, dt)
        (re-apply any VIO / LRF updates stored in the buffer after t_img, in order)
    replace the history tail; x, P := latest
```
**Cost:** a 1 s rewind is 200 propagation steps of a 29-state covariance, about 24 MFLOP [P], under 5 ms on the CPU [E, NV].

### 3.8 `particle_filter_reacquire()`
```
function particle_filter_reacquire(x, P, hyps=None):
    N := 2000                                                # [E]
    init particles over (corridor ∩ 3σ ellipse) ∪ hyps, uniform in ψ ± 3σψ
    loop at matcher rate, within the ladder time box:
        propagate each particle with VIO Δpose (+ noise r·|Δp|)
        fixes := map_fix_pipeline(img, retrieval_forced=true)          # top-5 tiles
        for each particle i: w_i *= Σ_f exp(−½ dᵢ,f²) · prior(class_f)   # likelihood of the fixes at that particle
        resample (systematic) when N_eff < N/2
        cluster := highest-weight mode (radius 50 m)
        if cluster.weight > 0.9 and diverse_fixes_in(cluster) ≥ 3:
            x.p_xy, P_xy := cluster.mean, cluster.cov (inflated ×1.5)
            send_fix_to_fc()   # set 2: MAV_CMD_EXTERNAL_POSITION_ESTIMATE; set 1: reset_counter
            return CONVERGED
    return NOT_CONVERGED
```

### 3.9 `integrity_monitor()` (10 Hz)
```
function integrity_monitor():
    σ_h := sqrt(P.xx + P.yy)
    NIS̄ := mean(NIS of the last N=5 accepted fixes)          # band [1.25, 5.50]
    σ_adj := σ_h · max(1, sqrt(NIS̄/3))
    PL95 := 2.45·σ_adj + 0.01·L_since_fix                      # Δr = 1 %
    if arbitration_open: PL95 := max(PL95, |p̂1 − p̂2| + 2.45·max σ)
    soft := T5 ∨ T6 ∨ (NIS̄ > 5.50) ∨ T12_matcher ∨ (L_since_fix > 1.6 km)
    hard := T4 ∨ T8 ∨ (hard_rejects ≥ 2) ∨ arbitration_open ∨ vio_invalid ∨ (L_since_fix > 2.6 km)
    lost := σ_adj > 120 ∨ L_since_fix > 5.4 km ∨ both_cameras_failed ∨ pf_not_converged
    level := hysteresis(prev_level,
        NOMINAL    if σ_adj ≤ 40 and not soft and not hard,
        DEGRADED   if σ_adj ≤ 60 and not hard,
        UNRELIABLE if σ_adj ≤ 120,
        LOST       if lost,
        exits: DEGRADED→NOMINAL at σ_adj ≤ 35 after 2 accepted fixes and NIS̄ in band;
               UNRELIABLE→DEGRADED at σ_adj ≤ 50 and no hypothesis open)
    T9: gnss_residual(GPS_RAW_INT, x)    # log and alarm only; never fused
    T13: mag_gross_check(); T14: M(t) := T_end − t − (d_ret/v_ret + T_desc + T_landres)
    return level, PL95
```

### 3.10 `response_ladder()` (10 Hz)
```
function response_ladder(level, M):
    if M < 0: goto LAND_SAFE
    if M < 60 s and state ∉ {ABORT_RETRACE, LOST_DR_HOME, LAND_SAFE}: goto ABORT_RETRACE
    switch state:
      NOMINAL_CRUISE:    if level ≥ DEGRADED: state := DEGRADED_CONTINUE
      DEGRADED_CONTINUE: matcher_rate := 1 Hz
                         if arbitration_open: state := HYPOTHESIS_ARBITRATION     # no reserve spent
                         elif level == UNRELIABLE: enter_set2(); state := REACQ_TURN
                         elif level == NOMINAL: state := NOMINAL_CRUISE
      HYPOTHESIS_ARBITRATION: enter_set2()                    # continue on track; no manoeuvre
                         on resolved: leave_set2_if(σ_h ≤ 50); state := DEGRADED_CONTINUE
                         on timeout:  state := REACQ_TURN
      REACQ_TURN:        if anchor within ±30° and M ≥ 30 s: GUIDED to anchor (≤30 s)
                         on fix accepted: state := DEGRADED_CONTINUE; else: REACQ_CLIMB
      REACQ_CLIMB:       if M ≥ 33 s: GUIDED alt 400 m (1535 nm LRF primary)
                         on fix: DEGRADED_CONTINUE; else: REACQ_LOITER_PF
      REACQ_LOITER_PF:   if M ≥ box: LOITER; particle_filter_reacquire()
                         CONVERGED → DEGRADED_CONTINUE; else → ABORT_RETRACE
      ABORT_RETRACE:     upload the reversed remaining path; AUTO; match against outbound keyframes
                         if level == LOST and no fix: LOST_DR_HOME; at home: LAND_SAFE
      LOST_DR_HOME:      GUIDED velocity on the reciprocal track (refresh < 3 s [S:A9]); keep matching
      LAND_SAFE:         MAV_CMD_NAV_LAND at the nearest planned safe area within reach
    # COMPANION_DEAD is owned by the FC Lua watchdog, not this function

function enter_set2():                                        # rev-2 rule: no degraded positions for ~1 s first
    stop_position_in_odometry(1 s); PARAM_SET(VISO_VEL_M_NSE, vio_valid ? 0.5 : 1.0)
    send MAV_CMD_SET_EKF_SOURCE_SET(2)
```

### 3.11 `fc_output()` (30 Hz)
```
function fc_output(x, P, level):
    σ_h := sqrt(P.xx + P.yy); σψ := sqrt(P.ψψ)
    msg := ODOMETRY(frame_id=MAV_FRAME_LOCAL_FRD, child_frame_id=MAV_FRAME_BODY_FRD,
                    time_usec = t_now (state propagated to send time),
                    x,y,z = x.p,  q = x.q,  vx,vy,vz = R(q)ᵀ x.v,
                    pose_covariance[0] = [6] = (1.5·σ_h)²/2, [11] = 0,     # posErr = 1.5σ_h [S:B13]
                    pose_covariance[15],[18] = roll/pitch var, [20] = (1.5·σψ)²,
                    reset_counter, quality = (level==LOST and not vio_valid) ? −1
                                              : clamp(round(100(1−σ_h/100)), 1, 100))
    send msg                                                 # velocity trust is set by VISO_VEL_M_NSE, not covariance
    every 0.1 s: send DISTANCE_SENSOR(active LRF)
    every 0.2 s: send alive_counter (incremented by the IMU-propagation thread)
```

### 3.12 `lua_watchdog()` (FC side, 10 Hz)
```
function lua_watchdog():                                     # uses only verified bindings [S:L1]
    if not visual_odom:healthy() for > 1 s: gcs:send_text(4, "ExtNav stale")
    if not visual_odom:healthy() for > 3 s: dead()
    if ahrs:get_posvelyaw_source_set() == 0 (set 1):
        posRatio := ahrs:get_variances() position term     # sqrt test ratio [S:L2]; return order NV
        if posRatio ≥ 1 for ≥ 2 s and |ahrs:get_velocity_NED()| > 5: dead()   # frozen position
    if alive_counter (mavlink:receive_chan, registered msg) unchanged for 2 s: dead()
function dead(): ahrs:set_posvelyaw_source_set(2) → (set 3) ; gcs:send_text(2, "Companion dead")
                 # EKF3 loses aiding → FS_EKF_ACTION=1 (Land) [S:F1]
```

### 3.13 `main_loop()`
```
thread RT0 (isolated core): read Epson @200 Hz → imu_propagate → history; fc_output @30 Hz; alive counter
thread VIO (2–3 cores):     camera @20 Hz (HW-triggered) → front-end → vio_update (or drag_update)
thread GEO (GPU, low prio): every 1–10 s (rate set by level): map_fix_pipeline → hypothesis_manager
                            (never blocks RT0; uses "latest image"; drops if latency > 2 s)
thread SENS @10 Hz:         lrf_baro_update; integrity_monitor; response_ladder
thread COMMS:               TIMESYNC 1 Hz; FC telemetry in (EKF_STATUS_REPORT, GPS_RAW_INT, ATTITUDE)
lock discipline: GEO/VIO/SENS post measurements to a time-ordered queue; RT0 applies them
                 (delayed ones via apply_fix_at_image_time), so only one thread mutates (x, P)
```

---

## 4. Worked trace: one delayed map fix

All numbers are from `calcs/calcs_round4.py` [P].

1. **t_img = 1000.000 s**, an image is captured. The prior at that time:
   - p = (5200, 300) m N/E;
   - σ_h = 45 m (per-axis 31.8 m), so DEGRADED; 1.9 km since the last fix;
   - m̂_j = (12, −4) m with σ_m = 10 m.
2. **t = 1001.000 s**, the matcher returns 1.0 s late:
   - **Map-frame fix** z_M = (5238, 290); after subtracting m̂: z = (5226, 294); fix σ = 12 m; ρ = 0.45 (a village tile, distinctive).
   - **Innovation** ν = (26, −6) m. Per-axis S = 31.8² + 12² + 10² = 1 255 m² (σ_S = 35.4 m). **Horizontal part d²_h = 0.57.** The fix carries yaw, so T1 uses the **3-dof** gate (11.34): d² = 0.57 + d²_ψ. With a typical yaw innovation (d²_ψ ≈ 1), d² ≈ 1.6, which passes. The T15 test uses the horizontal part against the **2-dof** 9.21, so there is no conflict.
   - **T3** applies (σ_h > 40 m). A distinctive junction candidate 620 m earlier is consistent with the VIO displacement, so the pair passes.
   - **Correction** = K·ν with K = 1011/1255 = 0.806, giving (20.9, −4.8) m, **‖Δ‖ = 21.5 m** < min(3σ = 95, 150), so T4 passes.
3. **Rewind** to t_img: update, then re-propagate 200 IMU samples (1.0 s).
   - Posterior per-axis σ = √(1011 × (1 − 0.806)) = 14.0 m, so **σ_h = 19.8 m**.
   - Simplification: the m and ψ coupling in K is omitted in this hand calculation.
4. **Reset:** ‖Δ‖ = 21.5 m > 5 m, so `reset_counter` += 1. EKF3 resets NE and PosControl shifts its targets (no lurch) [S:B4, B5].
5. **`ODOMETRY` sent at t = 1001.0 s** (propagated, heading north at 18 m/s):
   - position ≈ (5238.9, 295.2) m;
   - `pose_covariance[0] = [6] = (1.5 × 19.8)²/2 = 442 m²`, [11] = 0, so **posErr = 29.7 m**;
   - [20] = (1.5 × 0.5°)² = **1.71e-4 rad²**;
   - **quality = 80**.
6. **Level:** σ_adj = 19.8 m ≤ 35 m is the first of the 2 qualifying fixes, so it stays DEGRADED until the next accepted fix (hysteresis).

---

## 5. Compute note (Orin NX; NV unless measured)

| Module | Rate | Rough cost | Basis |
|---|---|---|---|
| `imu_propagate` (29-state) | 200 Hz | about 24 MFLOP/s, <1 % of one A78 core | [P] 4n³ per step |
| `apply_fix_at_image_time` (1 s rewind) | ≤1 Hz | about 24 MFLOP burst, <5 ms | [P], [E] |
| VIO front-end + `vio_update` | 20 Hz | 10–20 ms per frame on 2–3 cores | NV (MSCKF-class) |
| `map_fix_pipeline` with LightGlue | 0.1–1 Hz | 100–300 ms per tile on GPU; 5 tiles ≤1.5 s | NV, bench |
| Classical fallback (ORB + RANSAC) | on deadline miss | 20–50 ms on CPU | NV |
| DINOv2 retrieval | on demand | 50–200 ms on GPU | NV |
| Particle filter (2 000 particles) | ≤1 Hz | negligible; dominated by matcher calls | [E] |
| Integrity + ladder + output | 10–30 Hz | negligible | [E] |

---

## 6. Assumptions, ⚑ flags and NV items

| # | Item |
|---|---|
| ⚑1 | Wind state added: needed by the drag model for the settled water-gap budget |
| ⚑2 | Clone state added (+4) for correct relative-pose fusion |
| ⚑3 | **Rangefinder double-use risk:** range-aided VIO *and* an ES-EKF rangefinder update. Pick one (recommended: VIO only, ES-EKF checks only) |
| 4 | r = 1–2 % (VIO residual drift) is an assumption |
| 5 | Bias random-walk densities are derived from bias instability over 300 s [E]; tune in replay |
| 6 | The FC baro model and how its data reaches the companion (message choice NV) |
| 7 | Copter mode numbers (except RTL = 6); `get_variances` Lua return order; alive-counter message type |
| 8 | All GPU timings |
| 9 | Stochastic-cloning citation (standard VIO construction; not fetched) |

---

## 7. Likely interviewer questions

**ES-EKF and state**
1. *"Why error-state?"*
   The error stays small and near zero-mean, so the linearisation is accurate. Attitude error is a minimal 3-vector (no quaternion constraint in the covariance). And the IMU-rate nominal integration is decoupled from the slower updates [S:E1].
2. *"Why is wind in your state?"*
   Over water, VIO fails and velocity comes from the rotor-drag model, which measures *air*-relative velocity. Without wind, ground velocity is unobservable. The water-gap budget assumes about 0.5 m/s velocity error.
3. *"Why estimate g-sensitivity?"*
   At 20–40° cruise pitch the body-z specific force rises 6–31 %. At 18 (°/h)/G that is up to 5.5 °/h of gyro error, larger than the 0.8 °/h bias instability.

**VIO update**
1. *"Why clone the pose instead of fusing VIO velocity?"*
   VIO gives a *relative* pose. Without the clone you'd treat correlated estimates as independent and double-count. Velocity fusion also throws away the yaw increment.
2. *"Where does scale come from?"*
   The rangefinder. We use it in one place only, to avoid double use. Camera-only scale is unobservable in constant-velocity cruise [S:R60].

**Delayed fix**
1. *"Your fix is 1 s late. What happens?"*
   We rewind to the image time using a 2 s buffer, update there, and re-propagate 200 IMU samples (about 24 MFLOP, under 5 ms). The FC only ever sees a current-time state.
2. *"Why not just apply it now with a larger covariance?"*
   1 s of latency is 18 m of motion at 18 m/s. Inflating R throws information away, and applying a stale measurement at the current time biases the estimate along-track.

**Hypothesis manager / T15**
1. *"How does T15 avoid flip-flopping?"*
   Only a distinctive conflict opens a hypothesis. Weights accumulate multiplicatively. Resolution needs w > 0.95 **and** two spatially diverse supporting fixes. Only one arbitration is open at a time, the loser is deleted, and a 90 s time box hands the case to the particle filter.
2. *"Why not just reject a fix that fails the gate?"*
   After a wrong lock, the *true* distinctive fix sits near the gate. It would be rejected 60 % of the time [P], which locks in the error.

**Output to the FC**
1. *"Why is z variance zero in `ODOMETRY`?"*
   ArduPilot computes one position error √([0] + [6] + [11]) [S:B13]. Any large z variance would swamp the horizontal error and hit the 100 m clamp. EKF3 takes height from the barometer anyway.

---

## 8. Sources

| Tag | Title | URL |
|---|---|---|
| E1 | Solà, "Quaternion kinematics for the error-state Kalman filter", arXiv:1711.02508 (2017) | https://arxiv.org/abs/1711.02508 |
| R3 | Epson M-G370PDS0 brief sheet (ARW 0.03 °/√h, VRW 0.025 (m/s)/√h, BI 0.8 °/h, 12 µG, repeatability 36 °/h, 18 (°/h)/G) | https://www.epsondevice.com/sensing/en/pdf/m-g370pds0_briefsheet_e_rev20230630.pdf |
| R23, R25, R28, R30, R60, R68, R69 | See `sensor_plan.md` §9 | |
| A7, A9, B4, B5, B13 | See `round2_fc_integration.md` §9 | |
| L1, L2, F1 | See `round3_integrity.md` / `round3_rev2_and_industry.md` | |
