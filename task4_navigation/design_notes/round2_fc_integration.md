# Round 2: How the Estimate Reaches the Flight Controller and Is Used (Task 4, part 2)

Prepared 2026-11-21 (revision 2, after a source-level review). This is analysis to support the candidate's decisions, not submission text.

**Revision 2 changes:**
1. **Bug fixed:** ArduPilot computes `posErr = sqrtf(pose_covariance[0] + pose_covariance[6] + pose_covariance[11])` [S:B13]. The earlier "z variance = 1e4 m²" therefore forced every sample to the 100 m clamp. z variance is now ≈0, and the horizontal share sits in [0] and [6].
2. **`ODOMETRY` velocity *is* fused,** with its error fixed at `VISO_VEL_M_NSE`, and `velocity_covariance` is ignored [S:B13]. The value is now set deliberately and changed in flight in degraded mode.
3. **Closed:** the `reset_counter` → `posReset` chain (open risk #1) and the velocity question (open risk #3).
4. **The map-offset residual is widened to 6–15 m,** with a per-scene caveat.
5. **De-tilting uses measured pitch,** stated explicitly.

**Tags:**
- **[S:x]** sourced (see §9)
- **[P]** physics/math (`calcs/calcs_round2.py`)
- **[E]** engineering judgment
- **NV** = NOT VERIFIED

"Source" means ArduPilot or PX4 master-branch code, or official docs, read on 2026-11-21. Version 4.7 specifically could not be pinned for every item (NV).

**Terms used throughout:**
- **EKF3**: ArduPilot's extended Kalman filter.
- **ExternalNav**: EKF3's name for position, velocity or yaw supplied by a companion computer.
- **Source set**: a named group of sensor choices that EKF3 can switch between in flight.
- **OOSM**: out-of-sequence measurement, a measurement that arrives after newer data has already been processed.

---

## 0. Findings that shape this round (all verified in source)

1. **`reset_counter` triggers a hard position reset in EKF3, and the position controller absorbs it.**
   - When the counter changes, ArduPilot stamps a reset time [S:B2]. EKF3 then calls `ResetPositionNE(...)` when `extNav.dataDelayed.posReset` is set [S:B4].
   - Copter's `AC_PosControl::NE_handle_ekf_reset()` shifts its position *and* velocity targets by the reset delta, "to maintain the current position error" [S:B5].
   - **Result: a 60 m map-fix jump does not cause a 60 m step command.**
   - **Chain confirmed:** `writeExtNavData()` in `AP_NavEKF3_Measurements.cpp` sets `posReset = true` when the reset timestamp changes [S:B13].
2. **`MAV_CMD_EXTERNAL_POSITION_ESTIMATE` (43003) cannot carry normal-cruise fixes.**
   - EKF3's `setLatLng` returns without acting unless position aiding has been absent for `deadReckonDeclare_ms`. When it does act, it *hard-resets* the NE position, using the stated accuracy as the new variance [S:B4, B6].
   - So it is ignored while ExternalNav position is being fused. It is only useful in a velocity-only degraded mode (source set 2, below).
3. **ArduPilot collapses covariance and imposes floors.**
   - The `ODOMETRY` handler computes **posErr = √([0] + [6] + [11])**, so *vertical variance counts toward horizontal error* [S:B13].
   - Position and angle errors are then clamped: `constrain_float(posErr, VISO_POS_M_NSE, 100)` and `constrain_float(angErr, VISO_YAW_M_NSE, 1.5)` [S:B2].
   - **The default `VISO_YAW_M_NSE` is 0.2 rad = 11.5°** [S:B3], 20 times the 0.57° heading tolerance. It must be lowered to its minimum, 0.05 rad (2.9°) [S:B3]. See §4.3 for why the floor is still acceptable.
4. **Quality-gated samples still keep the link "healthy".** Samples below `VISO_QUAL_MIN` are not sent to the EKF, but they still update `_last_update_ms` [S:B2]. So sending `quality = -1` makes EKF3 stop fusing without raising an "ExternalNav lost" health flag (a round 3 risk).
5. **EKF origin:** ArduPilot documents `SET_GPS_GLOBAL_ORIGIN`, and "once set the EKF origin cannot be moved" [S:A7]. MAVLink marks that message superseded by `MAV_CMD_DO_SET_GLOBAL_ORIGIN` (611, sent in `COMMAND_INT`) [S:B1]. ArduPilot's support for 611 is NV.

---

## 1. Interface specification (ArduPilot 4.7 primary)

| Message / command | Direction | Rate | Frame | Key fields and what goes in them | Source | Purpose |
|---|---|---|---|---|---|---|
| `ODOMETRY` (331) | Companion → FC | **30 Hz** (ArduPilot needs ≥4 Hz) | `frame_id = MAV_FRAME_LOCAL_FRD` (20); `child_frame_id = MAV_FRAME_BODY_FRD` (12) | `time_usec` = state time (synced, §4.5). `x, y, z` [m] = position relative to the EKF origin (z sent, but EKF3 ignores it: `POSZ` = Baro). `q` = attitude. `vx, vy, vz` [m/s] in the child (body) frame. `pose_covariance[21]`: [0], [6] = (1.5·σ_h)²/2 each, **[11] = 0** (it would otherwise poison posErr, §4.3); [15], [18], [20] = roll, pitch, yaw variance. `velocity_covariance` is **ignored**: ArduPilot fuses the velocity, rotated body→NED, with error = `VISO_VEL_M_NSE` [S:B13]. `reset_counter` incremented on accepted jumps >5 m (§4.4). `quality` −1…100 (§4.3) | [S:A5, A6, B2] | Main navigation stream |
| `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` (43003) in `COMMAND_INT` | Companion → FC | Event (only in source set 2) | `MAV_FRAME_GLOBAL`; altitude **must be NaN** or it is denied | p1 = transmission time [s]; p2 = processing time [s], subtracted from the timestamp; p3 = 1σ accuracy [m]; x/y = lat/lon | [S:B1, B6] | Absolute fix while the FC is dead-reckoning on velocity |
| `DISTANCE_SENSOR` (132) | Companion → FC | 10 Hz | Orientation `MAV_SENSOR_ROTATION_PITCH_270` (Down, the value for `RNGFND1_ORIENT = 25`) | `current_distance` [cm], `min_distance`, `max_distance`, `covariance` [cm²] ("Max standard deviation is 6cm. UINT8_MAX if unknown") | [S:A5, B7] | Terrain following and landing only (not EKF height) |
| `SET_GPS_GLOBAL_ORIGIN` (48) | Companion → FC | Once, pre-arm | WGS84 | `latitude`, `longitude` [degE7]; `altitude` [mm AMSL]; `time_usec` | [S:A7, B1] | EKF origin = surveyed pad |
| `MAV_CMD_DO_SET_HOME` (179) in `COMMAND_INT` | Companion → FC | Once, pre-arm | WGS84 | p1 = 0 (use specified); p5/p6 = lat/lon ×1e7; p7 = altitude [m] | [S:A7] | Home = surveyed pad |
| `TIMESYNC` (111) | Both ways | 1 Hz | — | `tc1`, `ts1` [ns]; round-trip offset estimate | [S:B1, B8] | Clock alignment (§4.5) |
| `MAV_CMD_SET_EKF_SOURCE_SET` (42007) | Companion → FC | Event | — | p1 = source set 1–3 | [S-summ:B1b] | Degraded-mode switching (§4.6) |
| `MAV_CMD_DO_SET_MODE` (176) in `COMMAND_LONG` | Companion → FC | Event | — | p1 = 1 (custom mode); p2 = mode number (RTL = 6 verified; others NV) | [S:A8] | Round 3 response ladder |
| `SET_POSITION_TARGET_GLOBAL_INT` | Companion → FC | 1–10 Hz when in GUIDED | `MAV_FRAME_GLOBAL_*` | lat/lon/alt targets; velocity commands time out "after 3 seconds" | [S:A9] | Companion-owned manoeuvres (retrace, re-acquisition climb) |
| `MISSION_ITEM_INT` (mission protocol) | Companion/GCS → FC | Pre-flight; possibly in flight | WGS84 | waypoints in **true WGS84** (§4.2) | MAVLink common (field details NV) | AUTO mission |
| `EKF_STATUS_REPORT` (193) | FC → companion | 5 Hz | — | `flags`; velocity, horizontal-position, vertical-position, compass and terrain variances | [S:B1b] | FC health for integrity (round 3) |
| `GPS_RAW_INT` (24) | FC → companion | 5 Hz | WGS84 | position, fix type, satellites, `yaw` | [S:A5] | Spoof monitor only (§4.7) |
| `ATTITUDE`, `LOCAL_POSITION_NED`, `GLOBAL_POSITION_INT`, `HEARTBEAT`, `STATUSTEXT` | FC → companion | 10–50 Hz / 1 Hz | — | FC attitude, position estimate, mode; text such as "EKF3 IMU%u stopped aiding" [S:B6] | MAVLink common (names standard; rates [E]) | Monitoring only. **Never fused back** (D2 rule) |

---

## 2. ArduPilot parameter table

| Parameter | Value | Reason | Source |
|---|---|---|---|
| `VISO_TYPE` | **1** (MAVLink) | Companion sends `ODOMETRY` | [S:B3] `@Values: 0:None,1:MAVLink,2:IntelT265,3:VOXL` |
| `VISO_POS_X/Y/Z` | **0** | The companion reports the pose of the vehicle body origin (IMU lever arms handled on the companion) | [S:A10] semantics; choice [E] |
| `VISO_DELAY_MS` | **measured transport latency, ≈10–20 ms** (range 0–250, default 10) | The companion already propagates to send time, so only the link latency remains (§4.5) | [S:B3] |
| `VISO_POS_M_NSE` | **1.0 m** (range 0.1–10, default 0.2) | A floor only; the companion's σ is normally 5–60 m | [S:B3]; value [E] |
| `VISO_YAW_M_NSE` | **0.05 rad** (the minimum; default 0.2) | The default floor of 11.5° would make FC yaw tracking very loose | [S:B3] |
| `VISO_VEL_M_NSE` | **0.25 m/s** in cruise (default 0.1; range 0.05–5); raised to **≈0.5–1.0 m/s via `PARAM_SET` when the companion degrades** | This is the *only* velocity trust ArduPilot uses (covariance ignored). 0.25 m/s matches the VIO velocity accuracy expected at 300 m [E]. It is read per sample, so in-flight changes take effect immediately | [S:B3, B13]; values [E] |
| `VISO_QUAL_MIN` | **1** (range −1…100, default 0; test is `>=`) | Drops "unknown" (0) and "failed" (−1). This is the companion's kill switch | [S:B2, B3] |
| `EK3_SRC1_POSXY` / `VELXY` / `POSZ` / `VELZ` / `YAW` | **6 / 6 / 1 / 0 / 6** (ExtNav / ExtNav / Baro / None / ExtNav) | Cruise. Vertical comes only from baro (no double use of z) | [S:B9] value lists |
| `EK3_SRC2_*` | **0 / 6 / 1 / 0 / 6** | Degraded: companion velocity + yaw only; absolute fixes via 43003 | [S:B9]; design [E] |
| `EK3_SRC3_*` | **0 / 0 / 1 / 0 / 1** (yaw = Compass) | Companion dead: FC IMU + baro + compass, no horizontal aiding, so the EKF failsafe path follows | [S:B9]; design [E] |
| `EK3_SRC_OPTIONS` | **0** | Don't fuse all velocities (bit 0); per-core sources (bit 3) not wanted | [S:B9] |
| `RCx_OPTION` (one channel) | **90** (EKF source set) | Pilot or test override | [S:A11] |
| `COMPASS_ENABLE` | 1 | Keep it logged and available | [S:B10] |
| `COMPASS_USE` | **1** | Needed for the source-set-3 fallback. In sets 1 and 2 yaw = ExtNav, so the compass should not be fused (**NV: confirm in SITL**) | [S:B10]; [E] |
| `RNGFND1_TYPE` | **10** (MAVLink) | Companion forwards `DISTANCE_SENSOR` | [S:B7] |
| `RNGFND1_ORIENT` | **25** (Down) | Down-facing | [S:B7] |
| `RNGFND1_MIN` / `RNGFND1_MAX` | **0.2 / 500** (metres) | GRF-500 span; `MIN`/`MAX` are in metres in master | [S:B7], [S:R23] |
| `FS_EKF_ACTION` | **1** (Land if the current mode needs position) | Last-resort FC failsafe; round 3's companion ladder acts first | [S:B11] |
| `FS_EKF_THRESH` | **0.8** (Default) | Standard variance threshold | [S:B11] |
| GNSS: `GPS1_TYPE` | leave enabled (autodetect) | Logged and streamed as a spoof monitor; excluded because **no source set uses 3 (GPS) for any axis** | design [E]; value semantics NV |
| `AHRS_GPS_USE` (DCM fallback) | **0** if the parameter exists | Stop the backup AHRS (DCM) using spoofable GNSS | **NV** (name and semantics) |
| `SERIALx_PROTOCOL` (companion port) | MAVLink2 | Telemetry link to the companion | NV (value) |
| `SCR_ENABLE` (Lua) | 1 | Run the FC-side watchdog script (§4.6) | NV (name); the Lua API is verified [S:B12] |

---

## 3. Pre-flight and in-flight sequence

```mermaid
sequenceDiagram
  autonumber
  participant OP as Operator/GCS
  participant CC as Companion (Orin NX)
  participant FC as ArduPilot EKF3
  participant GN as GNSS rx
  OP->>CC: Load corridor map, mission (WGS84), surveyed pad lat/lon/alt + azimuth
  CC->>FC: TIMESYNC (1 Hz, continuous)
  Note over CC: Epson IMU static bias calibration, 5 min (vertical axis: no heading needed; horizontal axes: use the surveyed azimuth) [P R1 §3.4]
  CC->>FC: SET_GPS_GLOBAL_ORIGIN (surveyed pad)  [once; cannot be moved]
  CC->>FC: MAV_CMD_DO_SET_HOME (COMMAND_INT, surveyed pad)
  GN-->>FC: raw fixes (not fused)
  FC-->>CC: GPS_RAW_INT → spoof check vs surveyed pad (alarm hook)
  CC->>FC: ODOMETRY 30 Hz (pos 0,0; yaw = surveyed azimuth; quality≥1)
  FC-->>CC: EKF_STATUS_REPORT (5 Hz) → wait for ExtNav aligned
  OP->>FC: Arm, AUTO (take-off item)
  Note over CC,FC: Spiral climb over home to 300 m AGL
  CC->>CC: Level camera home-anchor images; map matches → estimate map offset m and refine heading
  CC->>FC: ODOMETRY continuous; reset_counter++ only if accepted correction >5 m
  CC->>FC: DISTANCE_SENSOR 10 Hz (forwarded LRF)
  Note over FC: AUTO leg 1 (WPNav on EKF3 position)
  loop Cruise
    CC->>CC: VIO 20 Hz; matcher 0.2–1 Hz; hypothesis manager; OOSM update at image time
    CC->>FC: ODOMETRY 30 Hz (inflated cov, quality)
    alt accepted fix moves estimate > 5 m
      CC->>FC: ODOMETRY with reset_counter+1 → EKF3 ResetPositionNE → PosControl shifts target (no lurch)
    end
    FC-->>CC: EKF_STATUS_REPORT, ATTITUDE, GPS_RAW_INT (monitor only)
  end
  Note over CC,FC: Far waypoint → return leg retraces outbound (AUTO, reversed waypoints); outbound keyframes used for matching
  alt Degraded (round 3 decides)
    CC->>FC: MAV_CMD_SET_EKF_SOURCE_SET 2 (velocity+yaw only)
    CC->>FC: MAV_CMD_EXTERNAL_POSITION_ESTIMATE on confirmed fixes
  end
  Note over CC,FC: Approach: home-anchor matching with the level camera; LAND item
  CC->>FC: DISTANCE_SENSOR for final descent
```

---

## 4. Design notes

### 4.1 Absolute-fix delivery: choice of mechanism

| Option | How it works | Pros | Cons | Evidence |
|---|---|---|---|---|
| **A. In-stream jump with `reset_counter`** | Companion applies the fix internally; if its estimate moves >5 m, it increments `reset_counter` | EKF3 hard-resets NE; PosControl keeps the position error, so no lurch | Relies on the counter → `posReset` link (partly NV) | [S:B2, B4, B5] |
| B. `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` | A separate absolute fix command | Clean semantics; processing-time compensation built in | **Ignored unless dead-reckoning** (`deadReckonDeclare_ms`), so useless while ExtNav position is fused | [S:B4, B6] |
| C. Smoothed correction (no reset) | Blend the jump over T s | No discontinuity | Looks like fake velocity: 60 m over 10 s = **6 m/s (33 % of cruise)**; over 2 s = 30 m/s [P]; may also trip EKF3 innovation gates (gate details NV) | [P] |
| D. Hybrid: small corrections in-stream, large ones by reset | ≤5 m flows normally; >5 m → `reset_counter` | Best of A and C | One threshold to tune | [E] |

**Choice: D** (A for jumps >5 m), with B kept for source set 2 only.

**Rationale:** the ArduPilot code path is designed for exactly this case. The `reset_counter` description in MAVLink says it is "designed to be used when e.g an external SLAM system detects a loop-closure and the estimate jumps" [S:A5]. The position controller then preserves the error instead of commanding a step [S:B5].

### 4.2 Coordinate frames and origin

- **Frames:**
  - The companion's internal frame is a local NED frame anchored at the **surveyed pad**, the same WGS84 point sent as the FC's EKF origin. Both filters therefore share one origin.
  - `MAV_FRAME_LOCAL_FRD` is used with x aligned to north (ArduPilot docs accept `LOCAL_FRD` [S:A6]).
  - Over 10 km, the curvature drop is d²/2R = 10 000² / (2 × 6.371e6) = **7.8 m** [P]. That only affects vertical, which comes from baro, so it doesn't matter.
- **Map frame:** the map's pixels are georeferenced with an offset **m**, so p_map = p_true + m. The companion applies **p_true = p_map − m̂** to every fix *before* it enters the ES-EKF.
  - m̂ is measured at the pad and refined during the spiral climb: home-anchor matches compared with the surveyed pad coordinates.
  - Its uncertainty is σ_fix/√N = 20 m/√10 = 6.3 m **only if the 10 climb fixes were independent** [P]. They are all over the same patch of map, so their errors are partly shared. **Realistic: about 6–15 m** [E].
  - **Per-scene caveat:** the route may cross into imagery from other satellite scenes, where m differs. The map product (round 1 D6) must tag scene boundaries. The companion then carries one offset per scene (with prior σ ≈ 25 m, NV), or inflates the offset uncertainty at each boundary until new fixes re-estimate it [E].
- **Waypoint consistency:**
  - The FC mission is kept in **true WGS84**.
  - If waypoints are picked on map imagery, the GCS or companion converts them with **wp_true = wp_map − m̂** before upload.
  - If m̂ changes materially during the climb (>σ), the companion re-uploads the mission. Exact mission-protocol mechanics are NV.
  - So m is applied in **exactly one place** (the companion's fix and waypoint conversion), and the FC never sees the map frame.
- **Home:** set to the surveyed pad. Because fixes are corrected by m̂, the vehicle returns to the *true* pad. The residual is σ(m̂) ≈ 6–15 m, not m [P][E].
- **Camera attitude:** the camera is pre-tilted to the *mean* cruise pitch, but wind changes the pitch per leg (≈4–41 ° illustrative, sensor plan C20). The image→map rectification therefore uses the **measured** camera attitude (Epson IMU attitude + fixed mount extrinsic), never the assumed pre-tilt. This is already part of nadir rectification (round 1 D4) [E].

### 4.3 Covariance handling (a filter feeding a filter)

- **The problem:** EKF3 treats each `ODOMETRY` sample as independent. But the companion's error is strongly time-correlated: it changes only at fixes, which are about 110 s apart at 2 km spacing. The "honest" inflation would be √(f·τ), which at 30 Hz with τ = 5–110 s is **×12 to ×57 in σ** [P].
- **Why not apply it in full:** the FC's job here is to **track** the companion, which is the navigation authority. Large inflation would make EKF3 lean on its consumer IMU and lag. Integrity decisions are made on the companion (round 3), not from FC variances.
- **Mapping:**
  1. Horizontal: σ_h = √(σ_x² + σ_y²) from the companion's ES-EKF.
  2. Send pose_covariance[0] = pose_covariance[6] = **(1.5·σ_h)² / 2**, so that ArduPilot's posErr = √([0] + [6] + [11]) = **1.5·σ_h** exactly [S:B13][P].
  3. **[11] (z) = 0** (or a realistic few m², subtracted from [0] and [6]). EKF3 takes height from the barometer, so z variance matters only through posErr. **Do not use a large "ignore" value:** 1e4 m² gives posErr ≥100 m, which is the clamp, so the FC would ignore the companion's position and drift on its consumer IMU [S:B13][P].
  - **Upper limit:** posErr is clamped at 100 m [S:B2], so for σ_h > 66.7 m (1.5·σ_h > 100) the FC is *more* confident than the companion. That is acceptable because integrity decisions stay on the companion, but round 3 should treat σ_h > 60 m as degraded anyway [E].
  - **Velocity:** `velocity_covariance` is ignored and the error is fixed at `VISO_VEL_M_NSE` [S:B13]. Set it to 0.25 m/s in cruise and raise it via `PARAM_SET` in degraded mode [E].
  4. [20] yaw = (1.5·σ_ψ)². Roll and pitch: companion values.
- **Inflation factor 1.5 [E]:** enough to cover unmodelled cross-correlation and the floors, without destroying tracking. It is validated in replay (round 5) by checking that FC innovation test ratios stay below 1 in nominal flight.
- **Floors:**
  - `VISO_POS_M_NSE` = 1 m is irrelevant in practice.
  - `VISO_YAW_M_NSE` = 0.05 rad (2.9°) [S:B3] means the FC fuses yaw more loosely than our true 0.5–0.8°. That is acceptable because the FC's yaw affects only control. At 30 Hz the FC's yaw still converges near the measurement mean [E]. Position, which is what is navigated, comes directly from ExtNav.
- **`quality` (interface only; thresholds in round 3):**
  - quality = −1 when the companion declares navigation failed.
  - Otherwise quality = clamp(round(100 · (1 − σ_h / σ_max)), 1, 100), with σ_max = 100 m [E].
  - `VISO_QUAL_MIN` = 1 means any non-failed sample is fused, and −1 or 0 stops fusion (the kill switch). **Caveat:** that doesn't flag the link as unhealthy (finding 4), so round 3 must also switch source set or change mode.

### 4.4 Absolute-fix jumps

- **Size:** after a 2 km gap or water crossing, the jump can reach 60 m (σ about 62–65 m).
- **Mechanism:** jumps over 5 m use `reset_counter`, which causes the EKF3 hard reset [S:B4]. PosControl then shifts its targets by Δ [S:B5], so **the instantaneous command change is zero**.
- **What the vehicle does afterwards:** in AUTO, the next waypoint is in WGS84, so the vehicle now "knows" it is up to 60 m off-track. WPNav converges back to the track over time. At an assumed 3 m/s cross-track correction rate, that takes **20 s, with a heading change of atan(3/18) = 9.5°** [P]. That is gentle. The WPNav speed and acceleration limits that set the real rate are NV by name.
- **Why not smooth it:** a 60 m correction over 10 s injects 6 m/s of fake velocity [P]. That corrupts the FC velocity estimate and wind estimate and may trip innovation gates.
- **Rate limit [E]:** at most one reset per accepted fix (≤1 Hz), and none during take-off or landing (resets there are deferred).

### 4.5 Latency and timestamps

- **Map fixes take 0.2–1 s.** They are applied on the companion **at the image time**, using an OOSM history buffer: keep states and covariances for **2 s** (400 entries at 200 Hz), apply the update at t_img, then re-propagate with stored IMU data [E].
  - Uncompensated, 1 s of latency is 18 m [P].
  - A fix older than the buffer is discarded.
- **`ODOMETRY` stamping:** `time_usec` = the companion state time, propagated to *send* time. So the FC sees only link latency. `VISO_DELAY_MS` = measured transport latency (≈10–20 ms; default 10; range 0–250) [S:B3].
  - A 50 ms mismatch costs 0.9 m and 1.5° at 30 °/s [P], so measure it on the bench (round 5).
- **Clock sync:** `TIMESYNC` at 1 Hz, filtered [S:B8]. ArduPilot converts off-board timestamps with `correct_offboard_timestamp_usec_to_ms` (seen in the 43003 handler [S:B6]; whether `ODOMETRY` goes through the same path is NV).
- **Camera–IMU:** the Epson's external trigger and counter-reset input [S:R3] stamps camera frames in the IMU clock domain on the companion.

### 4.6 Source sets and switching

| Set | POSXY | VELXY | POSZ | VELZ | YAW | Use |
|---|---|---|---|---|---|---|
| **1 Cruise** | 6 ExtNav | 6 ExtNav | 1 Baro | 0 | 6 ExtNav | Nominal |
| **2 Degraded** | 0 | 6 ExtNav | 1 Baro | 0 | 6 ExtNav | Absolute position untrusted but VIO healthy; absolute fixes via 43003 (accepted only when dead-reckoning) |
| **3 Companion lost** | 0 | 0 | 1 Baro | 0 | 1 Compass | FC on its own: IMU + baro + compass, then the `FS_EKF_ACTION` path |

**Who switches what:**
- **Companion:** `MAV_CMD_SET_EKF_SOURCE_SET` [S-summ:B1b] for sets 1↔2.
- **FC Lua watchdog:** `ahrs:set_posvelyaw_source_set(idx)` (0/1/2 = primary/secondary/tertiary) [S:B12]. It switches to set 3 if no valid `ODOMETRY` arrives for more than X s; X is a round 3 setting.
- **Pilot override:** RC option 90 [S:A11].

**Caveat:** switching to a set whose sources aren't available makes the EKF lose position and trigger the failsafe [S:A12]. That is intended for set 3.

### 4.7 GNSS receiver policy

- **Fusion:** no source set uses GPS for any axis, so it is never fused [S:B9]. The receiver stays enabled for logging.
- **Monitoring:** `GPS_RAW_INT` streams to the companion as a spoof monitor:
  - On the ground: GNSS position vs the surveyed pad (an alarm if more than about 3σ_GNSS away).
  - In flight: GNSS position vs the companion estimate, logged only.
- **DCM backup AHRS:** must not use GNSS. `AHRS_GPS_USE` = 0 if the parameter exists (NV).

### 4.8 How the FC uses the estimate

| Option | Pros | Cons |
|---|---|---|
| **FC AUTO mission** (waypoints in WGS84; WPNav on EKF3 position) | Mature, failsafe-integrated; survives a companion hiccup for a few seconds | The companion intervenes only by mode or mission changes |
| Companion-owned GUIDED throughout | Full control (retrace and re-acquisition logic) | Single point of failure; velocity commands time out after 3 s [S:A9] |

**Choice:** **AUTO for the nominal mission** (including the retrace return as reversed waypoints). **GUIDED only for companion-owned manoeuvres**: re-acquisition climb, retrace to the last good fix, loiter. These are triggered by `MAV_CMD_DO_SET_MODE` [S:A8] and `SET_POSITION_TARGET_GLOBAL_INT` [S:A9]. **RTL mode is never used on an untrusted position.** The return is the AUTO retrace.

**When the ExtNav stream stops** (verified behaviour): EKF3 has no ExtNav-specific timeout. Position fusion stops; after the `posRetryTime*` timers it sets `posTimeout`, and with no aiding it falls to `AID_NONE` (constant-position mode, "EKF3 IMU%u stopped aiding") [S:B6]. The variance growth then trips `FS_EKF_THRESH`, leading to `FS_EKF_ACTION` = Land [S:B11]. The timer values are NV.

---

## 4.9 Companion compute schedule (Orin NX)

| Task | Rate | Priority / resource | Budget [E, NV until benchmarked] | On overrun |
|---|---|---|---|---|
| IMU ingest + ES-EKF propagate | 200 Hz | Real-time, isolated CPU core | <0.5 ms | Never dropped (watchdog) |
| `ODOMETRY` output | 30 Hz | Real-time, same core | <0.2 ms | — |
| VIO (MSCKF + range update) | 20 Hz | High, 2–3 CPU cores | ≤30 ms per frame (≈300 ms/s CPU at 15 ms) | Skip a frame; IMU bridges it |
| DL matcher (LightGlue + RANSAC + covariance head) | 0.2–1 Hz | Normal, GPU | ≈300 ms (NV) | Drop to the latest image (no queue); fix discarded if older than the 2 s OOSM buffer |
| Corridor retrieval (DINOv2) | On demand | Normal, GPU; pre-empts the matcher | ≈200 ms (NV) | Retry at the next frame |
| Integrity monitor, logging | 10 Hz / continuous | Low | — | — |

- **Power mode:** Orin NX at 15–25 W [S:R47]. Thermal throttling at Indian ambient temperatures (40–45 °C) is **NV**.
- **Mitigations:** a heatsink in the rotor downwash; monitor the SoC temperature; let the matcher rate degrade gracefully. The EKF and VIO are never starved.

## 4.10 Corridor map storage

10 km route, 2 km-wide corridor (the return retraces the same corridor), 4 seasons [P]:

| Item | Calculation | Size |
|---|---|---|
| Ortho, 0.5 m GSD, grey (1 B/px) | (10 000/0.5) × (2 000/0.5) = 80 Mpx per season → ×4 | **0.32 GB raw** (~0.03 GB at JPEG 10:1) |
| Ortho, 0.3 m GSD, grey | 222 Mpx per season ×4 | 0.89 GB raw |
| Ortho, 0.5 m GSD, RGB | ×3 | 0.96 GB raw |
| COP-DEM 30 m over 10 × 4 km, float32 | (333 × 133) × 4 B | 0.18 MB |
| Retrieval index: 50 m stride, 768-d fp16, 4 seasons | 8 000 tiles × 768 × 2 B × 4 | **49 MB** (25 m stride: 197 MB) |
| Precomputed local features (2 048 × 256-d fp16 every 100 m, 4 seasons) | 2 000 × 2 048 × 520 B × 4 | 8.5 GB, so **compute online instead** |
| Outbound keyframes (1 per 50 m, about 0.3 MB) | 200 × 0.3 MB | 60 MB |
| **Total (recommended: 0.5 m grey ortho + index + DEM + keyframes)** | | **≈0.5 GB raw**, trivial for onboard NVMe [E] |

The 2 km width is generous (3σ ≈ 180 m plus planned route deviation); 1 km would halve the imagery [E]. DST 2021 storage rules apply to imagery finer than 1 m [S:R67].

---

## 5. PX4 variant (≤1 page)

**Transport:** uXRCE-DDS (ROS 2 bridge). The ROS 2 topic names are NV.

**Recommended structure differs from ArduPilot.** PX4 has a *dedicated* global-fix channel, so:
- **`VehicleOdometry` carries velocity and yaw only, from the VIO module** (fix-free, so no jumps).
  - `pose_frame = 1` (NED), `velocity_frame = 1` (NED) [S:C3].
  - `velocity_variance`, `orientation_variance`; `reset_counter` (counts "reset events for attitude, velocity, and position") [S:C3].
- **Accepted fixes go to `AuxGlobalPosition`:** `lat`, `lon`, `eph`; `alt` = NaN; `id` = 1; `source` = 2 (Vision); `timestamp_sample` = image time; `lat_lon_reset_counter` [S:C4].
- This keeps the two streams disjoint (no double fusion). The companion's ES-EKF still runs, for hypothesis management and integrity.

| Parameter | Value | Reason | Source |
|---|---|---|---|
| `EKF2_EV_CTRL` | **12** (bit 2 = 3D velocity, bit 3 = yaw) | No EV position, so no jumps. Note that bit 2 includes vertical velocity: send `vz` with a large variance, or accept it | [S:C1] |
| `EKF2_EV_NOISE_MD` | 0 (reported variance, parameter as lower bound) | Use the companion's covariance | [S:C1] |
| `EKF2_EVV_NOISE` / `EKF2_EVA_NOISE` | 0.1 m/s / **0.05 rad** (minimum) | Floors | [S:C1] |
| `EKF2_EV_DELAY` | measured (0–300 ms) | Link latency | [S:C1] |
| `EKF2_EVV_GATE` | 3 (default) | | [S:C1] |
| `EKF2_AGP0_ID` / `EKF2_AGP0_CTRL` | **1 / 1** (horizontal; bit 1 vertical "reserved, not implemented") | Absolute fixes | [S:C2] |
| `EKF2_AGP0_MODE` | 0 Automatic | "reset on fusion timeout if no other source of position is available" | [S:C2] |
| `EKF2_AGP0_DELAY` | 0 if `timestamp_sample` = image time is honoured, else the matcher latency (0–1000 ms) | **NV** which applies | [S:C2] |
| `EKF2_AGP0_NOISE` / `EKF2_AGP0_GATE` | 1.0 m floor / 3 σ (defaults) | The gate rejects outliers that got past the hypothesis manager | [S:C2] |
| `EKF2_GPS_CTRL` | **0** | GNSS never fused | [S:C5] |
| `EKF2_HGT_REF` | **0** Baro | Same z rule as ArduPilot | [S:C6] |
| `EKF2_MAG_TYPE` | **5** None (or 6 Init) | Mag must not fight EV yaw ("will not be used under any circumstance") | [S:C7] |

**Differences from ArduPilot:**
- **Jumps:** a large AGP innovation is gated (3σ) rather than reset. After a long gap, the fix must be inside the EKF2 gate or the mode's timeout reset applies. How EKF2 handles `reset_counter` is **NV**.
- **Covariance:** per-axis variances (no scalar collapse), so the inflation logic is the same with less loss.
- **Origin:** docs say only "automatically set when global position measurements are fused but can also be specified manually" [S:C8]. The AGP CTRL text implies the origin can be set from the first AGP sample [S:C2]. So send the first AGP sample at the pad with the surveyed coordinates. The MAVLink origin command handling in PX4 is NV.

---

## 6. Hooks for round 3 (interfaces only)

**Signals available to the integrity monitor:**

| From | Signal |
|---|---|
| Companion ES-EKF | Innovation and NIS (normalised innovation squared) per fix; σ_h, σ_ψ; time and distance since the last accepted fix; map-offset state m̂ and its σ |
| Hypothesis manager | Candidates pending/rejected, consistency score, retrieval invoked |
| DL matcher | Inlier count, calibrated covariance, matcher latency |
| VIO | Tracked features, VIO–rangefinder–baro height consistency |
| Sensors | Rangefinder 1 vs rangefinder 2 agreement; magnetometer heading vs estimated ψ (gross check) |
| GNSS | `GPS_RAW_INT` vs estimate (spoof residual) |
| FC | `EKF_STATUS_REPORT` flags and variances [S:B1b]; FC position vs companion position (after the reset counter); FC mode and armed state (`HEARTBEAT`); `STATUSTEXT` ("stopped aiding") |
| Platform | SoC temperature and throttling |

**Commands available to execute responses:**
- `ODOMETRY.quality` (−1 = stop fusion)
- `PARAM_SET` `VISO_VEL_M_NSE` (lower the FC's trust in companion velocity when VIO degrades)
- `MAV_CMD_SET_EKF_SOURCE_SET` (1/2/3)
- `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` (in set 2)
- `MAV_CMD_DO_SET_MODE` (AUTO/GUIDED/LOITER/LAND; numbers NV except RTL = 6)
- `SET_POSITION_TARGET_GLOBAL_INT` (GUIDED manoeuvres)
- `MAV_CMD_NAV_LOITER_UNLIM`, `MAV_CMD_NAV_LAND` [S:A8]
- Mission re-upload (reroute or retrace)
- FC-side Lua watchdog (`ahrs:set_posvelyaw_source_set`) [S:B12]

---

## 7. Likely interviewer questions

**Fix delivery and jumps (§4.1, §4.4)**
1. *"Why not `MAV_CMD_EXTERNAL_POSITION_ESTIMATE` for your map fixes?"*
   In ArduPilot's EKF3 it is only applied when the filter has been dead-reckoning (no position aiding for `deadReckonDeclare_ms`). With ExternalNav position fused continuously it is ignored. We use it only in degraded set 2.
2. *"A 60 m correction: won't the drone lurch?"*
   No. `reset_counter` makes EKF3 reset NE position, and `AC_PosControl::NE_handle_ekf_reset()` shifts the targets by the same delta "to maintain the current position error". WPNav then re-converges to the track over about 20 s at about 9.5° of extra heading.
3. *"Why not smooth the correction?"*
   60 m over 10 s is 6 m/s of fake velocity, a third of cruise speed. It would corrupt the FC's velocity and wind estimates.

**Covariance (§4.3)**
1. *"You set the z variance to a huge number to mean 'ignore'. Is that right?"*
   No, that was a bug we caught. ArduPilot combines all three position variances into one error, √([0] + [6] + [11]). A large z variance would clamp every sample at 100 m and the FC would ignore the companion. We send z variance ≈ 0 and put the full horizontal error in x and y; height comes from the barometer anyway.
2. *"You're feeding a filter into a filter. Isn't the FC overconfident?"*
   Yes, by up to √(f·τ). We inflate modestly (×1.5), because the FC's role is to *track* the companion, and we make no integrity decisions from FC variances. Those come from the companion's NIS and consistency tests.
2. *"ArduPilot's default yaw noise floor is 0.2 rad. Did you notice?"*
   Yes. 11.5° is 20 times our heading tolerance. We set the minimum, 0.05 rad. Position is what we navigate on, and it comes directly from ExtNav.

**Frames (§4.2)**
1. *"Where do you apply the map offset?"*
   Exactly once, on the companion: fixes p_true = p_map − m̂, and waypoints picked on imagery are converted the same way before upload. The FC only ever sees true WGS84 and a local frame anchored at the surveyed pad.
2. *"How do you set the origin with no GPS?"*
   `SET_GPS_GLOBAL_ORIGIN` with the surveyed pad coordinates before arming. ArduPilot documents it, and it can't be moved afterwards. MAVLink's newer replacement is `MAV_CMD_DO_SET_GLOBAL_ORIGIN`, and its ArduPilot support needs verifying.

**Latency (§4.5)**
1. *"Your matcher takes up to a second. How is that not 18 m of error?"*
   The fix is applied at the image time on the companion (2 s state buffer, re-propagated with IMU). The FC receives a current-time estimate, so only the link latency remains in `VISO_DELAY_MS`.

**FC usage (§4.8)**
1. *"Who flies the mission?"*
   The FC, in AUTO, because it's mature and survives a companion hiccup. The companion intervenes only through mode changes or GUIDED targets, and RTL is never used on an untrusted position.
2. *"What if the companion dies?"*
   A Lua watchdog switches to set 3 (IMU + baro + compass). EKF3 stops aiding, the variances grow, and `FS_EKF_ACTION` = Land.

---

## 8. Open risks and NV items

| # | Item | Why it matters | How to close |
|---|---|---|---|
| 1 | ~~`reset_counter` → `posReset` link~~ **CLOSED** (confirmed in `AP_NavEKF3_Measurements.cpp` [S:B13]) | — | SITL confirmation only |
| 2 | EKF3 innovation gate for ExtNav position (non-reset jumps ≤5 m) | Small corrections could be rejected | SITL; the gate code was unread |
| 3 | ~~ODOMETRY velocity used?~~ **CLOSED:** fused, rotated body→NED, error = `VISO_VEL_M_NSE`; covariance ignored [S:B13] | — | — |
| 4 | Compass not fused when YAW = ExtNav, with `COMPASS_USE` = 1 | Mag fighting external yaw | SITL logs (`MAG` vs EKF yaw innovations) |
| 5 | `deadReckonDeclare_ms` and `posRetryTime*` values | Set 2 timing; failsafe latency | Read the EKF3 frontend parameters |
| 6 | Numeric defaults of `FS_EKF_ACTION` and `FS_EKF_THRESH` | Failsafe behaviour | Parameter reference |
| 7 | `AHRS_GPS_USE`, `GPS1_TYPE`, `SERIALx_PROTOCOL`, `SCR_ENABLE` exact names and values | GNSS exclusion and setup | Parameter reference |
| 8 | ArduPilot support for `MAV_CMD_DO_SET_GLOBAL_ORIGIN` (611) | Future-proof origin setting | Source |
| 9 | Copter mode numbers other than RTL = 6 | Mode commands | `FLTMODE` docs |
| 10 | Orin NX timings and thermal throttling | Matcher rate | Bench test (round 5) |
| 11 | PX4: EKF2 `reset_counter` handling; origin via MAVLink; AGP over MAVLink vs DDS only; `AGP_DELAY` vs `timestamp_sample` | PX4 variant | PX4 source |
| 12 | `VISO_ORIENT` (exists? needed?) | Frame mapping | Parameter reference |
| 13 | Quality-gated samples keep the link "healthy" [S:B2] | The kill switch doesn't raise a health alarm | Round 3 must also switch source set |

---

## 9. Sources

| Tag | Title | URL |
|---|---|---|
| A5 | MAVLink Common Message Set (ODOMETRY, DISTANCE_SENSOR, GPS_RAW_INT, VISION_POSITION_ESTIMATE) | https://mavlink.io/en/messages/common.html |
| A6 | ArduPilot Dev: Non-GPS Position Estimation | https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html |
| A7 | ArduPilot Dev: Get/Set Home and EKF Origin | https://ardupilot.org/dev/docs/mavlink-get-set-home-and-origin.html |
| A8 | ArduPilot Dev: Get and Set Flight Mode | https://ardupilot.org/dev/docs/mavlink-get-set-flightmode.html |
| A9 | ArduPilot Dev: Copter Commands in Guided Mode | https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html |
| A10 | ArduPilot Copter: ModalAI VOXL (VISO_POS_*, VISO_QUAL_MIN usage) | https://ardupilot.org/copter/docs/common-modalai-voxl.html |
| A11 | ArduPilot Copter: EKF Source Selection and Switching | https://ardupilot.org/copter/docs/common-ekf-sources.html |
| A12 | ArduPilot Copter: VOXL page (switching to an unset source → failsafe) | https://ardupilot.org/copter/docs/common-modalai-voxl.html |
| B1 | MAVLink common.xml (MAV_CMD_EXTERNAL_POSITION_ESTIMATE 43003, MAV_CMD_DO_SET_GLOBAL_ORIGIN 611, SET_GPS_GLOBAL_ORIGIN 48, TIMESYNC 111) | https://raw.githubusercontent.com/mavlink/mavlink/master/message_definitions/v1.0/common.xml ; https://mavlink.io/en/messages/common.html |
| B1b | MAVLink ardupilotmega (EKF_STATUS_REPORT 193; MAV_CMD_SET_EKF_SOURCE_SET 42007 [summary]) | https://mavlink.io/en/messages/ardupilotmega.html |
| B2 | ArduPilot source: AP_VisualOdom_MAV.cpp, AP_VisualOdom_Backend.cpp | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_VisualOdom/AP_VisualOdom_MAV.cpp ; https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_VisualOdom/AP_VisualOdom_Backend.cpp |
| B3 | ArduPilot source: AP_VisualOdom.cpp (VISO parameter definitions) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_VisualOdom/AP_VisualOdom.cpp |
| B4 | ArduPilot source: AP_NavEKF3_PosVelFusion.cpp (ext-nav reset, setLatLng) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_PosVelFusion.cpp |
| B5 | ArduPilot source: AC_PosControl.cpp (NE_handle_ekf_reset) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AC_AttitudeControl/AC_PosControl.cpp |
| B6 | ArduPilot source: GCS_Common.cpp (handle_command_int_external_position_estimate); AP_NavEKF3_Control.cpp (aiding timeouts) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/GCS_MAVLink/GCS_Common.cpp ; https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Control.cpp |
| B7 | ArduPilot source: AP_RangeFinder_Params.cpp | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_RangeFinder/AP_RangeFinder_Params.cpp |
| B8 | MAVLink Time Synchronization service | https://mavlink.io/en/services/timesync.html |
| B9 | ArduPilot source: AP_NavEKF_Source.cpp | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF/AP_NavEKF_Source.cpp |
| B10 | ArduPilot source: AP_Compass.cpp | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Compass/AP_Compass.cpp |
| B11 | ArduPilot source: ArduCopter/Parameters.cpp (FS_EKF_*) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/ArduCopter/Parameters.cpp |
| B13 | ArduPilot source, verified by the reviewer and not re-read by me: GCS_Common.cpp `handle_odometry` (posErr = sqrtf([0]+[6]+[11]); velocity error 0 → `VISO_VEL_M_NSE`; only LOCAL_FRD/BODY_FRD accepted); AP_NavEKF3_Measurements.cpp `writeExtNavData` (posReset on reset-timestamp change) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/GCS_MAVLink/GCS_Common.cpp ; https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_NavEKF3/AP_NavEKF3_Measurements.cpp |
| B12 | ArduPilot source: AP_Scripting docs.lua (ahrs:set_posvelyaw_source_set) | https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/AP_Scripting/docs/docs.lua |
| C1 | PX4 source: ekf2/params_external_vision.yaml | https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/modules/ekf2/params_external_vision.yaml |
| C2 | PX4 source: ekf2/params_aux_global_position.yaml | https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/modules/ekf2/params_aux_global_position.yaml |
| C3 | PX4 docs: VehicleOdometry [summary of field table] | https://docs.px4.io/main/en/msg_docs/VehicleOdometry.html |
| C4 | PX4 docs: AuxGlobalPosition | https://docs.px4.io/main/en/msg_docs/AuxGlobalPosition.html |
| C5 | PX4 source: ekf2/params_gnss.yaml | https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/modules/ekf2/params_gnss.yaml |
| C6 | PX4 source: ekf2/module.yaml (EKF2_HGT_REF) | https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/modules/ekf2/module.yaml |
| C7 | PX4 source: ekf2/params_magnetometer.yaml | https://raw.githubusercontent.com/PX4/PX4-Autopilot/main/src/modules/ekf2/params_magnetometer.yaml |
| C8 | PX4 docs: Using PX4's Navigation Filter (EKF2) | https://docs.px4.io/main/en/advanced_config/tuning_the_ecl_ekf.html |
| R3, R23, R47, R67 | See `sensor_plan.md` §9 | |
