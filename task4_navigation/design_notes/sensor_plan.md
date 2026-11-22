# Sensor Plan: GNSS-Independent Navigation for a ≤5 kg Multirotor (Task 4)

Prepared 2026-11-21 (revision 5: revision 4 plus a verification pass on the open items; see §9b). Scope: sensors only (what to carry and why). This report does not design the software.

**Revision 2 changes:**
1. A single, consistent error-budget model in §7.5, which no longer double-counts drift against separate heading and scale terms.
2. The polarization compass is downgraded from ESSENTIAL to USEFUL (optional in Suite B).
3. Heading-hold figures from the gyro bias-instability spec are now labelled best case, with a 3× realistic case added.
4. The nadir camera and the rangefinder are mounted pre-tilted to cruise pitch.
5. Camera–IMU hardware time sync is added.
6. The evidence for monocular SLAM (camera only) and for VIO (camera + IMU) is now kept apart.
7. Rangefinder behaviour over water is described more precisely.
8. The night thermal-fix assumption is widened to 30–50 m.

**Revision 3 changes:**
1. The no-fix heading term is split into the initial heading error (full effect) plus the gyro-bias ramp (half effect, evaluated at the waypoint time) [P:C19]. The Suite B no-fix result becomes 115–157 m, driven by take-off heading accuracy.
2. Wind makes cruise pitch differ between legs (about 4 ° vs 41 ° in a 10 m/s wind [P:C20]). Pre-tilt is now set to the mean pitch, with explicit software correction of the residual.
3. Suite B gains a second, hover-tilted backup camera. It removes the single camera failure point and gives near-nadir images during climb and landing, plus a camera-out contingency.

**Revision 4 changes (final):**
1. Suite C's thermal camera moves to a single-axis, encoder-read pitch mount. It is nadir in cruise, where the night budget assumes nadir matching, and level for climb and landing.
2. The C20 wind-pitch numbers are labelled as illustrative.
3. Wind is stated as a mission-level assumption.

## 0. How to read this report

| Tag | Meaning |
|---|---|
| **[S:Rn]** | Sourced. *Rn* is an entry in §9 References (title and URL). "(vendor)" marks a manufacturer claim; "(indep.)" marks an independent or peer-reviewed result. |
| **[P:Cn]** | Physics/Math. *Cn* is a numbered calculation in §2 or inline. All inputs are shown, and every input number is itself sourced or stated as an assumption. |
| **[E]** | Engineering judgment: my reasoning, not a measured fact. |
| **NV** | NOT VERIFIED. I could not confirm the value from a primary source during this research. Treat it as a placeholder. |
| **[S-summ]** | The figure came from a search-engine summary of the source because the page itself could not be fetched (HTTP 403/404 or login wall). It is weaker than [S]. Read the primary source before quoting it in the interview. |

Every calculation was rerun in Python ([calcs/calcs.py](calcs/calcs.py) and [calcs/calcs2.py](calcs/calcs2.py)). The printed outputs match the numbers below.

---

## 1. Executive summary

**Recommendation: Suite B ("Balanced", §7.2).** Components:
- a global-shutter camera, hard-mounted pre-tilted to the *mean* cruise pitch (with the residual corrected in software), with hardware-triggered timestamps;
- a second, cheaper global-shutter camera mounted level for hover (backup imager, plus near-nadir images during climb and landing);
- two laser rangefinders (500 m class, plus a 1535 nm unit), mounted with the same pre-tilt;
- a tactical-grade MEMS IMU (0.8 °/h class);
- the flight-controller barometer;
- an Orin-class companion computer.

The navigation payload is about 0.39 kg and about 20–30 W. A zenith polarization compass is an optional add-on (+97 g, 2.5 W): it is useful, but the evidence for it on drones is thin.

The navigation logic follows from the physics:

1. **Position must be re-anchored to an absolute map.** Camera-only (monocular) SLAM drifts about 0.5–18 % of distance at high-altitude nadir views [S:R61 (indep.); this is *visual-only*, not VIO]. The brief's vendor VIO figure is about 2 %, and range-aided VIO stays <0.6 % in low-altitude tests [S:R60]. The budget allows 1 %. Re-anchoring means map-matching the nadir image to a preloaded orthophoto and DEM. If every fix has σ ≈ 20 m and VIO drifts 2 %, a fix is needed at least every ≈ 4.9 km to stay within 100 m [P:C14]. A tighter VIO (1 %) relaxes that to about 9.8 km.
2. **Scale must come from a laser rangefinder (LRF), not from barometer + DEM.** A 1 % scale requirement at 300 m means σh ≤ 3 m. The GRF-500 gives 0.17 % [P:C11]. Barometer + Copernicus DEM gives 0.83 % on a perfect day and about 3.4 % over 10 m crop or tree canopy, because COP-DEM is a surface model (DSM) [S:R69] [P:C11].
3. **Heading matters only between fixes and in fallback.** A good initial heading plus a 0.8 °/h IMU holds 0.27 ° after 20 min at *best* (bias-instability floor). If the residual bias is 3× that, it holds about 0.8 ° [P:C9]. Map registration re-anchors heading at every fix (0.3–0.8 ° [P:C13]). The polarization compass (0.27–0.5 °, mostly ground tests [S:R31]) is an optional improvement. The magnetometer is a sanity check only.
4. **Water and featureless farmland are the real threat, not range.** Over water, VIO and map-matching both fail and the downward LRF may drop out. Coasting on IMU + barometer + rotor-drag model costs about 28–56 m per 1–2 km of gap at 0.5 m/s velocity error [P:C15]. The route plan must keep water crossings short and place them after a fix.

**Headline budget for Suite B** (from §7.5): **33–53 m** (1σ, assuming a fix 2 km before the waypoint) at both the 10 km waypoint and home. The range comes from varying the leftover VIO drift between 1 and 2 % and heading between 0.5 and 0.8 °. That is well inside the 100 m / 200 m allowance. With no map fixes at all, the far-waypoint error is about **115–157 m**. It is driven mostly by how well heading is known at take-off (0.3–0.66 °) and by the 1 % residual VIO drift; the gyro ramp adds only 12–35 m [P:C19]. That is out of budget, so **map availability is the single point of failure.**

### Verdict table

| # | Sensor | Verdict | One-line rationale |
|---|---|---|---|
| 1a | Consumer MEMS IMU (flight-controller ICM-42688-P class) | ESSENTIAL (already on the flight controller), not sufficient | Needed for flight control and VIO propagation. With no published bias instability and a 5 mdps/°C offset tempco [S:R1], it cannot hold heading open-loop. |
| 1b | Tactical MEMS IMU (Epson M-G370 / ADIS16505) | ESSENTIAL for Suite B/C | 0.8–2.3 °/h holds heading to 0.27–0.77 ° over 20 min at best. A realistic 3× residual bias gives 0.8–2.3 ° [P:C9]. The G370's **turn-on repeatability is 36 °/h** [S:R3], so a static bias calibration before every take-off is mandatory [P:C21]. Covers fix gaps and water. |
| 1c | Small FOG IMU (KVH P-1750/1775, Boreas) | REJECTED for ≤5 kg (OPTIONAL if the AUW limit relaxes) | It is the only class that can gyrocompass at take-off (0.2 °) [P:C8], but it is 0.7 kg and 5–8 W [S:R5] and export-controlled. |
| 2a | Nadir global-shutter RGB camera | ESSENTIAL | Feeds both VIO and absolute map-matching. Global shutter removes 0.8–2.5 px of rolling-shutter skew at 20 m/s [P:C6d]. Hard-mounted pre-tilted to the mean cruise pitch, with software correction of the wind-dependent residual [P:C20] and hardware time sync [P:C17]. A level-mounted backup camera removes the single point of failure (Suite B). |
| 2b | Nadir rolling-shutter camera | REJECTED | Skew is the same order as the matching tolerance, and global-shutter parts cost about the same. |
| 2c | Forward/oblique camera | OPTIONAL | Gives a longer baseline for heading and horizon cues, but oblique-to-ortho matching is less mature (SatFix 46 m median [S:R83b]). |
| 2d | Thermal LWIR (Boson+/Hadron 640R) | USEFUL (ESSENTIAL for night) | Needed for night, haze and smoke. Thermal-to-satellite matching is about 7 m in research [S:R66], but it is less mature, and 60 Hz units are export-controlled [S:R10]. |
| 2e | Polarization camera (IMX250MZR) | USEFUL (optional add-on in Suite B/C) | Passive absolute heading: 0.27 ° clear and 0.41 ° cloudy, but from **static ground tests at a solar elevation of 2–7 °** (sunrise or sunset, the easiest case) [S:R31]. The only drone figure is from a summary (0.51 ° [S-summ:R33]). It is degraded with the sun overhead, by 20–40 ° cruise tilt, and by propeller occlusion, and it needs the magnetometer to resolve a 180 ° ambiguity. It only works by day. |
| 2f | Event camera (IMX636) | OPTIONAL / research | It handles HDR and blur, but at 200–500 m the image motion is only 0.04–0.1 rad/s [P:C7], so its advantages are wasted. No high-altitude VIO evidence was found. |
| 2g | Multispectral (RedEdge-P) | REJECTED | About 350 g and 7–10 W [S:R21] for crop-health bands. The map is RGB, so the bands add no navigation value. |
| 2h | Gimbal | REJECTED for the nav camera | It adds an unknown time-varying extrinsic between camera and IMU, which hurts VIO. A hard mount with vibration isolation is better. |
| 3a | LRF 500 m class (LightWare GRF-500, 905 nm) | ESSENTIAL | Gives scale to 0.1–0.17 % [P:C11] in 10.7 g and 0.6 W [S:R23], with native PX4 and ArduPilot drivers [S:R73]. It must be pre-tilted to cruise pitch or tilt-corrected: an uncorrected 20 ° tilt reads 6 % long [P:C18]. |
| 3b | LRF 1535 nm km-class (ERDI LRF0305C class) | USEFUL (500 m margin, redundancy) | ≥800 m on a 0.2×0.3 m target, ±1 m, 14 g (vendor) [S:R25]. No autopilot driver, so it goes through the companion computer. |
| 3c | Radar altimeter (US-D1, NRA24) | REJECTED | 50 m class only [S:R26, R27], and it emits RF. |
| 3d | Scanning lidar | REJECTED | Range and mass are wrong for 200–500 m AGL (SPRIN-D used a Livox at <25 m AGL [S:R58]). |
| 4a | Barometer | ESSENTIAL | Gives the vertical channel and holds height over water. Relative accuracy is ±0.5 m [S:R28]. |
| 4b | Pitot on a multirotor | REJECTED | Rotor wash and a low-incidence fuselage make it unreliable [E]. The drag model gives the same information for free. |
| 4c | Rotor-drag velocity model | USEFUL (software) | Bounds velocity when vision is out. It is already in PX4 EKF2 [S:R30]. |
| 5a | Magnetometer | USEFUL (sanity check only) | Motor fields of 21–574 nT [S:R39] give 0.03–0.83 ° of error at India's H ≈ 39.6 µT [P:C10]. It is unbounded in practice and spoofable by local fields. |
| 5b | Sun sensor / sun compass | OPTIONAL | Polarization does the same job and still works with the sun occluded. Camera sun compasses show about 2.4 ° [S:R35]. |
| 5c | Daytime star tracker (SWIR) | REJECTED | No small-UAV flight evidence was found [S:R37, R38]. SWIR cost and export are also issues. |
| 5d | Night star camera | OPTIONAL (night variant) | Only for night ops. The vendor (Stelion) claims 0.1 ° heading [S-summ:R36], NV. |
| 5e | Map-derived heading | ESSENTIAL (software) | Comes free from map registration. It gives about 0.3–0.8 ° depending on baseline [P:C13]. |
| 5f | Gyrocompassing | REJECTED (except FOG) | It needs ≲0.25 °/h for 1 °. A 0.8 °/h MEMS gives 3.2 ° [P:C8]. |
| 6 | Optical-flow modules (MTF-01, ARK Flow, H-Flow) | REJECTED for cruise | They are built for 8–30 m with a 3 m PX4 default [S:R43–R46]. The main camera does this job better at altitude. |
| 7 | Companion computer (Orin NX / Orin Nano Super) | ESSENTIAL | Runs VIO and learned map-matching. Orin NX gives up to 100–157 TOPS at 10–40 W [S:R47]. VOXL 2 is a lighter alternative (16 g, 15 TOPS) [S:R49]. |
| 8a | Signals of opportunity | REJECTED | They violate the "no external signals" rule. |
| 8b | Quantum magnetic-anomaly nav | REJECTED | The SWaP is aircraft-scale (Cessna trials [S:R53]). The EMAG2 grid is 2′ at 4 km altitude [S:R54]. |
| 8c | Gravimetry | REJECTED | The signal is tiny and there is no small-UAV evidence [S:R55]. |
| 8d | SAR | REJECTED | The smallest IMSAR unit is about 2.1 kg and <56 W, and it emits [S:R56]. |

---

## 2. Requirement verification (the numbers I will defend)

| ID | Quantity | Calculation | Result |
|---|---|---|---|
| C1 | Average ground speed | 20 000 m / 1200 s | **16.7 m/s**. A cruise of 18–20 m/s leaves time for climb and descent. [P] |
| C2 | Heading tolerance for 100 m at 10 km | atan(100/10 000) | **0.573 °**. 1 ° gives 10 000·sin 1° = **174.5 m**. 0.5 ° gives 87.3 m. [P] |
| C3 | Accelerometer bias drift, ½·b·t², t = 1200 s | 1 mg = 9.807e-3 m/s² → ½·9.807e-3·1200² | **7 061 m**. 100 µg gives 706 m, 50 µg gives 353 m, 10 µg gives 71 m. [P] |
| C4 | Bias for ≤200 m in 1200 s | b = 2·200/1200² = 2.78e-4 m/s² | **28.3 µg**. This confirms the brief. [P] |
| C4b | IMU-alone, the full picture | **Gyro tilt:** a horizontal gyro bias ε tilts the platform, so gravity leaks into horizontal acceleration: error ≈ g·ε·t³/6 = 9.81 × 3.88e-6 × 1200³ / 6 ≈ **11 km** at 0.8 °/h (the tactical Epson). **Schuler damping** (84.4 min period, ω_s = 1.24e-3 rad/s) bounds the growth: gyro term (gε/ω_s³)(ω_s t − sin ω_s t) ≈ **9.8 km**; accel term (b/ω_s²)(1 − cos ω_s t) ≈ **5.9 km** for 1 mg (vs 7.1 km undamped) [P] | IMU-only fails by two orders of magnitude even with a tactical gyro and Schuler damping counted |
| C5 | Stereo depth error | δZ = Z²·δd/(f·B), with **f = 720/tan 30° = 1 247 px** for our 1440 px, 60° HFOV camera: 300²·0.25/(1 247·0.3) | **60 m (20 %)** [P]. The brief's f = 866 px (a 1000 px-wide sensor) gave 87 m (29 %). The number changes; the conclusion (stereo is useless at this altitude) stands |
| C6 | Nadir camera GSD and footprint (60 ° HFOV, 1440 px, IMX296 [S:R18]) | w = 2h·tan30°; GSD = w/1440 | 200 m: 231 m, 0.16 m/px. 300 m: 346 m, 0.24 m/px. 500 m: 577 m, 0.40 m/px. [P] |
| C6b | Motion blur at 20 m/s | v·t_exp/GSD | 1 ms at 300 m: **0.08 px**. 5 ms at 200 m: 0.62 px. [P] Translational blur is a non-issue. |
| C6c | Rotational blur | ω·t_exp·f (f = 720/tan30° = 1247 px) | 30 °/s for 1 ms: **0.65 px**. 60 °/s: 1.3 px. [P] Attitude-rate blur dominates, so keep exposure ≤1 ms and isolate vibration. |
| C6d | Rolling-shutter skew | v·t_readout / GSD | Readout of 10–30 ms → 0.2–0.6 m → **0.8–2.5 px** at 0.24 m GSD. [P] This is why the nav camera must be global-shutter. |
| C7 | Angular image rate | v/h at 20 m/s | 0.10 rad/s at 200 m; 0.04 rad/s at 500 m. [P] Image motion is slow, so a 10–20 Hz camera is enough and event cameras gain nothing. |
| C8 | Gyrocompass heading error at Hyderabad (17.4 °N) | Ω_h = 15.041·cos17.4° = 14.35 °/h. δψ ≈ b/Ω_h | FOG 0.05 °/h: **0.20 °**. G370 0.8 °/h: 3.19 °. ADIS16505 2.3 °/h: 9.1 °. VN-200 5 °/h: 19.2 °. [P] (My plan's "0.01 °/h needed" was wrong: **≈0.25 °/h gives 1 °**.) |
| C9 | Heading hold after take-off if the initial heading is known and the residual bias equals the bias-instability spec | ψ(t) = b·t; cross-track at 10 km = ½·v·b·t² (t = 600 s) | **Best case** (bias = bias-instability floor): FOG 0.017 ° at 1200 s, 0.7 m. G370 0.27 °, 11.7 m. ADIS16505 0.77 °, 33.5 m. VN-200 1.67 °, 72.9 m. **Realistic** (residual bias 3× BI, i.e. turn-on and temperature residual not fully estimated [E]): G370 **0.8 °, 35 m**. ADIS16505 2.3 °, 101 m. Consumer worst case (5 mdps/°C × 10 °C = 180 °/h): 60 °, unusable without vision. [P] Bias instability is a lab floor; the G370 turn-on repeatability is NV. |
| C10 | Magnetometer heading error from a motor field | δψ = atan(ΔB⊥/H), H = 39 561 nT (HYB 2017 annual mean [S:R41]) | 21.4 nT: 0.03 °. 100 nT: 0.15 °. 574 nT: **0.83 °** (interference range from [S:R39]). [P] |
| C11 | Scale from height | σ_scale = σ_h / h | GRF-500 (σ 0.5 m [S:R23]) at 300 m: **0.17 %**. LRF0305C ±1 m at 500 m: 0.20 %. Baro (0.5 m) + COP-DEM (4 m LE90 ≈ 2.4 m 1σ [S:R69]): 0.83 %. Add 10 m canopy, since the DSM shows crop or tree tops: **3.4 %**. [P] |
| C12 | LRF spot size | h·θ | GRF-500 (<0.5 ° [S:R23]): 2.6 m at 300 m, 4.4 m at 500 m. LRF0305C (0.6 mrad [S:R25]): 0.18–0.30 m. [P] A small spot means a noisier range over canopy edges. |
| C13 | Heading from map registration | σ_ψ ≈ σ/baseline | In-image: 2 m over 173 m (half the footprint) gives 0.66 °. Two fixes with σ 20 m, 2 km apart: 0.81 °. 5 km apart: **0.32 °**. [P] |
| C14 | Waypoint error between fixes | √(σ_fix² + (k·L)²) | k = 2 %, σ_fix = 20 m: L = 2 km gives **45 m**. L ≤ **4.9 km** keeps it ≤100 m. With k = 1 %: L ≤ 9.8 km. [P] This is a quick envelope check: k lumps scale, heading and residual drift together. The suite budgets in §7.5 split k into separate terms and do not use C14. |
| C15 | Vision-out gap (water) on IMU + drag model | e_v·G/v | e_v = 0.5 m/s: 1 km gives **28 m**, 2 km gives 56 m. e_v = 1 m/s over 2 km: 111 m. [P] e_v is an assumption [E]; it depends on how well the drag coefficient is calibrated in flight. |
| C17 | Camera–IMU time-sync error | Δx = v·Δt; Δθ = ω·Δt | Δt = 10 ms: **0.2 m** of travel and 0.3 ° of attitude at 30 °/s. Δt = 1 ms: 0.02 m and 0.03 °. [P] Use hardware-triggered exposure with timestamps in the IMU clock domain. |
| C18 | Rangefinder or camera tilt (uncorrected) | 1 − cos θ | 5 °: 0.38 %. 15 °: 3.4 %. 20 °: **6.0 %**. 25 °: 9.4 %. 30 °: 13.4 %. 40 °: **23.4 %**. [P] Cruise pitch of about 20–40 ° (§5.6, [S:R84]) is far larger than the 1 % scale budget, so pre-tilt the mount *and* correct residual tilt with IMU attitude. |
| C19 | No-fix heading term at 10 km, split | Initial heading ψ₀ acts for the whole leg: L·sin ψ₀. Gyro residual bias b ramps from zero: ½·v·b·t² at t = 600 s (half the effect of the end-of-leg heading). The two are combined by RSS | Ramp alone: b = 0.8 °/h gives 0.13 ° at the waypoint, **12 m**; b = 2.4 °/h gives 0.4 °, **35 m**. With ψ₀ = 0.3 / 0.5 / 0.66 °, the heading term is 54–63 / 88–94 / 116–120 m [P]. The 0.8 ° figure in C9 is reached only at 20 min (home), not at the 10-min waypoint |
| C20 | Cruise pitch vs wind (out-and-back), **illustrative only** | Quadratic drag, tan θ ∝ V_air²; anchored at θ = 20 ° at 18 m/s [E] | 10 m/s wind at 18 m/s ground speed: airspeed 8 m/s → **~4 °**; 28 m/s → **~41 °** [P, simplified: it ignores linear rotor drag and the anchor pitch is assumed]. These numbers show the *size* of the leg-to-leg difference; they are not predictions for a specific airframe. The residual from a mean pre-tilt is about ±20 °. With attitude known to 0.1 °, the LRF tilt-correction residual is sin 20°·0.1° = **0.06 %** [P]. Whether 28 m/s airspeed is even achievable is an airframe question (§8, Q7). Revision 5: the flight-test data in [S:R84] support the tan θ ∝ V² form (constant frontal area from 5 ° to 45 °) and imply 24–39 ° at 18 m/s and 47–63 ° at 28 m/s for 2.1–2.5 kg quads. That makes the 20 ° anchor optimistic and the upwind case probably infeasible |
| C21 | G370 bias budget (verified specs [S:R3]) | Uncalibrated: 36 °/h × 1/3 h. Static calibration: σ = ARW/√T. g-sensitivity: 18 (°/h)/G × (1/cos θ − 1) | No pre-flight calibration: **12 ° in 20 min**. Static calibration of 60 s / 5 min / 10 min: 0.23 / **0.10** / 0.07 °/h. g-sensitivity at θ = 20 / 30 / 40 °: 1.2 / 2.8 / 5.5 °/h uncompensated, 0.35 / 0.84 / 1.65 °/h at a 30 % residual [E]. [P] |
| C16 | Payload power share | P / P_hover. P_hover ≈ 900 W assumed for a 5 kg multirotor [E, NV] | 20 W: 2.2 %. 30 W: 3.3 %. 45 W: 5 % of flight energy. [P] Power is cheap; mass is what limits the payload. |

**Out-and-back cancellation (from the brief, confirmed [P]).** If heading bias ψ₀ and scale error s are constant, the estimated path is the true path rotated by ψ₀ and scaled by (1+s) about home. The closed loop home→home is invariant under that transform, so home error is about 0. At the far waypoint the error is d·√(s² + ψ₀²). For d = 10 km, ψ₀ = 0.5 ° and s = 0.5 %, that is 10 000·√(0.005² + 0.00873²) = **100.6 m** [P]. So constant errors matter **only** at the far waypoint, and time-varying errors (gyro random walk, the scale changing with h) matter everywhere.

---

## 3. IMUs

### 3.1 What it measures and why it matters here
It measures specific force and angular rate. It propagates the state between camera frames, makes roll and pitch observable through gravity, and keeps the state alive when vision drops out. Given a known initial heading, the gyro bias sets how fast heading decays (C9). The accelerometer bias sets position drift during vision-out gaps (C3). Over the short gaps of interest here (30–110 s), the dominant term is velocity error from the drag model, not ½bt²: 100 µg over 111 s gives ½·9.8e-4·111² = **6 m** [P].

### 3.2 Products

| Class | Product | Gyro bias instability | Noise | Mass | Power | Interface | Source |
|---|---|---|---|---|---|---|---|
| Consumer | TDK ICM-42688-P | **Not published** | 2.8 mdps/√Hz, accel 70 µg/√Hz | chip | mW | SPI/I²C | [S:R1] (vendor). Offset tempco ±5 mdps/°C |
| Industrial/tactical MEMS | ADI ADIS16505-1 | 2.3 °/h | ARW 0.13 °/√h | NV | NV | SPI | [S:R2] (vendor) |
| Tactical MEMS | Epson M-G370PDS0 | **0.8 °/h** (BI); initial bias error 360 °/h (1σ, −40…+85 °C); **turn-on repeatability 36 °/h** (1σ); g-sensitivity 18 (°/h)/G; accel BI 12 µG, repeatability 2 mG | ARW 0.03 °/√h | **10 g** (24×24×10 mm) | **16 mA at 3.3 V ≈ 0.05 W** | SPI/UART, external trigger input | [S:R3] (vendor brief sheet, read in full) |
| Industrial GNSS/INS | VectorNav VN-200 | <10 °/h (5 typ.) | 0.0035 °/s/√Hz | 4 g SMD / 16 g rugged | NV | UART/SPI | [S:R4] (vendor) |
| FOG | KVH P-1750 (P-1775 sibling) | ≤0.05 °/h typ. | — | 0.7 kg | 5 W typ., 8 W max | RS-422 | [S:R5] (vendor). P-1775 specs NV [S:R6] |
| FOG INS | Advanced Navigation Boreas D70 | heading 0.1 ° sec(lat) gyrocompass | — | NV (160×140×115.5 mm) | 12 W | RS-232/422, Ethernet | [S:R7, R8] (vendor) |

### 3.3 Failure modes

| Condition | Consumer MEMS | Tactical MEMS | FOG |
|---|---|---|---|
| Vibration (rotor harmonics) | Aliasing and vibration rectification bias [E]; ADI documents vibration-induced drift in drone IMUs [S:R77] (title only) | Better g-sensitivity, but still needs isolation [E] | Robust [E] |
| Temperature change (ground → 500 m, about −3 °C at 6.5 °C/km lapse [E]) | ±5 mdps/°C × ΔT → large [S:R1] [P:C9] | Factory-calibrated over temperature [S:R3] | Good |
| Terrain or day/night | None (self-contained) | None | None |
| Jamming/spoofing | Immune; passive | Immune | Immune |

### 3.4 Budget contribution
- Heading hold between absolute heading updates: the G370 gives 0.27 ° over 20 min (11.7 m at 10 km) at *best*. Plan on about 0.8 ° (35 m) unless the filter demonstrably estimates the in-flight bias from VIO and map yaw [P:C9]. Between fixes 2 km apart the hold time is only about 110 s, so in the nominal case heading is set by the map fix (0.3–0.8 °), not by the gyro [P:C13].
- During a 2 km water gap the gyro term is negligible next to drag-model velocity error [P:C15].
- **Pre-flight gyro bias calibration is mandatory.** The G370's turn-on repeatability of 36 °/h [S:R3] would by itself give 12 ° of heading error in 20 min [P:C21]. Before every take-off, hold the vehicle static (motors off or idle) for about 5 min with heading known. The Earth-rate vector is then known, so all three gyro biases are observable. ARW limits the estimate to 0.03/√(5/60) ≈ **0.10 °/h** [P:C21]. In flight the EKF keeps estimating bias from VIO and map yaw.
- **g-sensitivity at cruise pitch.** In level cruise at pitch θ the body-z specific force is 1/cos θ G. At 30 ° that is +0.155 G, which at 18 (°/h)/G [S:R3] gives **2.8 °/h** uncompensated (5.5 °/h at 40 °) [P:C21]. Compensate it in software using the measured specific force. With a 30 % residual assumed [E], the realistic total bias of 0.8 (BI) + 0.1 (calibration) + 0.35–1.65 (g-sensitivity) ≈ 1.3–2.6 °/h supports the 3× BI = 2.4 °/h "realistic" case in C9.
- **Initial heading is the hard part.** None of the MEMS options can gyrocompass to <1 ° [P:C8]. Take-off heading must come from one of three sources [E]:
  1. GNSS dual-antenna on the ground. GNSS is "available on the ground", but spoofing is in scope, so cross-check it.
  2. A surveyed launch azimuth (two known points or an optical sight).
  3. The first map-registration fix after climb (C13: 0.3–0.8 °).

### 3.5 India and export
- 7A003 controls IMUs whose gyros or accelerometers meet 7A001/7A002 thresholds. Archived lists show gyro thresholds ranging from 40 °/h down to 0.5 °/h depending on the entry [S:R74]. The current eCFR text was not checked (NV).
- The FOG class sits squarely in the controlled range [E].
- An indigenous FOG route exists: the Paras Defence–Cielo MoU of 13 Oct 2025 covers local production [S:R75]. The Yaanendriya MEMS chips are not expected before 2028 [S-summ].

### 3.6 Integration
- Consumer: it is the flight-controller IMU (native).
- Tactical: wire it to the **companion computer**, so VIO uses it directly. Send heading and attitude to PX4 or ArduPilot as `ODOMETRY` / `VISION_POSITION_ESTIMATE` (with yaw) [S:R71, R72].
- FOG INS: an ArduPilot external AHRS or a PX4 serial driver exists for some brands. Not verified for these models (NV).

**Verdicts:** consumer = ESSENTIAL but insufficient alone; tactical MEMS (Epson M-G370 preferred) = ESSENTIAL in B/C; FOG = REJECTED at ≤5 kg because 0.7 kg is about 50–70 % of a realistic payload allowance [E].

---

## 4. Cameras

### 4.1 Nadir RGB, global shutter (the core sensor)
- **What it measures:** angular image motion, used for VIO velocity once multiplied by h. It also gives the absolute 2D position and yaw of the image against an orthophoto, which makes x, y and ψ observable. Those are exactly the directions VIO cannot observe.
- **Specs that matter:** global shutter (C6d), exposure ≤1 ms (C6c), and 10–20 Hz (C7). An HFOV of 40–60 ° balances footprint (texture content) against GSD. The map GSD (≥0.28 m for Cartosat-3 [S:R68], 1 m in Kinnari [S:R59]) sets the useful GSD, so a 1.6–2.3 MP sensor is enough [P:C6].
- **Products:**

| Product | Sensor | Resolution | Shutter | Mass | Interface | Source |
|---|---|---|---|---|---|---|
| Raspberry Pi Global Shutter Camera | IMX296 | 1.6 MP | Global | 34 g (41 g with adapter) | MIPI CSI-2 | [S:R18] (vendor); production until at least Jan 2032 |
| Arducam B0429 (Jetson) | AR0234 | 2.3 MP | Global | NV | MIPI CSI-2 | [S:R20] (vendor) |
| Arducam IMX296 M12 | IMX296 | 1440×1080, 60 fps | Global | NV | MIPI CSI-2 | [S:R19] (vendor) |

- **Independent performance evidence:**
  - Monocular SLAM (**camera only, no IMU**; an upper bound for what VIO must beat) on nadir footage at 80–800 m: best 0.53 % (MASt3R, DJI built-up), DROID-SLAM 2.88 % mean across sets. ALTO (helicopter, higher altitude) is 6.6–18 %. Vertical RMSE is >100 m in 29 of 34 GES/ALTO runs, and the authors conclude that monocular SLAM is "insufficient for reliable visual-only aerial navigation" [S:R61 (indep.)].
  - Range-aided VIO (with a 1D LRF) stays <0.6 % of distance outdoors; plain VIO reached 17 % in the indoor stress case [S:R60 (indep.)].
  - Fixed-wing VIO over 8.6 km drifted 1.34 % standalone and 0.41 % with low-rate map updates [S-summ:R62]. This is the closest published analogue to this mission's VIO + map-fix architecture.
  - Map-matching examples: 26.5–30.6 m mean error after 2 km at 92 m AGL, with a summer map flown in autumn [S:R59 (indep.)]; <11 m RMSE at <25 m AGL against a DEM [S:R58]; 17.39 m MAE at 500 m altitude [S:R63]; 5.02 m average over 12 trajectories (5.46 m real, 3.69 m synthetic) [S:R64].

| Terrain or condition | Expected behaviour | Basis |
|---|---|---|
| Farmland (mature crop, uniform) | Low texture and repetitive patterns; VIO is OK on field boundaries, but map-matching suffers aliasing | "Fields and lakes are visually ambiguous" [S:R59 family]; "severe perceptual aliasing" [S:R61] |
| Farmland (post-harvest vs map season) | Appearance flips between green, brown and flooded paddy | SatLoc: about 40 % of trajectories show seasonal differences [S:R65] |
| Roads | The best anchors: stable over years, high contrast | [E] |
| Villages | Good texture and stable roofs; the best fixes | MASt3R best on built-up sequences [S:R61] |
| Water | VIO and map-matching both fail (specular, moving) | Lake case noted in [S:R59]; brief §5 |
| Haze or low sun | Contrast drops at 500 m slant range [E] | — |
| Night | Fails | — |
| Rain | Water on the lens; needs a hood or hydrophobic window [E] | — |
| Vibration | Rotational blur (C6c); needs isolation | [P] |

- **Emission:** none. **Jamming:** n/a. **Spoofing:** physical camouflage or decoys only [E].
- **India/export:** commodity parts, EAR99-class [E, NV]. Cost is in the INR 5–30k range [E, NV].
- **Time sync:** trigger the exposure in hardware from the IMU or companion-computer clock and timestamp the mid-exposure point. A 10 ms error costs 0.2 m and 0.3 ° [P:C17]. Unsynchronised USB cameras are out [E].
- **Integration:** CSI → companion computer → VIO + map-match → `ODOMETRY`/`VISION_POSITION_ESTIMATE` at 30–50 Hz into EKF2 [S:R71]. On ArduPilot, `EK3_SRC1_POSXY=6` (ExternalNav) with barometer as the vertical source [S:R72].
- **Verdict: ESSENTIAL.** It is the only sensor that observes absolute x, y and yaw.

### 4.2 Rolling-shutter variant
**REJECTED.** Skew of 0.8–2.5 px [P:C6d] corrupts both VIO and homography estimation, and the mass and cost saving is zero [E].

### 4.3 Forward or oblique camera
It sees farther (horizon, distant landmarks), which gives a longer baseline for heading. Oblique-to-ortho matching is weaker: SatFix reports a 45.66 m median position error (and a 20.81 ° median heading error) from one oblique view, and 21.96 m from nine views. These come from a University-1652-derived benchmark, not real flights [S:R83b]. **OPTIONAL**, for Suite C only if mass allows.

### 4.4 Thermal LWIR
- **Measures** emitted radiance, so it works at night and through haze and smoke better than visible.
- **Map registration:** STHN/UASTHN align thermal imagery to satellite maps. UASTHN reports about 7 m error with 97 % uncertainty-estimation success in a 512 m search radius. It flags textureless thermal scenes and self-similar maps as failure cases. These are **real night flights** (Boson thermal camera, 9 PM–4 AM); daytime was not evaluated [S:R66]. That matches Suite C's night use.
- **Products:**

| Product | Format | NETD | Mass | Power | Rate and export | Source |
|---|---|---|---|---|---|---|
| Teledyne FLIR Boson+ 640 | 640×512 | ≤20 mK | 7.5 g (no lens) | NV (configuration-dependent) | 60 Hz version 6A003.b.4.b; 9 Hz version 6A993.a (Boson page). Boson+ datasheet says EAR99, which **conflicts** | [S:R9, R10, R11, R12] (vendor) |
| Teledyne FLIR Hadron 640R | Boson 640×512 + 64 MP RGB | — | 56 g | 1.8 W | 60 Hz USB/MIPI | [S:R13] (vendor) |

- **Failure modes:**
  - Thermal crossover around dawn and dusk, when land and water contrast vanishes [E].
  - Wet monsoon scenes are thermally flat [E].
  - Over water, thermal is *better* than RGB for shorelines (water is thermally distinct), but the open water itself is still featureless [E].
- **Export:** confirm the ECCN with the vendor. The 9 Hz export variant is too slow for VIO at 18 m/s. At 9 Hz the frame-to-frame motion is 2 m ≈ 4 px at 0.54 m GSD (640 px at 300 m) [P], which is workable for map-matching but marginal for VIO [E].
- **Verdict:** **USEFUL** by day (haze robustness, a second matching modality); **ESSENTIAL for the night variant**.

### 4.5 Polarimetric (skylight compass, zenith-pointing)
- **Measures:** the angle of polarization across the sky, which gives the solar meridian. Combined with the ephemeris, time and attitude, that is an **absolute heading** that is passive, unjammable and independent of the magnetic field.
- **Evidence:**
  - Ma et al. 2015: solar-meridian error 0.27 ° clear, 0.38 ° cloudy I and 0.41 ° cloudy II. The paper states max error <0.5 ° even on cloudy days. Ground test with a fisheye CCD [S:R31 (indep.)]. Table 3 was confirmed verbatim from the full text. The method without cloud pre-treatment reached 1.86 ° in cloudy II. Caveat: the tests were static, at a solar elevation of only 2.27–6.87 °, so **midday high-sun performance is untested** [S:R31].
  - Pixelated polarization compass: max 0.37 °, static [S:R32].
  - Drone-mounted, dusty conditions: RMSE about 0.51 ° [S-summ:R33].
  - Polarization/INS in a vehicle: RMSE 1.58 ° [S-summ:R34].
- **Products:** Lucid Triton TRI050S-PC (IMX250MZR, 2448×2048, 22 fps, global shutter, 67 g, 2.5 W at 12–24 V, USD 2,120) [S:R14, R15] (vendor). A bare IMX250MZR board would be lighter (NV).
- **Failure modes:**
  - Sun near zenith: a solar elevation near 90 ° in Indian summer at noon makes the pattern degenerate [E].
  - Thick overcast: the degree of polarization collapses [S:R31].
  - Tilt: cruise pitch is about 20–40 ° (§5.6), so a body-fixed "zenith" camera is 20–40 ° off zenith for most of the flight. It needs attitude compensation (the IMU gives roll and pitch to 0.01–0.1 ° [E]), or a mount pre-tilted to cruise pitch.
  - Propeller occlusion: a sky-facing fisheye on a multirotor sees the rotor disks at the edge of its field of view. Mask those pixels or raise the camera on a mast [E].
  - 180 ° ambiguity: the solar meridian has two directions. The magnetometer or IMU heading must resolve it [E].
  - Haze and aerosols: Ma et al. note that under high aerosol loads Mie scattering can turn the polarization angle *parallel* to the scattering plane, in which case "it will fail" to give heading. They suggest using wavelengths longer than visible [S:R31]. Indo-Gangetic haze and crop-burning smoke make this a real risk; regional aerosol levels are NV [E].
  - Night: fails.
  - Terrain-independent, so it works over water. This is its key value.
- **Evidence quality:** the quantitative figures are ground or static tests [S:R31, R32]. The only drone-mounted figure (0.51 °) is [S-summ]. No independent multirotor flight test at cruise tilt was found.
- **Budget:** 0.3–0.5 ° absolute heading caps the heading term at the far waypoint to 52–87 m in the no-fix fallback [P:C2]. Without it, the fallback heading term at 10 km is the take-off heading error plus the gyro ramp: 54–120 m for ψ₀ = 0.3–0.66 ° [P:C19].
- **Integration:** companion computer → heading inside `ODOMETRY` (PX4 `EKF2_EV_CTRL` yaw bit [S:R71]) or ArduPilot ExternalNav yaw [S:R72].
- **Verdict: USEFUL (optional add-on to Suite B, included in C).** It is the only daytime absolute heading that is independent of terrain and works over water, but the drone-flight evidence is too thin to carry the main budget. §7.5 therefore budgets *without* it and shows it as an improvement.

### 4.6 Event camera
IMX636: 1280×720, <100 µs latency at 1000 lux, >86 dB (>120 dB wide), EVK4 40 g without optics [S:R16, R17] (vendor). At this altitude the image rates are tiny (C7), so the latency and anti-blur advantages are irrelevant. No high-altitude outdoor event-VIO evidence was found (searched; none). **OPTIONAL / research.**

### 4.7 Multispectral
RedEdge-P: about 350 g with DLS2, 7 W average, 10 W peak (retailer) [S:R21]. It adds bands the reference map does not have. **REJECTED.**

### 4.8 Gimbal or fixed mount
VIO needs a rigid, calibrated camera–IMU extrinsic. A gimbal makes that extrinsic time-varying and adds 100–300 g [E, NV].

A multirotor cruises nose-down at about 20–40 ° at 18 m/s (§5.6 [S:R84]). A camera hard-mounted to look straight down in hover would therefore look 20–40 ° forward of nadir for most of the flight. Warping that in software is fine for flat ground, but it stretches the far side of the image (GSD degrades as 1/cos² of the off-nadir angle [P]).

The mount is therefore:
- a **hard mount, pre-tilted backward by the planned cruise pitch**, so the camera is nadir in cruise;
- on a **vibration-isolated plate** carrying the tactical IMU and both rangefinders, so all extrinsics are fixed and one calibration covers them;
- with the residual tilt (from gusts, climb or descent) removed in software using IMU attitude.

In hover the camera then looks 20–40 ° aft, which is acceptable because cruise is where the navigation happens [E]. Apply the same pre-tilt to the rangefinders [P:C18].

**Wind changes the pitch per leg.** On an out-and-back route in a steady 10 m/s wind, holding 18 m/s ground speed needs 28 m/s airspeed one way and 8 m/s the other. That is roughly **41 ° vs 4 °** of pitch [P:C20, simplified model]. No single fixed tilt is right for both legs, so:
- pre-tilt to the **mean** cruise pitch expected for the mission;
- correct the residual (up to about ±20 °) in software from IMU attitude. That means rotating to nadir before matching and cosine-correcting the rangefinder, which leaves 0.06 % [P:C20];
- accept up to about 20 ° of obliquity on the worse leg. It costs some GSD (1/cos² 20° ≈ 1.13×) and some matching robustness [P][E].

A single-axis, encoder-read pitch mount is an alternative if the wind envelope is large. Its angle is *measured*, not estimated, so the camera–IMU extrinsic stays known [E, NV].

**Climb and landing obliquity.** With the main camera pre-tilted, it looks 20–40 ° aft during the vertical climb from take-off and the final descent. The "home anchor" images captured during climb would be oblique, which hurts precision return and landing. In Suite B, the **level-mounted backup camera** (§7.2) takes those home-anchor and landing images near-nadir. Alternatively, fly a short cruise-speed pass over home after the climb to capture anchors with the main camera [E].

**Gimbal REJECTED.**

---
## 5. Height above ground, barometer and air data

### 5.1 Why height is the scale sensor
For a nadir camera, v = ω·h, so δv/v = δh/h. Scale error is height error divided by height. At 300 m, 1 % means σh ≤ 3 m. VIO's own scale is weakly observable in constant-velocity cruise: "monocular VIO can only observe the motion scale when the acceleration is not constant" [S:R60]. An external range is therefore what observes scale [P][S:R60].

### 5.2 Laser rangefinders

| Product | λ | Range (conditions) | Accuracy | Rate | Mass | Power | Interface and autopilot | Source |
|---|---|---|---|---|---|---|---|---|
| LightWare **GRF-500** | 905 nm, Class 1M | 0.2–500 m at **40 % albedo, 23 km visibility, 4×4 m target**, 5 Hz | ±0.5 m (1σ) | 0.5–10 Hz | **10.7 g** | 0.6 W (120 mA at 5 V) | UART/I²C. PX4 `lightware_grf_serial` (custom build); ArduPilot 4.7 `RNGFND1_TYPE=45` | [S:R23, R73] (vendor, **preliminary** spec) |
| ERDI **LRF0305C** | 1535 nm, Class I | ≥800 m at 30 %, 0.2×0.3 m target; ≥3000 m at 30 %, 2.3×2.3 m; min ≤10 m | ±1 m | 1–10 Hz | ≤14 g | ≤0.9 W at 1 Hz, <1.5 W at 10 Hz | UART TTL. **No autopilot driver**; goes through the companion computer → `DISTANCE_SENSOR` | [S:R25] (vendor) |
| LightWare SF30/D | 905 nm, Class 1M | 0.2–200 m | NV | up to 20 kHz | 35 g | NV | Serial/I²C | [S:R22] (vendor) |
| Benewake TF03-180 | 905 nm | 180 m at 90 %, 70 m at 10 %; 130 m / 50 m at 100 klux | repeatability <3 cm | NV | 77–92 g by revision | ≤0.9 W | UART/CAN | [S:R24] (vendor) |

- **Range margin [P/E].** NIR reflectance of green vegetation is high, but bare soil and wet ground are lower [E]. The GRF-500 rating assumes 40 % albedo. At 500 m AGL over dark soil it is at or beyond its limit, so plan GRF-500 for ≤400 m AGL and carry the 1535 nm unit for 400–500 m [E].
- **Terrain effects:**
  - **Farmland:** it ranges to canopy top, not ground. That is consistent with what the camera sees, since the camera also images canopy, so this is acceptable [E].
  - **Villages:** roof and ground jumps of 3–10 m cause scale spikes of 1–3 % at 300 m [P]. Median-filter them and gate on the camera's homography.
  - **Water:** a specular surface. At exactly nadir, calm water can return a *strong* specular echo. A few degrees of tilt sends the beam away (no return), and rippled water gives a weak diffuse return [E]. Behaviour therefore swings with attitude and wind, which makes it **unreliable**. Fall back to the barometer, which works because the water level comes from DEM or map [E].
  - **Tilt:** an uncorrected 5 ° tilt gives a 0.38 % cosine error, and 20 ° (cruise pitch) gives 6.0 % [P:C18]. Pre-tilt the mount to cruise pitch and correct the residual with IMU attitude.
- **Emission and detectability:** it is an active emitter. A 905 or 1535 nm pulse aimed straight down has a footprint of 0.2–4 m [P:C12], so it is detectable only by a sensor directly below the aircraft looking up. That is far less exposure than a radar altimeter, whose 24 GHz emissions can be picked up from a wide area by RF receivers [E]. A 1535 nm laser is invisible to silicon cameras; 905 nm is visible to NIR-sensitive cameras [E]. It is not jammable in any practical sense, though a laser dazzler is theoretically possible [E].
- **India/export:** LightWare (South Africa) and ERDI (China) are commercially available; CN sourcing may conflict with defence procurement rules [E]. An Indian or Israeli module alternative is NV.
- **Verdict:** **GRF-500 ESSENTIAL** (it alone makes metric scale observable to 0.1–0.17 % [P:C11]); **1535 nm km-class USEFUL**, as a redundant second LRF and for 500 m operation.

### 5.3 Radar altimeters
Ainstein US-D1: 24 GHz, 0.5–50 m, ±6 cm. US-D Pro: 120 m [S:R26]. Nanoradar NRA24: 0.1–50 m, ±2 cm [S:R27]. Their range is 4–10× too short, and they are RF emitters that are detectable and jammable. **REJECTED.**

### 5.4 Scanning lidar
SPRIN-D's winning system used a Livox Mid-360 at <25 m AGL to match DEM height gradients [S:R58]. The point density and range are wrong for 200–500 m, and the mass is wrong for this airframe [E]. **REJECTED.**

### 5.5 Barometer
- DPS310: relative ±0.06 hPa (±0.5 m), absolute ±1 hPa (±8 m), 0.5 Pa/K [S:R28].
- ICP-20100: 0.4 Pa RMS noise, ±0.5 Pa/°C, and marked end-of-life [S:R29].
- **Role:** the vertical channel, holding height over water, and cross-checking the LRF.
- **Weather drift:** 1 hPa ≈ 8 m [S:R28], so a 1 hPa synoptic change over 20 min would show up as an 8 m height error. Fixes over known terrain and the LRF bound this [E].
- **Propwash and dynamic pressure at 18–20 m/s:** ½ρv² = 0.5·1.2·20² = 240 Pa [P], which is a large potential static-pressure error. It needs static-port design and the EKF baro dynamic-pressure compensation [S:R30].
- **Verdict: ESSENTIAL** (already on the flight controller).

### 5.6 Pitot on a multirotor
A multirotor flies nose-down at about 20–40 ° pitch at 18–20 m/s (below), rotor inflow contaminates the flow, and airspeed ≠ ground speed (wind). **REJECTED.**

**Cruise pitch, from flight-test evidence [S:R84].** Theys & De Schutter (2020) flew a 2.13–2.50 kg quadcopter with a 1 m diagonal:
- 20 m/s at 45 ° pitch (2.13 kg, 40 cm body);
- about 27 m/s at 45 ° (2.50 kg, 25 cm body);
- the equivalent frontal area stayed constant from 5 ° to 45 °. That validates tan θ ∝ V² [P].

Scaled to 18 m/s, those airframes need 24 ° and 39 °; at 20 m/s, 29 ° and 45 °. A heavier, more streamlined 5 kg airframe may need less, but the real airframe is unknown (NV). **Planning range: about 20–40 °.** Upwind in a 10 m/s wind (28 m/s airspeed) the same data imply 47–63 °, beyond their tested 45 ° envelope. A 10 m/s headwind at 18 m/s ground speed is therefore probably **infeasible**, not just costly (Q7).

### 5.7 Rotor-drag velocity model
In a multirotor, body-frame horizontal specific force ≈ −k·v_air. PX4 EKF2 fuses this "drag specific force" to estimate wind and constrain velocity [S:R30]. It works during vision outages, but needs a wind estimate, and wind is only observable when another velocity source exists (VIO before the gap) [E]. Budget: 0.5 m/s velocity error gives 28 m per km [P:C15]. **USEFUL (software).**

---

## 6. Heading sensors

| Sensor | Absolute? | Reported accuracy | Day | Night | Over water | Passive | Mass and power | Verdict |
|---|---|---|---|---|---|---|---|---|
| Magnetometer (RM3100) | Yes (magnetic) | Motor-field error 0.03–0.83 ° [P:C10] from 21–574 nT interference [S:R39]. Field practice is about ±2 ° [S:R42, R80] | ✓ | ✓ | ✓ | ✓ | grams | **USEFUL as a cross-check** |
| Sun compass (fisheye) | Yes | about 2.4 ° (camera only) [S:R35] | ✓ (sun visible) | ✗ | ✓ | ✓ | camera | OPTIONAL |
| Polarization compass | Yes | 0.27 ° clear / 0.41 ° cloudy (ground) [S:R31]; about 0.51 ° on a drone [S-summ:R33] | ✓ (not with the sun overhead) | ✗ | ✓ | ✓ | 67 g, 2.5 W (Triton) [S:R15] | **USEFUL** (optional in B; in C) |
| Daytime SWIR star tracker | Yes | Arcsec claims are high-altitude or simulation; micro-drone algorithm 0.1–0.5 ° expected [S:R37, R38] | ? | ✓ | ✓ | ✓ | NV | **REJECTED** (no low-altitude day evidence) |
| Night star / celestial (Stelion) | Yes | 0.1 ° (vendor) | ✓ (claimed) | ✓ | ✓ | ✓ | <170 g, ≤3 W (vendor) | OPTIONAL (night), NV [S-summ:R36] |
| Map-derived heading | Yes | 0.3–0.8 ° [P:C13] | ✓ | thermal only | ✗ | ✓ | software | **ESSENTIAL** |
| Gyrocompassing | Yes | 0.2 ° FOG; ≥3 ° MEMS [P:C8]; about ±3 ° in practice [S:R42] | ✓ | ✓ | ✓ | ✓ | FOG 0.7 kg | **REJECTED** (MEMS cannot; FOG too heavy) |

### Magnetometer, in detail
- RM3100 noise is 15–30 nT depending on cycle count [S:R40]. Sensor noise is not the limit; the airframe is.
- Interference rises with motor current, even at 1 A [S:R39], and changes with throttle. At cruise throttle, a current-indexed compensation is needed [E].
- Over villages, steel structures and power lines create local anomalies [E]. Declination (Hyderabad 2017: 0°38.2′ [S:R41]) must come from WMM2025 for the area.
- It is spoofable only by a local magnetic source, which is impractical at 200–500 m AGL [E].
- **Verdict:** USEFUL for gross-error detection, for example catching a polarization 180 ° ambiguity or a VIO yaw jump. Not trusted for sub-degree heading.

---

## 6b. Optical-flow modules

| Product | Lidar range | Flow spec | Notes | Source |
|---|---|---|---|---|
| MicoAir MTF-01 | 8 m at 90 % / 600 lux; 5 m at 60 klux | 7 m/s at 1 m; 42 ° FOV | — | [S:R43] (vendor via ArduPilot docs) |
| ARK Flow | Broadcom AFBR, `RNGFND1_MAX=30` example | Works from 80 mm "to infinity"; >9 lux | — | [S:R44] |
| Holybro H-Flow | — | — | Setup guide sets `SENS_FLOW_MAXHGT=30` | [S:R46] |
| PX4 default | — | `SENS_FLOW_MAXHGT` default 3.0 m, range about 1–25 m | — | [S:R45] |

- At 300 m the flow rate is 0.067 rad/s [P:C7], well within sensor rate limits. The problem is the onboard rangefinder (≤30 m) and the tiny low-res imager, not the flow rate.
- The PX4 flow-fusion path is gated by `SENS_FLOW_MAXHGT` (max about 25 m) [S:R45].
- **REJECTED for cruise.** The main nadir camera does the same job at altitude. A flow module may still help the take-off and landing phases (OPTIONAL) [E].

---

## 6c. Compute ("sensor processor")

| Option | AI compute | Power | Mass | Notes | Source |
|---|---|---|---|---|---|
| Jetson Orin NX 16 GB | 100 TOPS (sparse); "Super" mode up to 157 TOPS | 10–25 W; Super 10–40 W | Module 69.6×45 mm; about 120 g with carrier and heatsink (Aerium Lumen) | 8× A78AE, 1024-core Ampere | [S:R47, R52] (vendor) |
| Jetson Orin Nano Super | 67 TOPS sparse / 33 dense | 7–25 W | Similar carrier; ARK PAB carrier 160 g with Jetson and heatsink | USD 249 dev kit | [S:R48, R51] |
| ModalAI VOXL 2 | 15 TOPS NPU | 0.1–7 W (product page) / 0.5–8 W (feature matrix) | **16 g** | QRB5165. PX4 can run on-board; native VIO stack | [S:R49] (vendor) |
| Raspberry Pi 5 + AI HAT+ (Hailo-8) | 26 TOPS | Hailo-8 chip 2.5 W (vendor); system NV | NV | PCIe Gen3 | [S:R50] |

**Workload sizing [E]:**
- VIO at 20 Hz on 1.6 MP is CPU-class. ORB-SLAM3 runs on CPU [S:R61], and SPRIN-D ran everything on an Intel NUC i7 without a GPU [S:R58].
- Learned map-matching (MASt3R/LoFTR-class) is GPU-class. DPVO needs <3 GB VRAM [S:R61]. A zero-shot matcher (GIM) + particle filter averaged 5.02 m error [S:R64]; its onboard frame rate is NOT VERIFIED.
- Fix rate needed: one fix per ≤2 km means one per 110 s at 18 m/s [P]. So **≥0.1 Hz of map-matching is sufficient**. Running 1 Hz gives retries over poor texture.

**Recommendation:** Orin NX 16 GB (A, B, C). VOXL 2 is the mass-optimised alternative if the matcher can be quantised for its NPU (NV).

**India/export:** Jetson modules are commercially available in India through distributors [E, NV]. High-end GPU exports are subject to US controls on some destinations; Orin edge modules are not believed to be restricted for India (NV).

**Emission:** none, but EMI from the companion computer can disturb the magnetometer and GNSS. Use shielding and separation [E].

---

## 6d. Exotic or deliberately rejected

| Option | What it would give | Why it is out | Source |
|---|---|---|---|
| Signals of opportunity (LTE/5G, FM, Starlink LEO) | Pseudoranges. LTE UAV flight: 8.03 m RMSE (BYU 2025); Starlink UAV first demo, 500 m path | **Violates the "no external signals of any kind" constraint**. Also jammable or deniable by the same adversary, and coverage is uncertain over rural India | [S:R57] |
| Quantum magnetic-anomaly nav | 22 m final error (0.006 %) best case, ≥11× better than a velocity-aided INS (vendor paper) | Trials were in a Cessna 208B over 6700 km. SWaP not shown at multirotor scale. Multirotor motor fields of 21–574 nT [S:R39] swamp the anomaly signal. Map is EMAG2v3, 2′ at 4 km altitude, with no predicted values where unsurveyed; Indian high-resolution aeromagnetic data access is NV | [S:R53, R54] |
| Gravimetry / gradiometry | Map-matched position | "Small signals of the gravity variations"; quantum sensors at an early stage; no small-UAV evidence | [S:R55] |
| SAR | All-weather imaging for map-matching | Smallest IMSAR NSP-2 is about 2.1 kg and <56 W, excluding processing. It is an RF emitter, the most detectable option here | [S:R56] |
| Terrain-referenced nav (radar or LRF profile vs DEM) | Position from height profile | Degrades on "flat and repetitive terrain" [S:R76]. Indo-Gangetic farmland is flat [E]. Still useful as **software** over hilly segments with the same LRF | [S:R76] |

---
## 7. Sensor suites

**Payload allowance assumption.** I assume a **1.0 kg navigation-payload allowance** on a 5 kg AUW airframe that must cruise 18–20 m/s for 20 min [E, NV]. This is the most important airframe question (§8, Q1). Flight-controller sensors (consumer IMU, barometer, magnetometer) already exist and are counted as 0 g. Masses marked "est." are my estimates (NV).

### 7.1 Suite A: Minimal (daytime, texture-rich routes)

| Item | Mass | Power | Source |
|---|---|---|---|
| Nadir GS camera (RPi GS, IMX296) + lens | 41 g + 30 g est. | about 1 W est. | [S:R18]; lens NV |
| GRF-500 LRF | 10.7 g | 0.6 W | [S:R23] |
| Orin NX 16 GB + carrier + heatsink | about 120 g | 15–25 W | [S:R47, R52] |
| Isolation plate, cabling, mounts | 60 g est. | — | [E] |
| **Total** | **≈ 0.26 kg** | **≈ 17–27 W** | Margin ≈ 0.74 kg of the assumed 1.0 kg |

### 7.2 Suite B: Balanced (**recommended**, daytime, any route)
Suite A plus:

| Item | Mass | Power | Source |
|---|---|---|---|
| Epson M-G370PDS0 tactical IMU (on the camera plate) | 10 g | 0.05 W (16 mA at 3.3 V) | [S:R3] |
| 1535 nm LRF (LRF0305C), second ranger | 14 g | 0.9–1.5 W | [S:R25] |
| Backup GS camera (second RPi GS / IMX296), **level-mounted** for hover, wide lens | 41 g + 30 g est. | about 1 W est. | [S:R18]; lens NV |
| Hardware camera trigger and time-sync wiring | (in cabling) | — | [P:C17] |
| Extra cabling and pre-tilted mounts | 40 g est. | — | [E] |
| **Total (core)** | **≈ 0.39 kg** | **≈ 20–30 W** (≈2.2–3.3 % of flight energy [P:C16]) | Margin ≈ 0.61 kg |
| *Optional:* zenith polarization camera (Triton TRI050S-PC) + fisheye | +67 g + 30 g est. | +2.5 W | [S:R15]; USEFUL, see §4.5 |
| **Total with polarization** | **≈ 0.49 kg** | **≈ 22–32 W** | Margin ≈ 0.51 kg |

**Why a backup camera.** Without it, the single nadir camera is a single point of hardware failure: losing it loses both VIO and map-matching. The backup (about 71 g, 1 W) is level-mounted, so it is off-nadir by the cruise pitch in cruise but near-nadir in climb, hover and landing. It can therefore:
1. take over VIO and map-matching (degraded by obliquity) if the main camera fails;
2. capture near-nadir home-anchor and landing images (§4.8).

**Camera-out contingency (if both cameras fail):** hold heading on the tactical IMU and return on IMU + baro + LRF + drag model. That costs 56–111 m per 2 km and **278–556 m over 10 km** [P: e_v 0.5–1 m/s]. This is a "get home safely" mode, not an in-budget mode.

### 7.3 Suite C: High-robustness / night-capable
Suite B (including the polarization compass) plus:

| Item | Mass | Power | Source |
|---|---|---|---|
| Hadron 640R (thermal 640×512 + RGB) on a **single-axis, encoder-read pitch mount**. It **replaces** the Suite B backup RGB camera as the second imager. At night it is the *primary* navigation camera, so the mount drives it to nadir in cruise (whatever the leg's pitch, 4–41 ° [P:C20]) and to nadir in climb, hover and landing. The angle is measured by the encoder, not estimated, so the camera–IMU extrinsic stays known | 56 g (−71 g backup) | 1.8 W | [S:R13] |
| Single-axis pitch servo + absolute angle encoder + bracket | 40 g est. | 1–2 W est. | [E, NV] |
| Orin NX in "Super" mode (two matchers, RGB + thermal) | same | 25–40 W | [S:R47] |
| Cabling | 20 g est. | — | [E] |
| Optional: night celestial heading (Stelion-class) | <170 g (vendor) | ≤3 W | [S-summ:R36], NV |
| **Total** | **≈ 0.54 kg** (0.71 kg with celestial) | **≈ 26–48 W** | Margin ≈ 0.29–0.46 kg. Suite B with polarization is 0.49 kg; swapping the 71 g backup camera for the 56 g Hadron and adding 20 g of cabling and the 40 g pitch mount gives 0.54 kg |

### 7.4 Coverage matrix (✓ = covers the failure, ◐ = partial, ✗ = fails or n/a)

| Failure mode ↓ / sensor → | Nadir RGB (VIO + map) | GRF-500 LRF | 1535 nm LRF | Baro | Tactical IMU | Polarization compass (optional) | Magnetometer | Thermal (C) | Drag model |
|---|---|---|---|---|---|---|---|---|---|
| Water crossing (≤2 km) | ✗ | ✗ (specular; attitude-dependent) | ◐ | ✓ height | ✓ attitude and heading (0.27–0.8 °) | ◐ heading (unproven in flight) | ◐ | ◐ shorelines | ✓ velocity |
| Featureless or uniform farmland | ◐ VIO / ✗ map | ✓ | ✓ | ✓ | ✓ | ✓ | ◐ | ◐ | ✓ |
| Seasonal map mismatch | ◐ (learned matchers) / ✗ | n/a | n/a | n/a | ✓ bridges gap | ✓ | ◐ | ◐ different modality | ✓ |
| Repetitive fields (aliasing) | ✗ false fix | n/a | n/a | n/a | ✓ gating | ✓ gating | ◐ | ◐ | ✓ gating |
| Heading drift | ✓ map yaw at each fix | ✗ | ✗ | ✗ | ✓ slow (best case) | ◐ absolute (ground-test evidence) | ◐ | ◐ map yaw | ✗ |
| Cruise pitch about 20–40 ° | ✓ with pre-tilted mount | ✓ pre-tilted (else 6–23 % [P:C18]) | ✓ pre-tilted | ✓ | ✓ | ◐ tilt compensation | ✓ | ✓ pre-tilted | ✓ |
| Camera–IMU timing | ✓ with HW trigger (else 0.2 m / 0.3 ° per 10 ms [P:C17]) | n/a | n/a | n/a | ✓ clock master | ◐ | n/a | ✓ with HW trigger | n/a |
| Wind: pitch differs per leg (4–41 °) | ◐ software de-tilt, up to about 20 ° obliquity [P:C20] | ✓ cosine-corrected (0.06 %) | ✓ | ✓ | ✓ attitude source | ◐ | ✓ | ◐ | ◐ needs wind estimate |
| Primary camera hardware failure | ✗ → **backup level camera** (B) / Hadron (C) takes over, degraded | ✓ | ✓ | ✓ | ✓ heading hold | ◐ | ◐ | ✓ (C) | ✓ velocity (278–556 m per 10 km) |
| Climb and landing (main camera looks aft) | ◐ oblique → backup level camera near-nadir | ✓ | ✓ | ✓ | ✓ | n/a | n/a | ✓ (C, encoder mount driven to nadir) | n/a |
| Scale drift | ✗ (unobservable in cruise) | ✓ | ✓ | ◐ (+DEM, 0.8–3.4 %) | ✗ | ✗ | ✗ | ✗ | ◐ |
| Vibration / rotational blur | ◐ (≤1 ms exposure) | ✓ | ✓ | ◐ propwash | ◐ isolation | ✓ (low rate) | ◐ | ◐ | ✓ |
| Night | ✗ | ✓ | ✓ | ✓ | ✓ | ✗ | ◐ | ✓ | ✓ |
| Haze, smoke, dust | ◐ | ◐ | ✓ (1535 nm better [E]) | ✓ | ✓ | ✓ (dusty 0.51 ° [S-summ:R33]) | ✓ | ✓ | ✓ |
| Overcast | ◐ (low contrast) | ✓ | ✓ | ✓ | ✓ | ◐ (0.41 ° cloudy; fails if thick [S:R31]) | ✓ | ✓ | ✓ |
| Sun near zenith (Indian summer noon) | ✓ | ✓ | ✓ | ✓ | ✓ | ✗ degenerate [E] | ✓ | ✓ | ✓ |
| Weather pressure change | n/a | ✓ | ✓ | ✗ (1 hPa ≈ 8 m) | n/a | n/a | n/a | n/a | n/a |
| GNSS spoofing | immune | immune | immune | immune | immune | immune | immune | immune | immune |

**Reading the matrix:** every row has at least one ✓ in Suite B except **Night** (needs Suite C). Over **water with no recent map fix**, absolute heading rests only on the tactical IMU's hold: 0.27 ° best case, about 0.8 ° realistic [P:C9]. The optional polarization compass is the only potential improvement there, and it is unproven in flight.

### 7.5 Error budgets (1σ, horizontal)

**One consistent model (revision 2).** VIO's along-track drift is split into three **non-overlapping** terms, so nothing is counted twice:

e = RSS( σ_fix , s·L , L·sin δψ , r·L )

| Term | Meaning |
|---|---|
| L | Distance since the last absolute fix (2 km nominal) |
| σ_fix | Error of that fix |
| s | Scale error. Set by the LRF: 0.17 % [P:C11] |
| δψ | Heading error since the fix. Set by map yaw at the fix plus the IMU hold [P:C9, C13] |
| r | **Residual** translational drift not explained by s or δψ: feature-track noise, bias random walk, timing. I take r = 1–2 % of L [E]. Range-aided VIO has shown <0.6 % *total* drift [S:R60], so 1 % is moderately conservative and 2 % brackets the brief's vendor figure |

During vision outages (water), the r and s terms are replaced by velocity error × time: e_v·L/v [P:C15]. Every row was computed in [calcs/calcs2.py](calcs/calcs2.py), and the outputs match.

| Case | Inputs (source) | 10 km waypoint | Home (20 km) | Meets 100 / 200 m? |
|---|---|---|---|---|
| **A nominal** | σ_fix 25 m (range 5–31 m [S:R58, R59, R64]); s 0.17 %; δψ 1 ° (consumer IMU, map yaw only) [E]; r 1–2 % | **48–59 m** | **48–59 m** (if the last leg has a fix) | ✓ / ✓ |
| A, 2 km water before waypoint | e_v 1 m/s (consumer IMU, poor wind estimate) [E]; δψ 1.5 ° | **125 m** | 125 m | ✗ / ✓ |
| A, no map fixes at all | s 0.17 %; δψ 1–2 °; r 1 % over 10 km | **202–363 m** | Constant parts cancel; time-varying parts NV | ✗ / ? |
| **B nominal** (no polarization) | σ_fix 20 m; s 0.17 %; δψ 0.5–0.8 ° (map yaw at fix + tactical IMU hold [P:C9, C13]); r 1–2 % | **33–53 m** | **33–53 m** | ✓ / ✓ |
| B, 2 km water before waypoint | e_v 0.5 m/s (tactical IMU + drag model with a pre-gap wind estimate) [E]; δψ 0.5–0.8 ° | **62–65 m** | 62–65 m | ✓ / ✓ |
| B, no map fixes at all (fallback) | s 0.17 %; heading = take-off ψ₀ 0.3–0.66 ° (full effect) RSS gyro ramp 0.8–2.4 °/h (half effect, 12–35 m) [P:C19]; r 1 % | **115–157 m** (ψ₀ 0.3 ° gives 115–119 m; 0.5 ° gives 134–138 m; 0.66 ° gives 154–157 m) | Better than the waypoint, because constant ψ₀ and s cancel [P §2]; estimated 50–150 m [E] | ✗ / ✓ likely |
| B + polarization, no fixes | Absolute heading 0.3–0.5 ° [S:R31] (ground-test evidence) replaces ψ₀ + ramp | **114–134 m** | as above | ✗ (marginal) / ✓ likely |
| Camera-out contingency (both cameras failed) | e_v 0.5–1 m/s over the remaining distance [P] | up to 278–556 m per 10 km | — | ✗ / ✗ (safe-return mode only) |
| **C night** | Thermal camera held at nadir by the encoder pitch mount (a level mount would be 20–40 ° oblique in cruise and would invalidate this row); σ_fix 30–50 m (thermal-to-daytime-orthophoto matching; about 7 m in research [S:R66], heavily derated because cross-modal matching is immature [E]); s 0.17 %; δψ 0.5 °; r 2–3 % (thermal VIO, lower texture) [E] | **53–80 m** | 53–80 m | ✓ / ✓ |
| C day | same as B + polarization | 33–53 m | 33–53 m | ✓ / ✓ |

Worked examples [P]:
- B nominal, r = 1 %, δψ = 0.5 °: √(20² + 3.4² + 17.5² + 20²) = **33.4 m**. With r = 2 % and δψ = 0.8 °: √(20² + 3.4² + 27.9² + 40²) = **52.8 m**.
- B no-fix, ψ₀ = 0.5 °, b = 2.4 °/h: heading term = √(87.3² + 35.0²) = 94 m. Total = √(17² + 94² + 100²) = **138 m**. (Revision 2 wrongly applied the end-of-flight 0.8 ° over the whole leg and got 173 m.)
- C night, worst case: √(50² + 3.4² + 17.5² + 60²) = **80.1 m**.

### 7.6 Single weakest point per suite

| Suite | Weakest point | Why |
|---|---|---|
| A | **Heading and velocity during any vision outage.** With a consumer IMU and no absolute heading, a 2 km water crossing alone exceeds 100 m | [P:C9, C15] |
| B | **Availability of absolute map fixes** (season and crop mismatch, aliasing). Without fixes the far-waypoint error is 115–157 m, set mainly by take-off heading accuracy [P:C19] (114–134 m with the optional polarization compass). The sensor suite is adequate; the map and matcher are the risk. Second: take-off heading ψ₀ and the real in-flight gyro bias. Third (hardware): main-camera failure, now mitigated by the level backup camera, though the both-cameras-out return is only a safe-return mode | [S:R59, R61, R65] [P:C9] |
| C | **Thermal-to-orthophoto matching maturity at night**, plus the export licensing of 60 Hz thermal | [S:R10, R66] |

---

## 8. Open questions and assumptions

| # | Assumption I made | If it changes… | Effect on sensor choice |
|---|---|---|---|
| Q1 | 1.0 kg nav-payload allowance at 5 kg AUW and 18–20 m/s for 20 min | <0.3 kg | Suite A, or Suite B core with VOXL 2 (16 g) instead of Orin and no 1535 nm LRF |
| Q1 | (same) | >1.2 kg | A small FOG becomes thinkable (0.7 kg [S:R5]). It allows gyrocompass alignment (0.2 ° [P:C8]) and removes the initial-heading problem |
| Q2 | Day-primary mission | Night required | Suite C. Thermal becomes essential and the polarization compass is useless. Add night celestial heading (vendor 0.1 °, NV) |
| Q3 | Return path retraces the outbound | Different return route | Outbound images cannot serve as a self-made map. Need full orthophoto coverage of both legs. Constant-error cancellation at home still holds only for a closed loop [P] |
| Q3b | (same) | Return retraces outbound | Outbound keyframes become a **fresh, same-day map** for the return. That removes season mismatch and is a strong argument for an onboard keyframe database [E] |
| Q4 | Imagery is ≥1 season old (Cartosat-3 0.28 m GSD; geometric accuracy <25 m RMSE stated for the 45 cm product [S-summ:R68]) | Recent imagery (<1 month) | The σ_fix assumption of 20 m holds. With old imagery the map's own geolocation (<25 m RMSE) is **as large as the whole σ_fix budget**, so bias-correct with surveyed GCPs |
| Q5 | Use of high-resolution imagery or DEM is legal for this user | — | DST 2021 guidelines: finer than 1 m horizontal / 3 m vertical must be held by Indian entities and stored in India [S:R67]. For a defence integrator, procurement via NRSC and on-premises storage is fine [E] |
| Q6 | Water crossings ≤2 km | Longer crossings (reservoirs, rivers in flood) | Need better velocity during the gap: a calibrated drag model, a FOG, or route planning around water. Coasting costs 28 m/km at 0.5 m/s [P:C15] |
| Q7 | Wind ≤10 m/s steady. **State this as a mission-level assumption in the interview**: holding 18 m/s ground speed into a 10 m/s headwind needs 28 m/s airspeed, which a 5 kg multirotor probably cannot sustain for long [E, NV] | Any steady wind | Pitch differs per leg (illustratively ~4 ° vs ~41 ° at 10 m/s [P:C20]). Pre-tilt the day camera to the mean and correct the residual in software; the Suite C thermal camera uses its encoder mount. If the airframe cannot hold the airspeed, the 20-min timeline and energy budget break before navigation does. The wind limit is an airframe and mission constraint, not a sensor one |
| Q7 | (same) | Gusty or strong | The drag-model velocity error grows. Obliquity >20 ° degrades matching; consider a single-axis encoder-read pitch mount [E]. The polarization camera needs a wider tilt tolerance |
| Q13 | Take-off heading ψ₀ ≤0.5 ° (GNSS dual-antenna cross-checked against a surveyed azimuth) | Worse (e.g. 0.66 ° from the first map fix) | No-fix fallback grows from about 134 m to about 157 m [P:C19]. Initial-heading procedure is a first-order design item |
| Q8 | Cruise AGL 300 m | 500 m | GRF-500 is at its rated limit (40 % albedo [S:R23]), so the 1535 nm LRF becomes primary. GSD is 0.40 m [P:C6], which reduces map-match precision |
| Q8b | (same) | 200 m | Smaller footprint (231 m), so more frames contain only one crop field. Higher aliasing risk [E] |
| Q9 | Initial heading available at take-off (dual-antenna GNSS cross-checked against a surveyed azimuth) | Not available | The first map fix after climb sets heading (0.66 ° in-image [P:C13]). The first leg must be over a texture-rich area |
| Q10 | No hover or loiter segments | Long hovers | VIO scale and bias observability change. The LRF still fixes scale. Barometer weather drift accumulates |
| Q11 | EMCON: LRF emissions acceptable | Strictly zero emissions | Drop both LRFs and accept baro + DEM scale (0.8–3.4 % [P:C11]). Budget fails unless map fixes are dense. This is the strongest argument to keep a narrow-beam 1535 nm LRF |
| Q12 | Copernicus DEM (DSM, <4 m LE90 [S:R69]) | CartoDEM or a better national DEM | The barometer fallback for scale improves (FABDEM India RMSE 2.8–6.0 m [S:R70]) |

---

## 9. References

All URLs were found through searches or fetches made during this research on 2026-11-21. Entries marked [S-summ] could not be opened directly (403/404 or login), so their figures came from search summaries.

| # | Title / description | URL |
|---|---|---|
| R1 | TDK InvenSense ICM-42688-P product page | https://invensense.tdk.com/products/icm-42688-p/ |
| R2 | Analog Devices ADIS16505 product page | https://www.analog.com/en/products/adis16505.html |
| R3 | Epson M-G370PDS0 brief sheet (rev. 2023-06-30, full spec table read); M-G370 series page | https://www.epsondevice.com/sensing/en/pdf/m-g370pds0_briefsheet_e_rev20230630.pdf ; https://global.epson.com/products_and_drivers/sensing_system/imu/g370 |
| R4 | VectorNav VN-200 product page | https://www.vectornav.com/products/detail/vn-200 |
| R5 | NovAtel / KVH 1750 IMU | https://novatel.com/products/gnss-inertial-navigation-systems/imus/kvh1750 |
| R6 | KVH P-1775 IMU listing (Military & Aerospace Electronics) | https://www.militaryaerospace.com/directory/components-power-electronics-sensors/sensors-inertial/product/14203016/kvh-industries-inc-p-1775-imu |
| R7 | Advanced Navigation Boreas D70/D90 | https://www.advancednavigation.com/inertial-navigation-systems/fog-gnss-ins/boreas/ |
| R8 | Boreas D70 catalogue (DirectIndustry) | https://pdf.directindustry.com/pdf/advanced-navigation/boreas-d70/231624-1154318.html |
| R9 | Teledyne FLIR Boson family | https://oem.flir.com/boson-family/ |
| R10 | Teledyne FLIR Boson (export classification) | https://flir.com/products/boson/ |
| R11 | Boson+ Product Datasheet Rev 114 | https://www.acalbfi.com/nl/file/16133/Boson-Plus-Product-Datasheet-Rev-114.pdf |
| R12 | Boson+ Datasheet | https://www.acalbfi.com/nl/file/16132/Boson-Plus-Datasheet.pdf |
| R13 | Teledyne FLIR Hadron 640R; Hadron 640R FAQ | https://www.flir.com/products/hadron-640r ; https://oem.flir.com/learn/discover/faq---everything-you-need-to-know-about-hadron-640r/ |
| R14 | Lucid Triton 5.0 MP Polarization (IMX250MZR) | https://thinklucid.com/?p=13472 |
| R15 | Edmund Optics: Lucid Triton TRI050S-PC | https://www.edmundoptics.com/p/lucid-vision-labs-tritontrade-tri050s-pc-sony-imx264-50mp-polarized-monochrome-camera/41828/ |
| R16 | Prophesee IMX636 Product Brief 2024 v3.0 | https://prophesee.ai/wp-content/uploads/2024/05/IMX636-Product-Brief-2024-v3.0.pdf |
| R17 | Prophesee EVK4 HD Brief 2026 | https://www.prophesee.ai/wp-content/uploads/2026/03/EVK4-HD-Prophesee-Evaluation-Kit-Brief-2026.pdf |
| R18 | Raspberry Pi Global Shutter Camera; product brief | https://www.raspberrypi.com/products/raspberry-pi-global-shutter-camera/ ; https://cdn.sparkfun.com/assets/6/8/6/a/c/23-03-03_Global_Shutter_Camera_Product_Brief_V3.pdf |
| R19 | Arducam 1.58MP IMX296 docs | https://docs.arducam.com/Raspberry-Pi-Camera/Native-camera/Global-Shutter/1.58MP-IMX296/ |
| R20 | Arducam Jetson Global Shutter Camera (AR0234) | https://docs.arducam.com/Nvidia-Jetson-Camera/Global-Shutter-Camera/Global-Shutter-Camera/ |
| R21 | MicaSense RedEdge-P (DSLRPros listing) | https://www.dslrpros.com/products/micasense-rededge-p-skyscout |
| R22 | LightWare SF30/D (Parallax) | https://www.parallax.com/?p=23384 |
| R23 | LightWare GRF-500 Preliminary Specifications (text extracted from the PDF); DigiKey highlight. No final datasheet found as of 2026-11-21; the Mouser listing (2025) repeats the preliminary figures | https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/7153/LightWareGRF500PreliminarySpecifications.pdf ; https://www.digikey.de/en/product-highlight/l/lightware-lidar/grf-500-laser-rangefinder |
| R24 | Benewake TF03 Datasheet V1.0 | https://cdn.sparkfun.com/assets/c/e/0/9/c/TF03_Datasheet_V1.0_EN.pdf |
| R25 | ERDI LRF0305C 1535 nm module | https://erdicn.com/products/1535nm-mini-eye-safe-laser-ranging-module |
| R26 | PX4 docs: Ainstein US-D1; US-D1 brochure | https://docs.px4.io/main/en/sensor/ulanding_radar ; https://www.sundance.com/wp-content/uploads/docs/US-D1-2024-Brochure.pdf |
| R27 | ArduPilot docs: Nanoradar NRA24 | https://ardupilot.org/copter/docs/common-rangefinder-nra24.html |
| R28 | Infineon DPS310 | https://www.infineon.com/cms/jp/product/sensor/pressure-sensors/pressure-sensors-for-iot/dps310/ |
| R29 | TDK ICP-20100 | https://invensense.tdk.com/products/smartpressure/icp-20100/ |
| R30 | PX4 docs: Using the ECL EKF (drag fusion, baro compensation) | https://docs.px4.io/v1.15/en/advanced_config/tuning_the_ecl_ekf.html |
| R31 | Ma et al., "An Evaluation of Skylight Polarization Patterns for Navigation", Sensors 2015. Table 3 confirmed via the Europe PMC full text | https://pmc.ncbi.nlm.nih.gov/articles/PMC4435192/ ; https://www.ebi.ac.uk/europepmc/webservices/rest/PMC4435192/fullTextXML |
| R32 | "Design and Calibration of a Novel Bio-Inspired Pixelated Polarized Light Compass", Sensors 2017 | https://doi.org/10.3390/s17112623 |
| R33 | "Polarized Compass Orientation Framework Based on Real-Time Discrimination of Heading Information in Harsh Weather" (IEEE) [S-summ] | https://ieeexplore.ieee.org/document/10747186 |
| R34 | "An enhanced polarization sensor/INS integrated navigation method with embedded UAV dynamics" [S-summ] | https://www.researchgate.net/publication/399687096 |
| R35 | "Heading Estimation via Sun Sensing for Autonomous Navigation" (Caltech thesis) | https://thesis.caltech.edu/10338/ |
| R36 | Stelion Systems celestial navigation (Unmanned Systems Technology, Oct 2026) [S-summ; fetch 403] | https://www.unmannedsystemstechnology.com/2026/10/celestial-navigation-technology-for-gnss-denied-environments/ |
| R37 | "Star-Tracker Algorithm for Smartphones and Commercial Micro-Drones" | https://www.researchgate.net/publication/339381617 |
| R38 | "Visible and short-wave infrared star tracker objective designs for UAV navigation" (JOSA A) | https://opg.optica.org/josaa/abstract.cfm?uri=josaa-43-9-1472 |
| R39 | Tuck et al. 2021, magnetic interference mapping of electric UAS (Geosci. Instrum.) | https://gi.copernicus.org/articles/10/101/2021/ |
| R40 | PNI RM3100 datasheet | https://www.digimax.it/media_import/COMPONENTI/PNI/SENSORI%20MAGNETICI/90053/90053_DS_001.pdf |
| R41 | CSIR-NGRI Hyderabad Magnetic Observatory Year Book 2017 (INTERMAGNET), annual means table | https://intermagnet.org/yearbooks/CSIR-NGRI-2017.pdf |
| R42 | "A Robust Localization Solution for an Uncrewed Ground Vehicle in Unstructured Outdoor GNSS-Denied Environments" | https://arxiv.org/pdf/2309.02569 |
| R43 | ArduPilot docs: MicoAir MTF-01 | https://ardupilot.org/copter/docs/common-mtf-01.html |
| R44 | ArduPilot docs: ARK Flow | https://ardupilot.org/plane/docs/common-arkflow.html |
| R45 | PX4 Firmware source: sensor_params_flow.c (SENS_FLOW_MAXHGT) | https://px4.github.io/Firmware-Doxygen/db/da2/sensor__params__flow_8c.html |
| R46 | Holybro H-Flow setup guide | https://docs.holybro.com/peripherals/dronecan-h-flow/setup-guide |
| R47 | NVIDIA blog: Jetson Orin NX 16GB; Jetson Orin page | https://developer.nvidia.com/blog/boost-edge-ai-performance-with-the-new-nvidia-jetson-orin-nx-16gb ; https://www.nvidia.com/en-us/autonomous-machines/embedded-systems/jetson-orin/ |
| R48 | Tom's Hardware: Jetson Orin Nano Super 67 TOPS | https://www.tomshardware.com/tech-industry/artificial-intelligence/nvidia-launches-new-usd249-ai-development-board-that-does-67-tops |
| R49 | ModalAI VOXL 2; VOXL 2 feature matrix | https://www.modalai.com/products/voxl-2 ; https://docs.modalai.com/voxl2-feature-matrix |
| R50 | Raspberry Pi AI HAT+; heise (Hailo power) | https://www.raspberrypi.com/products/ai-hat/ ; https://heise.de/-11136612 |
| R51 | PX4 docs: ARK Jetson PAB Carrier | https://docs.px4.io/main/en/companion_computer/ark_jetson_pab_carrier |
| R52 | CNX Software: Aerium Lumen Jetson carrier | https://www.cnx-software.com/2025/04/08/aerium-lumen-an-nvidia-jetson-carrier-board-for-drones-and-robots/ |
| R53 | Q-CTRL, "Quantum-assured magnetic navigation…" arXiv 2504.08167 | https://arxiv.org/pdf/2504.08167 |
| R54 | NOAA NCEI EMAG2v3 | https://www.ncei.noaa.gov/products/earth-magnetic-model-anomaly-grid-2 |
| R55 | "Integration of a high-fidelity model of quantum sensors with a map-matching filter…" arXiv 2504.11119 | https://arxiv.org/html/2504.11119v1 |
| R56 | IMSAR NSP-2 datasheet | https://www.imsar.com/wp-content/uploads/2023/09/NSP-2-Datasheet.pdf |
| R57 | "Performance Limits for Signals of Opportunity-Based Navigation" arXiv 2407.16426; GPS World Starlink UAV | https://arxiv.org/pdf/2407.16426 ; https://www.gpsworld.com/?p=114015 |
| R58 | Werner et al., "Kilometer-Scale GNSS-Denied UAV Navigation via Heightmap Gradients" (SPRIN-D), arXiv 2510.01348 | https://arxiv.org/html/2510.01348v1 |
| R59 | Kinnari, Verdoja, Kyrki, "Season-invariant GNSS-denied visual localization for UAVs", arXiv 2110.01967 | https://arxiv.org/html/2110.01967 |
| R60 | Delaune, Bayard, Brockers (JPL), "Range-Visual-Inertial Odometry: Scale Observability Without Excitation", arXiv 2103.15215 | https://arxiv.org/html/2103.15215 |
| R61 | Spagnolo, Dobrevski, Skočaj, "Evaluation of Monocular SLAM Systems on High-Altitude Nadir UAV Footage", arXiv 2608.18632 (2026) | https://arxiv.org/html/2608.18632 |
| R62 | "Low-Rate Cross-View Map Updates for Drift-Bounded Fixed-Wing VIO in GNSS-Denied Missions" Hajiyev, Yetgin, Aghazada, ECSA-13 (MDPI Eng. Proc.) 2026. Metadata confirmed via Semantic Scholar; the **figures (8.6 km, 1.34 % → 0.41 %) are NOT VERIFIED** (MDPI 403, no abstract in the index) [S-summ] | https://www.mdpi.com/2673-4591/163/1/28 |
| R63 | Yang, Xu, Wang, Han, Ye, "Absolute Visual Localization for Aerial Vehicles Based on Deep Learning Image Matching" (ACM, 2024). 17.39 m MAE at 500 m confirmed from the abstract (Semantic Scholar); the reference is GNSS, and "RTK" is not stated | https://dl.acm.org/doi/10.1145/3722405.3722421 |
| R64 | "A robust visual localization framework for UAVs using a zero-shot aerial-satellite image matcher and a particle filter" Li et al., Satellite Navigation 2026. Abstract confirmed via Semantic Scholar: 5.02 m average (5.46 m real / 3.69 m synthetic). The earlier "4.7 m RMSE, 12 FPS" summary figures were **not** in the abstract and are withdrawn | https://link.springer.com/article/10.1186/s43020-026-00232-w |
| R65 | "Towards UAV Localization in GNSS-Denied Environments: The SatLoc Dataset…" Remote Sensing 2025 | https://doi.org/10.3390/rs17173048 |
| R66 | Xiao & Loianno, UASTHN, arXiv 2502.01035 (ICRA 2025). Confirmed: "geo-localization error of 7m with a 97% success rate … within a 512m search radius", real night Boson flights. STHN arXiv 2405.20470 | https://arxiv.org/pdf/2502.01035 ; https://arxiv.org/abs/2405.20470 |
| R67 | DST, Guidelines for acquiring and producing Geospatial Data (15 Feb 2021); DST OM 28 Nov 2022 | https://dst.gov.in/sites/default/files/Final%20Approved%20Guidelines%20on%20Geospatial%20Data.pdf ; https://dst.gov.in/sites/default/files/DST%20OM%20dated%2028th%20November%202022.pdf |
| R68 | NRSC Cartosat-3 brochure (0.28 m PAN); <25 m RMSE from NRSC UIM2024 C3 products guide [S-summ; link 404 at fetch] | https://www.nrsc.gov.in/sites/default/files/pdf/training/C3_BROCHURE_JAN2021_modified.pdf ; https://bhoonidhi.nrsc.gov.in/bhoonidhi_resources/help/UIM2024/11-UIM2024_C3_Products.pdf |
| R69 | Copernicus Data Space: COP-DEM collection description | https://dataspace.copernicus.eu/explore-data/data-collections/copernicus-contributing-missions/collections-description/COP-DEM |
| R70 | "Assessment of FABDEM on the Different Types of Topographic Regions in India Using Differential GPS Data" | https://www.mdpi.com/2673-4591/27/1/79 |
| R71 | PX4 docs: Using Vision or Motion Capture Systems for Position Estimation | https://docs.px4.io/main/en/ros/external_position_estimation.html |
| R72 | ArduPilot docs: EKF Source Selection; Non-GPS Position Estimation | https://ardupilot.org/copter/docs/common-ekf-sources.html ; https://ardupilot.org/dev/docs/mavlink-nongps-position-estimation.html |
| R73 | PX4 docs: LightWare GRF lidar; ArduPilot docs: LightWare GRF250/GRF500 | https://docs.px4.io/main/en/sensor/grf_lidar ; https://ardupilot.org/copter/docs/common-lightware-grf250-lidar.html |
| R74 | US CCL Category 7 (archived 2013); Hong Kong Strategic Commodities Cat. 7 | https://webarchive.library.unt.edu/web/20130216093249/http:/www.bis.doc.gov/policiesandregulations/ear/ccl7.pdf ; https://www.stc.tid.gov.hk/english/checkprod/cat_7.html |
| R75 | IDRW: Paras Defence–Cielo Inertial Solutions MoU | https://idrw.org/paras-defence-forges-strategic-mou-with-israels-cielo-inertial-solutions-to-boost-indigenous-inertial-navigation-tech/ |
| R76 | PeerJ CS 3118 (TRN limits on flat and repetitive terrain) [S-summ] | https://peerj.com/articles/cs-3118 |
| R77 | Analog Devices, "Good on Paper, Drifting in Flight: Vibration Effects in Drone IMUs" (title only; no figures quoted) | https://www.analog.com/en/resources/technical-articles/vibration-effects-drone-imus.html |
| R84 | Theys & De Schutter, "Forward flight tests of a quadcopter unmanned aerial vehicle with various spherical body diameters", Int. J. Micro Air Vehicles 12 (2020), DOI 10.1177/1756829320923565 (full text read from the KU Leuven repository PDF) | https://lirias.kuleuven.be/retrieve/55746699-ddbc-4415-a791-eff3956b7c4f ; https://journals.sagepub.com/doi/full/10.1177/1756829320923565 |
| R80 | US patent 11585951 (magnetic heading about 2 ° 95 % spec context) | https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/11585951 |
| R83b | "SatFix: Absolute Visual Localization of UAVs in Satellite Maps from a Single Oblique Image", Zeng, Shi, Vong, Zheng, arXiv 2610.11049 (Oct 2026). Abstract and tables confirmed; benchmark data (University-Metric), not real flights | https://arxiv.org/pdf/2610.11049 |

## 9b. Verification pass (revision 5, 2026-11-21)

| Item | Status | Result |
|---|---|---|
| Epson G370 turn-on bias repeatability | ✅ **Verified** [S:R3], full spec table read | **36 °/h (1σ, turn-on to turn-on, over 5 days)**; initial error 360 °/h; BI 0.8 °/h; ARW 0.03 °/√h; g-sensitivity 18 (°/h)/G; 10 g; 16 mA at 3.3 V. **Consequence:** a static pre-flight bias calibration is mandatory (12 ° in 20 min without it), and g-sensitivity compensation is needed at cruise pitch. With both, about 1.3–2.6 °/h residual, so the 0.8 ° "realistic" heading hold stands [P:C21] |
| Airframe cruise pitch | ◐ **Bounded by evidence; the real airframe is unknown** | Flight tests of 2.1–2.5 kg quads give 24–39 ° at 18 m/s [S:R84]. The 15–25 ° estimate was **too low**; the planning range is now about 20–40 °. Pre-tilt plus software correction still works (residual 0.11 % at 40 °). The upwind leg in a 10 m/s wind is probably infeasible (47–63 °). Measure on the actual airframe |
| GRF-500 spec | ◐ **Still preliminary** | No final datasheet found. The Mouser 2025 listing repeats the preliminary figures (0.2–500 m at 40 % albedo / 4×4 m, ±0.5 m 1σ, 10.7 g, 0.6 W) [S:R23]. Keep the 1535 nm unit as backup at >400 m |
| Ma et al. 2015 Table 3 | ✅ **Verified** [S:R31] | 0.27 / 0.38 / 0.41 ° (our method); 0.33 / 0.48 / 0.47 ° (fitting); 1.86 ° cloudy II without pre-treatment. **New caveat:** static tests at a solar elevation of 2.3–6.9 °, so high-sun performance is untested |
| R63 (AVL at 500 m) | ✅ Verified (abstract) | 17.39 m MAE at 500 m. The reference is GNSS, not RTK |
| R64 (zero-shot matcher + particle filter) | ⚠️ **Corrected** | 5.02 m average (5.46 m real / 3.69 m synthetic). "4.7 m RMSE, 12 FPS" withdrawn |
| R66 (UASTHN) | ✅ Verified | 7 m, 97 % within 512 m, on **real night flights** |
| R83b (SatFix) | ✅ Verified | 45.66 m / 21.96 m median. Benchmark data, not real flights |
| R62 (fixed-wing VIO + map updates) | ◐ Metadata only | Authors and venue confirmed. The 1.34 % → 0.41 % figures are **NOT VERIFIED**; treat them as anecdotal |
| R33 (drone polarization 0.51 °), R34 (polarization/INS 1.58 °), R36 (Stelion 0.1 °), R68 (Cartosat-3 <25 m RMSE), R76 (TRN on flat terrain) | ❌ **Not verifiable**: every route is blocked (IEEE empty, ResearchGate/USTech/DefenseAdvancement/PeerJ 403, NRSC 404, Semantic Scholar 429) | Keep these as [S-summ] and **do not quote their numbers as fact**. None of them carries a budget line. R68 matters most: obtain the Cartosat-3 accuracy directly from NRSC |

**Still open (unchanged):** Boson+ ECCN conflict; Copernicus DEM accuracy over Indian farmland; the brief's "2 % VIO" vendor figure; the P_hover ≈ 900 W assumption; a multirotor flight test of a polarization compass at cruise tilt; ADIS16505 mass and power.
