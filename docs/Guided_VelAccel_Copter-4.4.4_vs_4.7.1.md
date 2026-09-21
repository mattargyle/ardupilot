# ArduCopter 4.4.4 vs 4.7.1: Guided velocity + acceleration-feedforward control

Scope of this analysis: an external controller drives ArduCopter in **Guided** mode with
`SET_POSITION_TARGET_LOCAL_NED` messages that carry a **velocity** target, an
**acceleration feed-forward**, and a **yaw-rate** command (position ignored, yaw angle
ignored), with **GUID_OPTIONS bit 4 = "Do not stabilize PositionXY"** (value 16) set.

Sources compared: upstream tags `Copter-4.4.4` (db53a28f) and `Copter-4.7.1` (dbe79216).
Every statement below was checked against the source of both tags; file references use the
4.7.1 paths unless noted.

---

## 1. Executive summary

**What is the same (nothing to change in the message stream):**

* `SET_POSITION_TARGET_LOCAL_NED` field semantics, units (m/s, m/s², rad/s), supported
  frames (`LOCAL_NED`, `LOCAL_OFFSET_NED`, `BODY_NED`, `BODY_OFFSET_NED`) and the
  `type_mask` combinations that select the Vel+Accel sub-mode are unchanged.
* `GUID_OPTIONS` bit assignments are unchanged (bit 4 still means "do not stabilize
  position XY"; bit 5 "do not stabilize velocity XY").
* `GUID_TIMEOUT` (default 3 s) and the timeout behaviour (targets zeroed, yaw-rate mode
  dropped to hold) are unchanged.
* The controller topology for this sub-mode is unchanged: jerk-limited velocity shaper →
  velocity PID (P + I + D + FF) → acceleration → lean angles → thrust-vector attitude
  controller → rate loops. The commanded velocity is still integrated forward with the
  commanded acceleration every loop until the next update (see §3.2).
* `POSITION_TARGET_LOCAL_NED` feedback (type mask, frame, units) is unchanged.

**What changed and matters to the external controller (ordered by impact):**

1. **Parameter names, units and scaling were overhauled** (4.6 → 4.7). If your controller,
   launch scripts or GCS profile *read or write* any `PSC_`, `WPNAV_`, `ATC_ACCEL_*`,
   `ATC_SLEW_YAW` or `ANGLE_MAX` parameters, they must use the new names (§4). The firmware
   converts a stored 4.4.4 parameter set automatically on first boot, but writing an old
   name at run time will fail.
2. **Copter default `PSC_VELXY_D` (now `PSC_NE_VEL_D`) dropped from 0.5 to 0.25** (4.6.2) and
   **`ATC_INPUT_TC` default dropped from 0.15 s to 0.10 s** (4.7.0). Only vehicles that never
   stored these values are affected.
3. **Horizontal velocity-correction acceleration limiting was rewritten** (`AP_Math/control.cpp`):
   the correction is now decomposed relative to the FCU's *shaped* velocity rather than the
   *commanded* velocity, cross-track correction may use the full `WP_ACC` budget instead of
   `WP_ACC/√2`, and braking is prioritised over cross-track correction (§3.4). This changes
   transient behaviour whenever the FCU's internal velocity lags your command.
4. **EKF-reset handling is now explicit per sub-mode** (`AC_PosControl::EKFResetMethod`).
   In Vel+Accel the "MoveTarget" policy shifts the internal desired velocity by the estimate
   jump so no acceleration step is produced; in 4.4.4 a velocity-estimate reset produced a
   PID-driven acceleration step (§3.5).
5. **Yaw-rate commands go through a new jerk-limited "attitude command model"** instead of the
   first-order rate shaper; limits are the same (`min(ATC_RATE_Y_MAX, ATC_RATE_WPY_MAX)` rate,
   `ATC_ACC_Y_MAX` acceleration) but a jerk limit `ATC_ACC_Y_MAX / PILOT_Y_RATE_TC` is added
   (§3.6). Roll/pitch tracking of the thrust vector uses the same model with `ATC_INPUT_TC`.
6. **Bad-input handling is gentler and stricter**: unsupported frame, unsupported mask
   combination, `FORCE_SET` with acceleration, NaN/inf or >1000 m/s velocity, or a missing
   position estimate for body/offset frames now put the vehicle into a smooth
   `hold_position()` (zero velocity and acceleration targets, no controller re-initialisation).
   4.4.4 either re-initialised Guided (`init(true)`) or silently kept flying the previous
   target (§2.2).
7. Position-controller internals moved to **SI units and an NED frame**, gained a
   pos/vel/accel **offset layer** (Follow, scripting), **System-ID disturbance inputs** and
   **terrain-following** hooks. All are inert in this use case but change the **log formats**
   (§5).
8. The PID library gained **PDMX, D_FF, NTF, NEF** sub-parameters (all default off/0) and an
   optional **fast rate thread** (`FSTRATE_ENABLE`, default off).

---

## 2. Message ingestion (GCS_MAVLink → ModeGuided)

Files: 4.4.4 `ArduCopter/GCS_Mavlink.cpp` (inline in the message switch); 4.7.1
`ArduCopter/GCS_MAVLink_Copter.cpp::handle_message_set_position_target_local_ned`.

### 2.1 Unchanged

| Item | Both versions |
|---|---|
| Sub-mode selection | `pos_ignore && !vel_ignore` → Vel+Accel (`set_velaccel` / `set_vel_accel_NED_m`); accel is zero if `ACC_IGNORE` set |
| Frames | `LOCAL_NED`, `LOCAL_OFFSET_NED`, `BODY_NED`, `BODY_OFFSET_NED`; body frames rotate the XY of velocity and acceleration by current yaw (2-D, using AHRS yaw) |
| Yaw | `yaw_rate` used when `YAW_RATE_IGNORE` clear → `AutoYaw::RATE` mode; `yaw` used when `YAW_IGNORE` clear; both → angle-and-rate mode; `yaw` in body frames is relative |
| Units | m/s, m/s², rad, rad/s on the wire (4.4.4 converted to cm and centidegrees internally; 4.7.1 keeps SI) |
| `FORCE_SET` | rejected when acceleration is supplied |

### 2.2 Changed

| Situation | 4.4.4 | 4.7.1 |
|---|---|---|
| Unsupported frame or unsupported pos/vel/acc combination | `mode_guided.init(true)`: re-enters Vel+Accel, **re-initialises the position controller** (`pva_control_start`: resets speed limits to WP defaults, resets NE/D controllers, resets yaw mode to `WP_YAW_BEHAVIOR` default) | `mode_guided.hold_position()`: keeps the current sub-mode, zeros velocity and acceleration targets, **no re-initialisation**. Vehicle decelerates on the normal jerk-limited path |
| `FORCE_SET` with acceleration | packet silently dropped, **previous target keeps being flown** until `GUID_TIMEOUT` | `hold_position()` |
| Velocity NaN/inf or any component > 1000 m/s | not checked; NaN reached the shaper (added in 4.5.0 as "Guided mode protection against targets with NaN values") | rejected → `hold_position()` (`sane_vel_or_acc_vector`). Note: the acceleration vector is **not** checked |
| Body/offset-frame position with no position estimate | used `inertial_nav` position unconditionally | `hold_position()` |
| Body-frame rotation helper | `Copter::rotate_body_frame_to_NE` | `ahrs.body_to_earth2D` (same math) |

Practical consequence: a bad packet in 4.7.1 is "brake smoothly and wait", not "restart
Guided", so yaw mode, speed limits set via `DO_CHANGE_SPEED`, and integrator state survive it.
If your controller relied on the 4.4.4 behaviour that a rejected `FORCE_SET` packet was a
no-op, 4.7.1 will instead brake the vehicle.

---

## 3. Control architecture in the Vel+Accel sub-mode with GUID_OPTIONS bit 4

### 3.1 Per-loop pipeline (both versions, 400 Hz `SCHED_LOOP_RATE` default)

`ModeGuided::velaccel_control_run()` (4.4.4 `mode_guided.cpp:763`, 4.7.1 `mode_guided.cpp:827`)
does, in this order, identically in both versions apart from unit/naming changes:

1. Timeout check (`GUID_TIMEOUT`): zero vel/accel targets and drop `RATE`/`ANGLE_RATE` yaw to `HOLD`.
2. Fence/obstacle avoidance adjusts the velocity target if `AVOID_ENABLE` (`AC_Avoid::adjust_velocity[_NED_m]`).
3. `pos_control->input_vel_accel_NE_m(vel, accel, limit_output=false)` – jerk-limited shaping of the
   *desired* velocity toward the command, with the external acceleration added as feed-forward
   (details §3.2–3.4).
4. Because bit 4 is set (and bit 5 is not): `NE_stop_pos_stabilisation()` – position target is
   snapped to the current estimate every loop, so the position P term contributes nothing.
   The velocity PID **is** active.
5. `input_vel_accel_D_m` for the vertical axis (position stabilisation stays active vertically;
   bit 4 is XY only).
6. `NE_update_controller()` / `D_update_controller()` – P(position) → velocity target,
   PID(velocity) → acceleration target, + feed-forward, lean-angle limit, roll/pitch targets.
7. `attitude_control->input_thrust_vector_heading(thrust_vector, auto_yaw.get_heading())`.

### 3.2 Velocity/acceleration target semantics (unchanged)

`input_vel_accel_NE_m` takes the velocity by **reference** and, after shaping, calls
`update_vel_accel_xy(vel, accel, dt)`, i.e. the stored Guided velocity target is advanced by
`accel·dt` every loop. Between two `SET_POSITION_TARGET` updates at period `T`, the effective
velocity setpoint therefore ramps from `v_cmd` to `v_cmd + a_cmd·T`. This is the intended
"kinematically consistent" interpretation and is the same in both versions. If your controller
sends (v, a) pairs that are consistent with its own trajectory, this is exactly what you want;
if it sends acceleration as a pure feed-forward with an independently controlled velocity,
be aware that the FCU integrates it.

`POSITION_TARGET_LOCAL_NED` reports this integrated internal target, in both versions.

### 3.3 Shaper structure (unchanged) and its parameters (renamed)

`shape_vel_accel_xy` (AP_Math/control.cpp) in both versions:

```text
vel_error    = v_cmd − v_desired
a_corr       = sqrt_controller(vel_error, KPa = J/A, J, dt)      // J = PSC_NE_JERK, A = WP_ACC
a_corr       = <direction-aware limit to A>                       // CHANGED, §3.4
a_target     = a_corr + a_ff                                      // external feed-forward added AFTER limiting
                                                                  // (limit_output=false → total not clamped here)
a_desired   += clamp(a_target − a_desired, ±J·dt)                 // jerk limit
```

* `A` = `wp_nav->get_wp_acceleration()`: **`WPNAV_ACCEL` (cm/s², default 250)** →
  **`WP_ACC` (m/s², default 2.5)**.
* `J` = **`PSC_JERK_XY`** → **`PSC_NE_JERK`** (m/s³, default 5 in both; 4.7.0 briefly called it
  `PSC_JERK_NE`, renamed again in 4.7.1). It is further capped by
  `min(ATC_RATE_R_MAX, ATC_RATE_P_MAX)·g` (inactive at default 0) and by
  `0.5·sqrt(A · min(ATC_ACC_R_MAX, ATC_ACC_P_MAX)·g)` (≈10.8 m/s³ at defaults, so inactive).
* Vertical: `WPNAV_SPEED_UP/DN`, `WPNAV_ACCEL_Z` → `WP_SPD_UP`, `WP_SPD_DN`, `WP_ACC_Z`;
  `PSC_JERK_Z` → `PSC_D_JERK`. Descent acceleration is still clamped to 7.5 m/s².
* The total acceleration (correction + feed-forward) is only limited later by the lean-angle
  limit `min(ATC_ANG_LIM_TC-derived alt-hold limit, PSC_ANGLE_MAX or ATC_ANGLE_MAX)`. Your
  feed-forward is therefore never clipped by `WP_ACC`, in either version.

Theoretical note: the sqrt-controller with gain `KPa = J/A` gives a first-order velocity
error decay with time constant `A/J` (0.5 s at defaults) in the linear region and a
jerk-limited parabolic approach for large errors. Unchanged.

### 3.4 CHANGED: direction-aware limiting of the correction acceleration

4.4.4 (`shape_vel_accel_xy`): decompose `a_corr` along/perpendicular to the **commanded**
velocity `v_cmd`. If the along-track component dominates, cap the cross-track component at
`A/√2` ("CORNER_ACCELERATION_RATIO") and give the remainder to along-track; otherwise a plain
magnitude cap at `A`. If `v_cmd` is zero: plain magnitude cap.

4.7.1 (`limit_accel_corner_xy(vel_desired, a_corr, A)`): decompose along/perpendicular to the
FCU's **current shaped velocity** `v_desired`. Pre-limit `|a_corr| ≤ 2A` to keep the direction
well conditioned, then:

* **accelerating** (along-track component ≥ 0): cross-track gets priority up to the full `A`,
  along-track gets `sqrt(A² − a_cross²)`;
* **braking** (along-track component < 0): along-track deceleration gets priority up to `A`,
  cross-track gets `sqrt(A² − a_along²)`.

Implications for an external velocity controller:

* If your (v, a) commands are kinematically consistent and within `WP_ACC`/`PSC_NE_JERK`, the
  correction term is small and you will see no difference.
* When the FCU's internal velocity lags your command (large step in `v_cmd`, after a timeout,
  after avoidance limiting, after an EKF reset), a **direction change** is now tracked with up to
  `A` of lateral acceleration instead of `A/√2`, at the cost of along-track acceleration, and a
  **speed reduction** is prioritised over heading correction. Expect tighter direction tracking
  and earlier braking in transients.
* The reference axis is now the FCU's own velocity, so the behaviour when `v_cmd = 0`
  (commanded stop) is "brake first" rather than an isotropic clamp.

The scalar vertical shaper (`shape_vel_accel`) and the jerk limiter (`shape_accel_xy`) are
byte-for-byte equivalent between the tags.

### 3.5 CHANGED: EKF reset handling

4.4.4 `AC_PosControl::handle_ekf_xy_reset`: on a NE reset, `_pos_target` is re-anchored to the
new estimate plus the current position error and `_vel_target` is overwritten. In this
sub-mode `_pos_target` is re-snapped every loop anyway (bit 4) and `_vel_target` is recomputed
from `_vel_desired` before use, so the reset handler was effectively a no-op: a jump `Δv` in
the EKF velocity estimate produced an immediate velocity-error step and a PID-driven
acceleration step of roughly `PSC_VELXY_P·Δv` (plus D-term spike).

4.7.1 `AC_PosControl::NE_handle_ekf_reset` / `D_handle_ekf_reset` with
`EKFResetMethod` selected every loop by `Copter::update_flight_mode()` from
`ModeGuided::move_vehicle_on_ekf_reset()`:

* `TakeOff`, `Accel`, **`VelAccel`**, `Angle` → **MoveTarget**: `_pos_desired` and
  `_vel_desired` are shifted by the estimate jump so the position/velocity *errors are
  preserved*; the shaper then returns `_vel_desired` to your commanded velocity along the
  normal `WP_ACC`/`PSC_NE_JERK` path.
* `WP`, `Pos`, `PosVelAccel` → **MoveVehicle**: the jump goes into the offset layer and the
  vehicle is slewed to the new estimate.

For this use case: an EKF velocity reset no longer produces a PID step; instead the vehicle
re-converges to the commanded velocity (expressed in the new EKF frame) with a jerk-limited
profile. If your controller closes its own loop on `LOCAL_POSITION_NED`, it will still see the
jump in the feedback.

### 3.6 CHANGED: attitude command model (yaw rate and thrust-vector tracking)

Both versions call `input_thrust_vector_heading(thrust_vector, HeadingCommand)`; with a
yaw-rate-only command the heading mode is `Rate_Only` →
`input_thrust_vector_rate_heading[_rads](thrust_vector, yaw_rate, slew_yaw = true)`.

| Aspect | 4.4.4 | 4.7.1 |
|---|---|---|
| Yaw-rate limit in rate mode | `heading_rate` clamped to `get_slew_yaw_max` = `min(ATC_RATE_Y_MAX, ATC_SLEW_YAW/100)` then `ang_vel_limit` with `ATC_RATE_Y_MAX` | clamped to `get_slew_yaw_max_rads` = `min(ATC_RATE_Y_MAX, ATC_RATE_WPY_MAX)` (default 60 °/s) |
| Yaw-rate shaping | `input_shaping_ang_vel`: sqrt-controller on rate error with TC `PILOT_Y_RATE_TC` (default 0 → no TC), then acceleration clamp `ATC_ACCEL_Y_MAX` (270 °/s²). **No jerk limit** | `attitude_command_model` → `shape_angle_vel_accel` → `shape_pos_vel_accel`: second-order shaper with acceleration limit `ATC_ACC_Y_MAX` (270 °/s²) **and jerk limit `ATC_ACC_Y_MAX / PILOT_Y_RATE_TC`**; with `PILOT_Y_RATE_TC = 0` the TC falls back to `10·dt` (25 ms at 400 Hz → jerk ≈ 10 800 °/s³). Also outputs an angular-acceleration target |
| Roll/pitch (thrust vector) shaping | `input_shaping_angle`: sqrt-controller with `ATC_INPUT_TC` (default **0.15 s**), acceleration clamp `ATC_ACCEL_R/P_MAX` | same command model with `ATC_INPUT_TC` (default **0.10 s**), rate limit `ATC_RATE_R/P_MAX`, accel `ATC_ACC_R/P_MAX`, jerk `ATC_ACC_R/P_MAX / ATC_INPUT_TC` |
| Attitude-target integration | integrated at the *end* of the loop in `attitude_controller_run_quat` | integrated at the *start* of the next input (`update_attitude_target()`), then the new correction is applied; gyro for feed-forward blending comes from the rate loop (`AC_ATTITUDE_CONTROL_AFTER_RATE_CONTROL`) |
| Pilot yaw override | active unless `GUID_OPTIONS` bit 2; check `!failsafe.radio` | same; check `rc().has_valid_input()` |

Net effect on a yaw-rate command step `Δω`: 4.4.4 reaches the new rate in `Δω/270°/s²`
(e.g. 0.11 s for 30 °/s); 4.7.1 adds a short jerk-limited ramp-in/out of the angular
acceleration (~25 ms each end at defaults). Steady-state yaw-rate tracking is unchanged. If
you want the old "no time constant" feel, `PILOT_Y_RATE_TC` still controls it, but note it
is now a jerk limit rather than a first-order lag.

For the horizontal axes the crisper `ATC_INPUT_TC` default (0.10 s) shortens the lag between
the position controller's acceleration demand and the achieved lean angle. If you identified a
plant model of the 4.4.4 vehicle for your outer loop, re-identify or set `ATC_INPUT_TC = 0.15`.

### 3.7 Velocity PID and position P (unchanged algorithms, rescaled gains)

* `AC_PID_2D::update_all` (horizontal velocity): identical error low-pass (`FLTE`), derivative
  low-pass (`FLTD`), integrator with anti-wind-up from the lean-angle limit vector, feed-forward
  `FF·target`. The 4.4.4 slew-rate calculator in this class was logging-only and was removed.
* `AC_P_2D::update_all` (position): identical sqrt-controller; inert here because of bit 4.
* Gains are numerically **equivalent after unit conversion** (m vs cm). All P/I/D/FF gains are
  dimensionless in velocity → acceleration, so they carry over unchanged; only `IMAX`
  (an acceleration) is scaled by 0.01. The vertical acceleration → throttle PID output is now
  normalised throttle (0–1) instead of 0–1000, hence its ×0.1 / ×0.001 rescaling.
* `AC_PID` (vertical acceleration loop, rate loops) gained optional target/error notch
  filters (`NTF`, `NEF`, via `FILTx_` parameters), derivative feed-forward (`D_FF`) and a
  P+D sum limit (`PDMX`). All default to off.
* New `_ne_control_scale_factor` and System-ID disturbance inputs in `NE_update_controller`
  are 1.0 / zero unless the SystemID mode drives them.

### 3.8 Avoidance interaction (unchanged semantics)

`copter.avoid.adjust_velocity_NED_m(...)` is still applied to the velocity target before
shaping and, when limits are active, forces normal position/velocity stabilisation regardless
of bits 4/5. Parameters: `AVOID_ANGLE_MAX` → `AVOID_ANG_MAX` (deg); new `AVOID_BACKZ_SPD`.
Lean-angle-based avoidance in non-position modes was disabled by default (not relevant here).

---

## 4. Parameter migration table

The firmware converts stored values automatically on the first 4.7.x boot (conversion tables
in `AC_PosControl::convert_parameters`, `AC_AttitudeControl::convert_parameters`,
`AC_WPNav::convert_parameters`). Anything that *writes* parameters by name at run time
(companion computer, launch scripts, `param set`), or any parameter file you upload, must use
the new names. Conversion is keyed on the 4.4.4 storage indices, so a direct 4.4.4 → 4.7.1
upgrade converts correctly.

### 4.1 Position controller (`PSC_`)

| 4.4.4 | 4.7.1 | Scale | Notes |
|---|---|---|---|
| `PSC_POSXY_P` | `PSC_NE_POS_P` | ×1 | inert with bit 4 |
| `PSC_POSZ_P` | `PSC_D_POS_P` | ×1 | |
| `PSC_VELXY_P/I/D/FF/FLTE/FLTD` | `PSC_NE_VEL_P/I/D/FF/FLTE/FLTD` | ×1 | **Copter default D: 0.5 → 0.25** (4.6.2) |
| `PSC_VELXY_IMAX` | `PSC_NE_VEL_IMAX` | ×0.01 | cm/s² → m/s² (default 1000 → 10) |
| `PSC_VELZ_P/I/D/FF/FLTE/FLTD` | `PSC_D_VEL_P/I/D/FF/FLTE/FLTD` | ×1 | |
| `PSC_VELZ_IMAX` | `PSC_D_VEL_IMAX` | ×0.01 | |
| `PSC_ACCZ_P/I/D` | `PSC_D_ACC_P/I/D` | ×0.1 | output now normalised throttle |
| `PSC_ACCZ_IMAX` | `PSC_D_ACC_IMAX` | ×0.001 | |
| `PSC_ACCZ_FF`, `PSC_ACCZ_SMAX`, `PSC_ACCZ_FLTT/FLTE/FLTD` | `PSC_D_ACC_FF/SMAX/FLTT/FLTE/FLTD` | ×1 in the conversion code | the parameter description says FF should be ×0.1 and the SMAX range shrank ×0.5; the 4.7.1 conversion table moves them unscaled. Re-check these two if you had non-default values |
| `PSC_JERK_XY` | `PSC_NE_JERK` | ×1 | m/s³ in both |
| `PSC_JERK_Z` | `PSC_D_JERK` | ×1 | |
| `PSC_ANGLE_MAX` | `PSC_ANGLE_MAX` | ×1 | deg in both |
| `PSC_ACC_XY_FILT` | removed | | |
| — | `PSC_D_ACC_PDMX`, `PSC_D_ACC_D_FF`, `PSC_D_ACC_NTF`, `PSC_D_ACC_NEF` | new | default off |

### 4.2 Attitude controller (`ATC_`)

| 4.4.4 | 4.7.1 | Scale | Notes |
|---|---|---|---|
| `ATC_SLEW_YAW` (cdeg/s, 6000) | `ATC_RATE_WPY_MAX` (deg/s, 60) | ×0.01 | yaw-rate cap in Guided rate mode together with `ATC_RATE_Y_MAX` |
| `ATC_ACCEL_Y_MAX` (cdeg/s², 27000) | `ATC_ACC_Y_MAX` (deg/s², 270) | ×0.01 | |
| `ATC_ACCEL_R_MAX`, `ATC_ACCEL_P_MAX` (110000) | `ATC_ACC_R_MAX`, `ATC_ACC_P_MAX` (1100) | ×0.01 | also caps `PSC_NE_JERK` |
| `ANGLE_MAX` (Copter, cdeg) | `ATC_ANGLE_MAX` (deg, default 30) | ×0.01 | |
| `ATC_INPUT_TC` | `ATC_INPUT_TC` | ×1 | **default 0.15 → 0.10** |
| `ATC_RATE_R/P/Y_MAX`, `ATC_RATE_FF_ENAB`, `ATC_ANG_*_P`, `ATC_RAT_*` | unchanged | | |
| — | `ATC_LAND_R/P/Y_MULT` | new | landed gain reduction |
| — | `ATC_RAT_*_PDMX/D_FF/NTF/NEF` | new | default off |
| — | `FSTRATE_ENABLE`, `FSTRATE_DIV` | new | fast rate thread, default off |

### 4.3 Waypoint navigation (`WPNAV_` → `WP_`) – supplies the shaper limits used here

| 4.4.4 | 4.7.1 | Scale | Used by Vel+Accel path as |
|---|---|---|---|
| `WPNAV_SPEED` (cm/s, 1000) | `WP_SPD` (m/s, 10) | ×0.01 | NE `vel_max` (only for yaw look-ahead threshold and DO_CHANGE_SPEED baseline) |
| `WPNAV_ACCEL` (cm/s², 250) | `WP_ACC` (m/s², 2.5) | ×0.01 | **NE correction acceleration limit `A`** |
| `WPNAV_SPEED_UP` (250) / `WPNAV_SPEED_DN` (150) | `WP_SPD_UP` (2.5) / `WP_SPD_DN` (1.5) | ×0.01 | vertical speed limits and over-speed gain reference |
| `WPNAV_ACCEL_Z` (100) | `WP_ACC_Z` (1.0) | ×0.01 | vertical correction acceleration limit |
| `WPNAV_ACCEL_C` | `WP_ACC_CNR` | ×0.01 | not used here |
| `WPNAV_RADIUS` | `WP_RADIUS_M` | ×0.01 | not used here |
| `WPNAV_JERK`, `WPNAV_RFND_USE`, `WPNAV_TER_MARGIN` | `WP_JERK`, `WP_RFND_USE`, `WP_TER_MARGIN` | ×1 | not used here (Guided uses `PSC_*_JERK`) |

### 4.4 Other renames you may hit in a Copter parameter file

`PILOT_SPEED_UP/DN` → `PILOT_SPD_UP/DN`, `PILOT_ACCEL_Z` → `PILOT_ACC_Z`,
`PILOT_TKOFF_ALT` → `PILOT_TKO_ALT_M`, `LAND_*`, `RTL_*`, `PHLD_*`, `CIRCLE_RADIUS` →
`CIRCLE_RADIUS_M`, `AVOID_ANGLE_MAX` → `AVOID_ANG_MAX`, `ARMING_CHECK` → `ARMING_SKIPCHK`,
`SERIALn_OPTIONS` MAVLink bits → `MAVn_OPTIONS`, `EK3_MAX_FLOW` → `EK3_FLOW_MAX`.
`GUID_OPTIONS`, `GUID_TIMEOUT`, `WP_YAW_BEHAVIOR`, `PILOT_Y_RATE`, `PILOT_Y_EXPO`,
`PILOT_Y_RATE_TC` are unchanged.

---

## 5. Logging and feedback

* `GUIP` (Guided position target): 4.4.4 logged NEU centimetres with a 0.01 multiplier
  (Z up-positive); 4.7.1 logs NED metres directly (**Z down-positive**). Same field names.
* `PSCN`/`PSCE`/`PSCD`: now NED metres and gained a leading **desired position** field
  (`DPN`, `DPE`, `DPD`) before the target position; 4.4.4 order was `TPN,PN,DVN,TVN,VN,DAN,TAN,AN`,
  4.7.1 is `DPN,TPN,PN,DVN,TVN,VN,DAN,TAN,AN`. New `PSON/PSOE/PSOD/PSOT` offset/terrain messages
  appear only when offsets are non-zero.
* `PIDx`-style messages for the velocity PID unchanged in layout.
* `POSITION_TARGET_LOCAL_NED` MAVLink feedback: unchanged (Vel+Accel mask, NED metres).

---

## 6. Migration checklist for the external controller

1. Rename any parameters your stack writes or verifies (§4). Keep `PSC_NE_VEL_D = 0.5` and
   `ATC_INPUT_TC = 0.15` explicitly if you want 4.4.4-identical inner-loop dynamics; otherwise
   accept the new defaults and re-tune/re-identify.
2. Re-verify `PSC_D_ACC_FF` and `PSC_D_ACC_SMAX` after the automatic conversion if they were
   non-default (conversion moves them unscaled).
3. Treat `hold_position()` as the new failure response: a malformed packet now brakes the
   vehicle instead of restarting Guided or being ignored. Make sure velocity fields are finite
   and < 1000 m/s.
4. If your outer loop deliberately commands velocity steps that exceed `WP_ACC` or
   `PSC_NE_JERK`, expect the transient to differ (full-`A` cross-track correction, braking
   priority) – see §3.4. Raise `WP_ACC`/`PSC_NE_JERK` if you want the FCU shaper out of the way,
   and keep supplying consistent acceleration feed-forward so the correction term stays small.
5. Expect a smoother response to EKF velocity resets (§3.5); if your controller detected resets
   by watching for acceleration spikes, that signature is gone.
6. Yaw-rate commands are now jerk-limited (§3.6); at default parameters the added latency is
   ~25 ms of ramp, negligible for most outer loops.
7. Update log parsers for the new `GUIP` sign convention and `PSCx` field order (§5).
8. Optional: `FSTRATE_ENABLE` can run the rate loops at the gyro rate; it does not change the
   Guided interface but changes the inner-loop phase margin if you re-identify the plant.

---

## Appendix: key source locations

| Topic | 4.4.4 | 4.7.1 |
|---|---|---|
| MAVLink handler | `ArduCopter/GCS_Mavlink.cpp` (case `SET_POSITION_TARGET_LOCAL_NED`) | `ArduCopter/GCS_MAVLink_Copter.cpp::handle_message_set_position_target_local_ned` |
| Guided Vel+Accel run | `ArduCopter/mode_guided.cpp::velaccel_control_run` | same name |
| Options / timeout | `ArduCopter/mode.h` `ModeGuided::Options`, `Parameters.cpp` `GUID_OPTIONS`/`GUID_TIMEOUT` | `ModeGuided::Option`, same params |
| Velocity shaping | `libraries/AP_Math/control.cpp::shape_vel_accel_xy` | same + `limit_accel_corner_xy` |
| Position controller | `libraries/AC_AttitudeControl/AC_PosControl.cpp::input_vel_accel_xy`, `update_xy_controller`, `handle_ekf_xy_reset` | `input_vel_accel_NE_m`, `NE_update_controller`, `NE_handle_ekf_reset`, `convert_parameters` |
| Yaw command | `ArduCopter/autoyaw.cpp`, `AC_AttitudeControl.cpp::input_thrust_vector_rate_heading` | `autoyaw.cpp`, `input_thrust_vector_rate_heading_rads`, `attitude_command_model` |
| Parameter conversions | — | `AC_PosControl::convert_parameters`, `AC_AttitudeControl::convert_parameters`, `AC_WPNav::convert_parameters` |
