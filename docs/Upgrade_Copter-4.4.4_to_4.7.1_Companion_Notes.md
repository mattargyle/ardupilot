# ArduCopter 4.4.4 → 4.7.1 upgrade notes for a companion-computer-driven vehicle

Companion document to `Guided_VelAccel_Copter-4.4.4_vs_4.7.1.md`, which covers the Guided
velocity + acceleration-feed-forward control path and the position/attitude controller
parameter changes. This document covers **everything else** an integrator should know when
moving an externally-controlled vehicle from Copter-4.4.4 (db53a28f) to Copter-4.7.1
(dbe79216): MAVLink interface, failsafes, arming, mode changes, fence, landing, estimator,
parameters, logging and platform changes. All statements were verified against the source
of both tags unless marked "release notes only".

---

## 1. Top items (read these first)

1. **MAVLink/GCS parameters moved to a `MAV_` namespace (4.7).** `SYSID_THISMAV` → `MAV_SYSID`,
   `SYSID_MYGCS` → `MAV_GCS_SYSID`, `SYSID_ENFORCE` → `MAV_OPTIONS` bit 0, `TELEM_DELAY` →
   `MAV_TELEM_DELAY` (all auto-converted). New `MAV_GCS_SYSID_HI` lets a *range* of system IDs
   count as "the GCS" for GCS failsafe, RC override and MANUAL_CONTROL. **Your companion's
   system ID must be inside `MAV_GCS_SYSID[..HI]` if you rely on its heartbeats to hold off the
   GCS failsafe** (same rule as 4.4.4, new names).
2. **Stream-rate parameters are renamed and NOT converted.** `SR0_*`…`SR6_*` become
   `MAV1_*`…`MAV7_*` (note the +1 index shift) and the old values are dropped, so telemetry
   rates revert to the Copter default of 0. Re-apply them or use `MAV_CMD_SET_MESSAGE_INTERVAL`.
   `SERIALn_OPTIONS` bits "don't forward MAVLink" and "ignore stream-rate" moved to `MAVn_OPTIONS`
   (converted once).
3. **`SET_MODE` (the message) no longer returns a `COMMAND_ACK`.** Use `MAV_CMD_DO_SET_MODE`
   or confirm the mode from `HEARTBEAT.custom_mode`.
4. **`MAV_CMD_SET_MESSAGE_INTERVAL` now returns `MAV_RESULT_DENIED`** for rates faster than
   0.8 × `SCHED_LOOP_RATE` (was silently clamped and accepted), for `param3 ≠ 0`, and for
   intervals below −1.
5. **`ARMING_CHECK` replaced by `ARMING_SKIPCHK` (inverted sense, converted once).** Verify the
   converted value after first boot; old `ARMING_CHECK = 0` becomes `ARMING_SKIPCHK = -1`.
6. **New ways an operator can lock your companion out:** `FLTMODE_GCSBLOCK` (blocks
   GCS-commanded entry into listed modes; Guided is bit 4; default 0) and `FENCE_OPTIONS` bit 0
   (refuses any mode change during fence-breach recovery; now a Copter parameter, default 0).
7. **Land detection has two new conditions:** requested lean angle < 15° and attitude error
   < 30°. If your controller keeps commanding acceleration after touchdown the vehicle will not
   be declared landed, so `DISARM_DELAY` auto-disarm and disarm-on-land will not fire. Zero your
   targets on touchdown; use the new `LDET` log message to debug.
8. **New takeoff gate:** after arming, spool-up is blocked while the vehicle is landed if
   average CPU load > 95 % or peak > 99.5 % ("Takeoff blocked: CPU overload"). Heavy MAVLink
   streaming, logging or `FSTRATE_ENABLE` can push a small board over this.
9. **EKF failsafe:** variances are now low-pass filtered (`FS_EKF_FILT`, default 5 Hz), a new
   `FS_EKF_ACTION = 0` "Report only" exists, `FS_EKF_THRESH = 0` disables the failsafe, and
   the "EKF Failsafe" status text is sent even when no action is taken.
10. **GCS failsafe:** `FS_GCS_ENABLE = 7` "Brake or Land" added; default is still 0 (disabled);
    `FS_GCS_TIMEOUT` default 5 s unchanged.
11. **Bad Guided/attitude input now brakes instead of restarting or being ignored** (details in
    the control-path document): `SET_POSITION_TARGET_*` and `SET_ATTITUDE_TARGET` rejections call
    `hold_position()`. `SET_ATTITUDE_TARGET` with a *partial* body-rate ignore mask is now rejected.
12. **RC handling for transmitter-less vehicles:** `rc().has_valid_input()` is false until RC
    input has *ever* been seen, and `RC_CHANNELS_OVERRIDE` from the companion now counts as
    "RC seen". `FS_THR_ENABLE = 0` now actively clears a latched radio failsafe. `RC_OPTIONS`
    bit 0 (ignore receiver) is now honoured during RC loss.

---

## 2. MAVLink interface

### 2.1 Command transport

* `COMMAND_LONG` is now a shim that converts to `COMMAND_INT`; every command is accepted on both
  transports. In 4.4.4 most Copter commands (NAV_TAKEOFF, CONDITION_YAW, DO_CHANGE_SPEED,
  MISSION_START, DO_MOTOR_TEST, DO_LAND_START, NAV_LAND, …) were COMMAND_LONG-only and returned
  `MAV_RESULT_UNSUPPORTED` as COMMAND_INT. Nothing became COMMAND_INT-only in a stock build.
* `COMMAND_LONG` param5/param6 NaN is now mapped to 0 and the converted struct is zero-initialised.

### 2.2 Commands whose behaviour or result code changed

| Command | 4.4.4 | 4.7.1 |
|---|---|---|
| `SET_MODE` message | faked `COMMAND_ACK(command=11)` | **no ACK** |
| `MAV_CMD_DO_SET_MODE` | needs `MAV_MODE_FLAG_CUSTOM_MODE_ENABLED` in param1 | unchanged; can additionally be refused by `FLTMODE_GCSBLOCK` |
| `MAV_CMD_COMPONENT_ARM_DISARM` | force-arm = param2 2989, force-disarm = 21196 | 21196 now also force-arms (2989 still works) |
| `MAV_CMD_NAV_TAKEOFF` | COMMAND_LONG only, alt = param7 m rel-home | via COMMAND_INT **requires `frame = MAV_FRAME_GLOBAL_RELATIVE_ALT`** else `DENIED`; COMMAND_LONG unchanged |
| `MAV_CMD_DO_CHANGE_SPEED` | thresholds; param1 ≥ 3 treated as descent; param2 ≤ 0 → `FAILED` | param1 must be 0–3 (0 and 1 both = horizontal); 4 → `DENIED`, >4 → `FAILED`; param2 ≤ 0 → `DENIED` |
| `MAV_CMD_MISSION_START` | params ignored | non-zero param1/param2 → `DENIED` |
| `MAV_CMD_DO_FENCE_ENABLE` | param1 only (0 off, 1 on, 2 disable floor) | **param2 = fence-type bitmask** (0 = all); send 0 unless you mean a subset |
| `MAV_CMD_DO_SET_ROI_NONE` | mount only; `UNSUPPORTED` without mount | also clears the vehicle's ROI yaw; `ACCEPTED` without mount |
| `MAV_CMD_DO_MOUNT_CONTROL` yaw side effect | param3 = absolute vehicle yaw (mount without pan) | only when mode = MAVLINK_TARGETING; param3 = **body-frame yaw offset** |
| `MAV_CMD_DO_FOLLOW` bad sysid | `UNSUPPORTED`/`FAILED` | `DENIED` |
| `MAV_CMD_DO_MOTOR_TEST` via COMMAND_INT | n/a | motor count in integer field `x` |
| `MAV_CMD_SET_MESSAGE_INTERVAL` | over-fast rate clamped and `ACCEPTED`; param3 ignored; interval < −1 accepted | `DENIED` in all three cases, interval unchanged |
| `MAV_CMD_REQUEST_MESSAGE` | plain send | special cases for `MESSAGE_INTERVAL` (param2 = msg id), `AVAILABLE_MODES`, `CAMERA_INFORMATION` |
| `MAV_CMD_PREFLIGHT_STORAGE` param1 ≠ 2 | `FAILED` | `DENIED` |
| `MAV_CMD_PREFLIGHT_REBOOT` | any component id | accepted only if addressed to the autopilot component id (release notes) |
| `MAV_CMD_PREFLIGHT_UAVCAN`, `PREFLIGHT_SET_SENSOR_OFFSETS` | handled | removed → `UNSUPPORTED` |
| `MAV_CMD_DO_RETURN_PATH_START`, `DO_SET_GLOBAL_ORIGIN`, `EXTERNAL_POSITION_ESTIMATE`, `EXTERNAL_WIND_ESTIMATE`, `DO_SET_SAFETY_SWITCH_STATE`, camera/gimbal-manager commands | absent | new |
| `MAV_CMD_GUIDED_CHANGE_SPEED/ALTITUDE/HEADING` | Plane only | still Plane only |

`MAV_CMD_DO_REPOSITION`, `MAV_CMD_DO_PAUSE_CONTINUE`, `MAV_CMD_CONDITION_YAW`, `NAV_LAND`,
`NAV_LOITER_UNLIM`, `NAV_RETURN_TO_LAUNCH` are unchanged.

### 2.3 Messages

* **Removed handlers:** `MOUNT_CONTROL`, `MOUNT_CONFIGURE`, `HIL_GPS`, the `RALLY_POINT` protocol
  (use mission-item protocol with `MAV_MISSION_TYPE_RALLY`). `BATTERY2` is no longer sent.
* **Not streamed by default any more:** `RANGEFINDER` (use `DISTANCE_SENSOR`), `HWSTATUS`.
  `ESC_TELEMETRY`, `RPM`, `GENERATOR_STATUS`, `WINCH_STATUS`, `EFI_STATUS` moved from the
  EXTRA3 stream to EXTRA1; `TERRAIN_REPORT` added to EXTRA3; `AIRSPEED` to RAW_SENSORS.
* **New:** `AVAILABLE_MODES` (+ monitor), `FLIGHT_INFORMATION`, `HIGHRES_IMU`, `PARAM_ERROR`
  (sent for `PARAM_SET` of a missing parameter, NaN value or read-only parameter, and for
  `PARAM_REQUEST_READ` of a missing parameter; 4.4.4 was silent), `MISSION_CURRENT` reports
  a PAUSED state, `SYS_STATUS` error-count fields carry dropped-packet counts.
* **`HEARTBEAT`:** `system_status` is `MAV_STATE_BOOT` until initialisation completes (was
  ACTIVE/STANDBY from the first heartbeat). `MAV_MODE_FLAG_GUIDED_ENABLED` now tracks whether
  the horizontal position controller is active rather than a fixed mode list, so it can toggle
  inside a mode; do not use it as a mode indicator.
* **`SET_ATTITUDE_TARGET`:** body rates must be either all supplied or all ignored; a partial
  mask, a non-unit quaternion, or an ignored throttle now calls `hold_position()` instead of
  dropping the packet. 4.6.0 also fixed the angular-rate input frame ("SET_ATTITUDE_TARGET
  angular rate input frame fixed", release notes) — re-verify if you ever use this message.
* **`SET_POSITION_TARGET_GLOBAL_INT`:** same rejection-to-`hold_position()` and NaN/|v|>1000 m/s
  velocity checks as the LOCAL_NED handler.
* **`POSITION_TARGET_LOCAL_NED` feedback:** unchanged on the wire.
* **`REQUEST_DATA_STREAM`:** still supported; the opt-out moved to `MAVn_OPTIONS` bit 2. Copter
  never persisted stream-rate requests in either version.
* **In-flight `PARAM_SET`** is still allowed by default (a scripting-controlled lockdown exists).
* **`MAVn_OPTIONS`** bits: 0 disable MAVLink2 signing on this link, 1 don't forward, 2 ignore
  REQUEST_DATA_STREAM, 3 forward bad-CRC packets. Messages with bad CRC are rejected (4.7).
* **Capabilities and `AUTOPILOT_VERSION`** are unchanged.
* **Alternative interface:** 4.5+ adds DDS/ROS 2 (`AP_DDS`, `AP_ExternalControl`) with velocity
  control, arm and mode services, and pre-arm/takeoff services. Not required, but available.

---

## 3. Failsafes

### 3.1 GCS failsafe (`FS_GCS_ENABLE`, default 0)

* Heartbeats (and `MANUAL_CONTROL`) from any system ID in `MAV_GCS_SYSID`…`MAV_GCS_SYSID_HI`
  reset the timer. With `MAV_GCS_SYSID_HI ≤ MAV_GCS_SYSID` only the single ID counts (4.4.4
  behaviour). The last-seen time per link is now logged in the `MAV` message.
* New action value 7 = Brake or Land. Values 1–6 unchanged. `FS_OPTIONS` bits unchanged
  (bit 1 continue-in-Auto, bit 4 continue-in-pilot-modes; **there is still no "continue in
  Guided on GCS failsafe" option**). Timeout default 5 s unchanged. Brake mode may now trigger
  the GCS-failsafe action (release notes).

### 3.2 Radio failsafe (`FS_THR_ENABLE`, default 1 = RTL)

* Values 0–7 unchanged; `FS_OPTIONS` bit 2 "continue if in Guided on RC failsafe" unchanged.
* `FS_THR_ENABLE = 0` now clears any latched radio failsafe each loop.
* Stabilize, Acro, Drift and Turtle cannot be entered during an RC failsafe; Guided is unaffected.
* `has_valid_input()` is false until RC has ever been seen (hardware receiver *or*
  `RC_CHANNELS_OVERRIDE`). Consequences for a no-transmitter vehicle: pilot-stick paths return
  zero (good), the RC arming checks pass trivially, and the "RC not found" pre-arm still passes
  when overrides are used. If you send `RC_CHANNELS_OVERRIDE`, RC-failsafe logic that 4.4.4
  gated on a physical receiver can now engage.
* `RC_OPTIONS` bit 0 (ignore receiver) now prevents the receiver from being registered at all.
* `RC_FS_TIMEOUT` (default 1 s) now exists on all vehicles.
* Rudder arm/disarm moved into the RC library; hold time is 3 s (was 2 s); rudder disarm is
  refused in non-manual-throttle modes unless landed.

### 3.3 EKF failsafe

* Variances are low-pass filtered by `FS_EKF_FILT` (default 5 Hz) before comparison with
  `FS_EKF_THRESH`, which reduces spurious triggers on transients. `FS_EKF_THRESH = 0` is now
  documented as "Disabled".
* `FS_EKF_ACTION`: 0 Report only (new), 1 Land if mode requires position, 2 AltHold if mode
  requires position, 3 Land from all modes. Default unchanged (1).
* The critical "EKF Failsafe" text is now sent even when no action is taken (report-only,
  landing, or mode does not require position).
* Trigger conditions (velocity variance ≥ threshold, or position variance with a prior
  over-threshold, compass, optical-flow relaxation) are unchanged. `requires_GPS()` became
  `requires_position()`; Guided still requires position.
* External-AHRS variances are now used by the EKF failsafe and arming checks.

### 3.4 Dead reckoning (`FS_DR_ENABLE`, default RTL; `FS_DR_TIMEOUT` 30 s)

Unchanged apart from the `requires_position()` rename. `MAV_CMD_EXTERNAL_POSITION_ESTIMATE`
(4.5+) lets the companion inject an approximate position while dead-reckoning.

### 3.5 Battery failsafe

* `BATT_FS_LOW_ACT`/`CRT_ACT` value 0 is now "Warn only", value 7 = Brake or Land added
  (Copter). Values 1–6 unchanged.
* A battery-monitor *failure* now raises the battery failsafe but takes no action (release notes).
* New `BATTx_OPTIONS` bits (internal-use-only battery, sum-monitor min voltage, …).

### 3.6 Vibration, terrain, crash, thrust loss

* Vibration failsafe (`FS_VIBE_ENABLE`) unchanged; the position controller now reads the
  vibration-compensated vertical velocity directly from AHRS.
* Terrain failsafe logic unchanged; message now names the source ("data missing", "Rangefinder
  Unhealthy", "Unavailable"). A missing mission terrain altitude now also triggers it (4.7.0-beta6).
* Crash check exclusions are now per-mode (`crash_check_enabled()`); thresholds unchanged.
  Parachute release no longer disarms inside the crash checker (handled by the parachute
  library; `CHUTE_OPTIONS` can skip the disarm).
* Thrust-loss check now requires a valid vertical-velocity estimate; thresholds unchanged.
  `FLIGHT_OPTIONS` bits unchanged (0 disable thrust-loss check, 1 disable yaw-imbalance warning,
  2 release gripper on thrust loss).

---

## 4. Arming and pre-arm

* `ARMING_CHECK` → `ARMING_SKIPCHK`: bitmask of checks to **skip**, default 0 (run all), −1
  skips all present and future checks. One-shot conversion: old 0 → −1; old with "All" bit →
  0; old selective mask → inverted mask over bits 1–20 (checks added later will run).
* New `ARMING_NEED_LOC` (Copter default 0). When 1 it is a *mandatory* check ("Need Position
  Estimate") that `ARMING_SKIPCHK` cannot bypass. Leave 0 for a vehicle that arms before it
  has a position.
* New `ARMING_MAGTHRESH` (compass vs world-magnetic-model check, default 100 mGauss),
  `ARMING_CRSDP_IGN` (must be 1 to arm after a crash dump), `ARMING_OPTIONS` bits 1–2
  (suppress armed/disarmed text, skip IMU consistency while ICE running).
* GPS pre-arm checks now run only when the EKF is actually using GPS **and** the mode/fence
  needs position; a vision/optical-flow/external-nav vehicle in Guided no longer trips GPS checks.
* Removed pre-arm failures: "Home too far from EKF origin", "Vehicle too far from EKF origin",
  "Check ANGLE_MAX". New: "System not initialised" (until the scheduler reports initialised),
  "Motor Emergency Stopped" moved to the library (passes if an E-stop aux switch is assigned
  and low), "EKF3 velocity innovations" check (4.6.0-beta5), crash-dump check, fence storage,
  parameter-storage-full, "No SD card"/"Logging failed" (unchanged code, but 4.7 also fails
  pre-arm when no logging backend exists per release notes).
* All Copter pre-arm checks now run and report together instead of stopping at the first
  failure; a newly failing check is reported within 4 s instead of the 30 s cycle.
* Arming from MAVLink in Guided is unchanged (`method_is_GCS()` covers MAVLink and DDS);
  `GUID_OPTIONS` bit 0 still gates transmitter arming. Throttle-high check is still skipped for
  GCS/scripting arming in Guided and Auto.
* `ARMING_REQUIRE = 3/4` auto-arm exists only on Rover.
* `DISARM_DELAY` (10 s) unchanged; the auto-disarm timer now also resets while the *desired*
  spool state is above ground idle.

---

## 5. Mode changes and Guided-specific behaviour

* New refusals in `Copter::set_mode()`: `FLTMODE_GCSBLOCK` (GCS_COMMAND reason only),
  "in fence recovery" (`FENCE_OPTIONS` bit 0, armed, breach active, mode entered by the fence),
  "in RC failsafe" (manual modes only). Everything else (throttle too high, requires position,
  need alt estimate, init failed) unchanged. Mode changes while disarmed still bypass checks.
* `AUTO_RTL` (mode 21) now joins a `DO_RETURN_PATH_START` leg if present before the landing
  sequence.
* Guided takeoff: horizontal control resumes when takeoff completes even below `WP_NAVALT_MIN`;
  `WP_NAVALT_MIN` (metres in both versions) no longer limits attitude during landing; on takeoff
  completion the fence is auto-enabled if `FENCE_AUTOENABLE` = 1 or 2 (new call site) and
  landing gear retracts. Takeoff detection throttle threshold is `min(TKOFF_THR_MAX, 0.9)`.
* Guided pause/resume can now also be driven by RC aux function 178.
* `NAV_GUIDED_ENABLE` limits (`limit_set`) are in metres.
* 4.5 fixes: NaN target protection, Guided angle-control yaw initialisation, CONDITION_YAW
  relative angle, "Guided yaw fix (vehicle might rotate too slowly)". 4.6: internal-error fixes
  when switching between thrust and climb-rate attitude control.
* Custom scripting modes deriving from Guided exist (4.7).

---

## 6. Fence

* `FENCE_AUTOENABLE` and `FENCE_OPTIONS` are now Copter parameters (both default 0).
  `FENCE_OPTIONS` bits: 0 disable mode change during recovery, 1 inclusion-union, 2 notify
  margin breach. New `FENCE_MARGIN_XY`, `FENCE_NTF_FREQ`, `FENCE_ALT_MAX_TP`/`ALT_MIN_TP`
  (altitude frame: AMSL, above home (default), above origin, above terrain; terrain makes the
  terrain database an arming requirement).
* Min-altitude fence is no longer armed immediately on enable; it auto-enables once the vehicle
  climbs above `FENCE_ALT_MIN + margin`, so arming on the ground no longer breaches it.
* Breach checks run at 25 Hz (was 3.3 Hz); "Fence breach cleared" is now reported; breach
  messages name the fence; circle and min-alt fences gained 20 m backup re-fire limits.
* Breach action in Guided is unchanged (disarm if landed, else RTL/Land/SmartRTL/Brake per
  `FENCE_ACTION`; report-only takes no action). Manual-recovery window logic reordered so a
  recovery is evaluated against up-to-date breaches.
* `MAV_CMD_DO_FENCE_ENABLE` param2 selects fence types (see §2.2).
* Fence pre-arm messages are now specific (margin vs radius, storage, polygon breach at arm).

---

## 7. Landing, spool-up and motors

* Land detector: adds "requested lean < 15°" and "attitude error < 30°" to the existing
  motor-at-lower-limit / throttle-mix / stationary / descent-rate / rangefinder / weight-on-wheels
  tests. New `LDET` log message records each condition.
* Takeoff spool-up block is now raised by the motors library after ground-idle spin-up and
  cleared by `Copter::takeoff_check()` only when the ESC RPM checks (`TKOFF_RPM_MIN/MAX`) pass
  **and** CPU load is below 95 % average / 99.5 % peak (boards with ESC telemetry support).
* New `MOT_IDLE_SEC` (hold at ground idle before spool-up, default 0), `MOT_SPOOL_TIM_DN`
  (separate spool-down time, default 0 = use `MOT_SPOOL_TIME`), `MOT_OPTIONS`, `TKOFF_THR_MAX`,
  `TKOFF_RPM_MAX`.
* `ATC_LAND_R/P/Y_MULT` reduce attitude gains while landed (default 1.0 = off).
* `make_safe_ground_handling()` and `PILOT_THR_BHV` semantics unchanged.

---

## 8. Estimator and navigation sources

* EKF2 removed from standard builds (4.5); `AHRS_EKF_TYPE = 2` is no longer valid.
* `EK3_SRC_OPTIONS` default changed from 1 (FuseAllVelocities) to 0; new bits 1
  (AlignExtNavPosWhenUsingOptFlow) and 3 (per-core sources). Vehicles that stored the value
  keep it; vehicles on defaults lose fuse-all-velocities.
* `GPS_*` parameters renamed `GPS1_*`/`GPS2_*` (4.6, converted). `EK3_MAX_FLOW` → `EK3_FLOW_MAX`.
* New: manual EKF lane switching (`EK3_OPTIONS`, `EK3_PRIMARY`), per-core sensor sources,
  external-nav without vertical velocity, `AHRS_ORIGIN_LAT/LON/ALT` and `AHRS_OPTIONS` bits
  3/4 to set an origin without GPS, `MAV_CMD_DO_SET_GLOBAL_ORIGIN`, sanity check on
  `SET_GPS_GLOBAL_ORIGIN` altitude, ODOMETRY/VISION_POSITION_ESTIMATE covariance handling fixed.
* Position controller EKF-reset handling is explicit per sub-mode (see control-path document).
* DCM fallback: Copter never falls back to DCM; `AHRS_OPTIONS` bits are Plane/Rover concerns.

---

## 9. Other parameter renames (auto-converted unless noted)

`LAND_SPEED` → `LAND_SPD_MS`, `LAND_SPEED_HIGH` → `LAND_SPD_HIGH_MS`, `LAND_ALT_LOW` →
`LAND_ALT_LOW_M`; `RTL_*` → metre-based `RTL_*_M` sub-group; `PHLD_*` sub-group;
`PILOT_SPEED_UP/DN` → `PILOT_SPD_UP/DN`, `PILOT_ACCEL_Z` → `PILOT_ACC_Z`, `PILOT_TKOFF_ALT` →
`PILOT_TKO_ALT_M`; `CIRCLE_RADIUS` → `CIRCLE_RADIUS_M`; `AVOID_ANGLE_MAX` → `AVOID_ANG_MAX`;
`COMPASS_TYPEMASK` → `COMPASS_DISBLMSK`; `NET_ENABLED` → `NET_ENABLE`; `DDS_PORT` →
`DDS_UDP_PORT`; `PLDP_RNG_MIN` index reused as `PLDP_RNG_MAX`. `GPS_TC_BLEND` removed.
Control-path renames (`PSC_`, `ATC_`, `WPNAV_` → `WP_`, `ANGLE_MAX` → `ATC_ANGLE_MAX`) are in the
companion document. `LOIT_OPTIONS` coordinated turns default on (Loiter only).

---

## 10. Logging and analysis tooling

* Log file names are long-form only (`00000001.BIN`); `FMT` messages are written on demand
  through the file, not all at the start.
* Position controller logs (`PSCN/E/D`) are in NED metres with an added desired-position field;
  `GUIP` is NED metres; `CTUN` climb rate in m/s; `ControlMonitor` (`CTRL`) removed; `GEN` → `RICH`;
  new `LDET`, `ANG`, `MISE`, `UART`, spool-state, Unix-epoch and per-link `MAV` last-seen fields;
  `ATT` angles as floats; `PID` messages carry reset/I-set/limit flags; `RCI/RCI2` carry
  valid-input and failsafe flags.
* `LOG_BITMASK` includes PIDs by default (4.6); `LOG_MAV_RATEMAX` default 10.

---

## 11. Platform-level items

* Fast rate thread (`FSTRATE_ENABLE`, default off) runs rate loops at gyro rate; raises CPU load.
* Second USB endpoint defaults to MAVLink (was SLCAN) except CubePilot boards (4.5).
* Ethernet/PPP networking, DroneCAN replaces UAVCAN, CAN-FD, more MAVLink ports (8).
* Several features removed from small-flash boards (External AHRS on <2 MB, Beacon, Generator,
  KDECAN, Volz/Robotis servos, Winch).
* 4.6.1/4.6.3 and 4.7.0 contain bootloader and flash-ECC fixes that prevent firmware erasure on
  H7 boards using flash for parameter storage; do not stop at 4.6.0.
* Board networking port-type changes require a reboot.

---

## 12. Consolidated migration checklist

1. Update every parameter name your stack reads or writes (§1 items 1–2, §9, and the control
   document). Re-apply stream rates as `MAVn_*` or via `SET_MESSAGE_INTERVAL` with intervals no
   faster than 0.8 × `SCHED_LOOP_RATE` and `param3 = 0`.
2. Confirm after first boot: `MAV_SYSID`, `MAV_GCS_SYSID` (and set `MAV_GCS_SYSID_HI` if GCS and
   companion use different IDs), `MAV_OPTIONS`, `ARMING_SKIPCHK`, `MAVn_OPTIONS`.
3. Replace `SET_MODE` with `MAV_CMD_DO_SET_MODE` or watch `HEARTBEAT.custom_mode`; expect
   `MAV_STATE_BOOT` before initialisation; stop using `GUIDED_ENABLED` as a mode indicator.
4. Audit result-code handling for DO_CHANGE_SPEED, MISSION_START, NAV_TAKEOFF (COMMAND_INT
   frame), DO_FENCE_ENABLE param2, DO_SET_ROI_NONE.
5. Make sure the vehicle is never left with a lean-angle demand after touchdown, otherwise land
   detection and auto-disarm will not trigger.
6. Check CPU headroom on the autopilot before enabling additional streams or `FSTRATE_ENABLE`;
   the takeoff CPU-overload gate is new.
7. Keep `FLTMODE_GCSBLOCK = 0`, `FENCE_OPTIONS` bit 0 clear, `ARMING_NEED_LOC = 0` unless you
   deliberately want those locks.
8. Decide on `FS_EKF_ACTION` (new report-only option) and `FS_EKF_FILT`; re-verify
   `EK3_SRC_OPTIONS` if you rely on fusing multiple velocity sources.
9. If you send `RC_CHANNELS_OVERRIDE`, review radio-failsafe behaviour, since overrides now
   count as RC input.
10. Update log parsers for the renamed/re-scaled messages and long log filenames.
