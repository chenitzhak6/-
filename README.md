# Autonomous Red-Ball Tracking Companion Computer

Vision-guided autonomous tracking firmware for a **Seeed XIAO ESP32-S3 Sense**
(OV3660 camera) acting as a companion computer to a **Pixhawk / ArduCopter**
flight controller over MAVLink.

The ESP32 detects a fixed red, roughly circular ball, tracks it with a
CamShift-style back-projection + Kalman filter, and — while the autopilot is in
**GUIDED** mode — commands the drone to scan for the ball and then **follow it**
(keep it centered and at a fixed distance). A built-in web page streams the
camera with a live tracking overlay and exposes a few self-contained experiments
for data collection.

> This firmware **does not land on the target.** An earlier version commanded
> `LAND`; the mission now performs continuous *dynamic tracking* instead.

---

## 1. Hardware

| Part | Notes |
|------|-------|
| Seeed XIAO ESP32-S3 **Sense** | with PSRAM; runs the vision + control firmware |
| OV3660 camera | onboard the XIAO Sense expansion board |
| Pixhawk flight controller | running **ArduCopter** |
| Red ball | the target; calibration assumes ~24 cm diameter |

### Wiring (MAVLink, UART)

| ESP32-S3 | Pixhawk | |
|----------|---------|---|
| GPIO **44** (RX) | TELEM **TX** | ESP receives |
| GPIO **43** (TX) | TELEM **RX** | ESP transmits |
| GND | GND | common ground |

UART runs at **115200 baud** on `Serial1`. Set the matching Pixhawk telemetry
port to `MAVLink2`, `115200`.

ESP32 MAVLink identity: `SYSID 42`, component `ONBOARD_COMPUTER`.
It listens for the autopilot heartbeat and adopts that system/component as the
target.

---

## 2. Build & flash

**Arduino IDE / arduino-cli**, board = *XIAO_ESP32S3*, **PSRAM enabled (OPI)**.

Required libraries / cores:
- ESP32 Arduino core (provides `esp_camera`, `esp_http_server`, `img_converters`).
- A **MAVLink** library exposing `MAVLink.h` (e.g. the ArduPilot-generated
  `c_library_v2` / `common` dialect).

Open `red_final.ino`, select the XIAO ESP32-S3 board, enable PSRAM, and upload.

---

## 3. Network & web UI

On boot the firmware starts its own Wi-Fi access point:

```
SSID : XIAO_RED_TRACKER
PASS : 12345678
```

Connect to it, then open:

| URL | What it serves |
|-----|----------------|
| `http://192.168.4.1/`            | Web UI + tracking overlay (port 80) |
| `http://192.168.4.1:81/stream`   | Raw MJPEG video (port 81) |
| `http://192.168.4.1/tracking_data` | JSON telemetry (polled by the UI) |
| `http://192.168.4.1/exp?v=N`     | FPS/exposure experiment (see below) |
| `http://192.168.4.1/trial?start=1` | Start a detection-time trial |
| `http://192.168.4.1/reset`       | Reset tracker memory (Kalman/counters) |
| `http://192.168.4.1/learn`       | *Hidden debug* — re-learn hue histogram from the center ROI (not used in flight) |

Two **separate HTTP servers** run on ports 80 and 81 so the heavy MJPEG encode
on port 81 never blocks the UI/JSON on port 80. The bounding box and telemetry
are drawn **in the browser** from the JSON, not burned into the video.

---

## 4. How detection works

Processing runs at **QVGA 320×240, RGB565**.

1. **Color gate (HSV).** Each pixel is converted RGB565 → HSV. A pixel is "red"
   if its saturation/brightness clear the floors and its hue sits at *either*
   end of the 0..180 circle (red wraps around 0/180):
   `hue ≤ RED_HUE_LO` **or** `hue ≥ RED_HUE_HI`.
   `RED_SAT_MIN` is intentionally low (**40**) so a sun-washed ball at altitude
   — which desaturates badly in bright light — is still detected. The grass /
   dirt / shadow background contributes almost no red-hue pixels at this floor,
   so lowering it does not create false positives.
2. **Shape gate.** The red blob must also pass area, aspect-ratio, bounding-box
   fill (circularity), and border-ratio checks, so other red objects and noise
   are rejected.
3. **Confirmation hysteresis.** A lock requires `DETECTION_CONFIRM_FRAMES`
   consecutive good frames to latch ON, and `LOST_CONFIRM_FRAMES` consecutive
   bad frames to drop — so a single stray red streak neither creates nor kills a
   detection.

> **Critical fix:** the camera stores RGB565 with the two bytes swapped relative
> to a native little-endian read. `rgb565_to_hsv()` swaps them before unpacking.
> Without this, the hue is scrambled and the tracker locks onto the wrong color.

---

## 5. How tracking works

- **Back-projection (CamShift-style)** locates the blob inside a search window
  each frame.
- A **4-state Kalman filter** `[x, y, vx, vy]` smooths position and estimates
  pixel velocity.
- A **velocity LEAD / feed-forward** term steers toward the *predicted* position
  (`x + vx · TRACK_LEAD_FRAMES`) so a moving ball is anticipated rather than
  chased from behind. The lead is clamped to avoid spikes right after
  re-acquisition.
- **Loss handling:** a brief loss triggers a local re-acquisition search around
  the last position; a longer loss sweeps the whole frame to re-seed, accepting
  a new lock only when red pixels are densely concentrated (rejecting scattered
  reddish background).

### Distance estimation

The **tight** red bounding-box area falls off as 1/distance²:

```
distance_m = sqrt( K / area_px2 ),   K = 2062 px²·m²
```

`K` is calibrated from the measured table for a ~24 cm ball, anchored at the
1.5 m hold point. The estimate is accurate near the hold distance; far away the
ball loses pixels and reads long, which only makes the approach conservative.

---

## 6. Mission state machine (GUIDED only)

All autopilot control happens **only in GUIDED** mode. Entering GUIDED restarts
the mission from the top; exiting it returns to `IDLE` and sends a hover/brake so
no stale velocity target stays latched.

```
IDLE
  └─(enter GUIDED)─▶ GUIDED_DELAY        wait 5 s (GUIDED_START_DELAY_MS)
                       └──────────────▶ SCANNING
SCANNING   rotate in 60° yaw-rate steps, settle between steps,
           until the ball is confirmed
                       └──(ball found)─▶ TRACKING
TRACKING   stream BODY-frame velocity + yaw-rate setpoints:
             • yaw    → keep the ball horizontally centered
             • vx     → hold the set distance (default 1.5 m)
             • vz     → (optional) keep it vertically centered
           lost briefly → brake to hover
           lost > 2.5 s (TRACK_LOST_RESCAN_MS) → back to SCANNING
```

**Unified yaw architecture.** Both SCAN and TRACK use the *same*
`SET_POSITION_TARGET_LOCAL_NED` yaw-**rate** stream, so the two stages never
fight over the yaw axis. There is no `CONDITION_YAW` in the active path — that
mixed-mechanism conflict was removed. Setpoints refresh at **10 Hz** because
ArduPilot expires GUIDED targets after ~3 s.

Three PID loops drive the axes (distance → vx, error-x → yaw rate, error-y → vz),
with deadbands, output clamps, and slew limiting on the translational axes.

---

## 7. Important tuning constants

| Constant | Default | Meaning |
|----------|---------|---------|
| `TRACK_DIST_SET_M` | `1.5` | hold distance (m) |
| `DIST_CAL_AREA_M2` | `2062` | distance calibration `K` (px²·m²) |
| `TRACK_YAW_SIGN` | `-1.0` | yaw direction for this camera mounting |
| `TRACK_ALT_SIGN` | `+1.0` | vertical direction sign |
| `TRACK_ENABLE_ALT_CONTROL` | `true` | enable vertical (vz) tracking |
| `TRACK_LEAD_FRAMES` | `2.0` | frames ahead the LEAD term aims |
| `TRACK_VX_MAX_MS` / `TRACK_VZ_MAX_MS` | `0.8` / `0.4` | velocity limits (m/s) |
| `TRACK_YAWRATE_MAX` | `0.6` | yaw-rate limit (rad/s) |
| `SCAN_YAW_DEG` / `SCAN_YAW_SPEED_DPS` | `60` / `15` | scan step size / speed |
| `RED_SAT_MIN` | `40` | red saturation floor (tuned for sunlight) |
| `RED_HUE_LO` / `RED_HUE_HI` | `12` / `160` | red hue band edges (0..180) |
| `DETECTION_CONFIRM_FRAMES` / `LOST_CONFIRM_FRAMES` | `3` / `8` | lock/drop hysteresis |

> **Signs are mounting-dependent.** The sensor runs **vflip + hmirror** (the
> camera is mounted upside-down/mirrored), so `TRACK_YAW_SIGN` and
> `TRACK_ALT_SIGN` must be verified on the bench. A wrong sign turns the control
> loop into positive feedback and pushes the target out of frame. `-1.0` for yaw
> was confirmed in a field test; flip it if a later test shows the airframe
> turning away from the ball.

---

## 8. Built-in experiments

All three run independently of flight and can be exercised on the bench (no
Pixhawk needed).

- **Detection / distance trial.** The web page (or `/trial?start=1`) starts a
  timed run; the ESP32 measures how long until the ball is detected for
  `EXP_STABLE_FRAMES` consecutive *processed* frames, freezing the result and the
  bounding box. A 15 s timeout records "no detection." Counting happens in the
  frame task (the browser polls too slowly to count frames).
- **FPS / exposure experiment.** `/exp?v=N` switches the sensor to manual
  exposure (`aec_value = N`): shorter integration → higher FPS but darker, with
  auto-gain compensating. `/exp?v=0` returns to the known-good auto exposure.
- **Mission detection-time telemetry.** Time from GUIDED entry to the first
  stable lock, reported via the JSON telemetry.

---

## 9. Performance notes

- Processing target is QVGA RGB565; ~**11 FPS** practical streaming, with ~15 FPS
  the realistic ceiling for this pipeline on this hardware.
- **Single frame owner:** the tracking loop is the only caller of
  `esp_camera_fb_get()`; it copies each processed frame into a shared preview
  buffer, and the MJPEG task encodes from that copy. This stops the stream task
  from stealing frames from detection.

---

## 10. Safety checklist

1. **Remove the propellers** for all first tests.
2. Verify GUIDED entry/exit and mode changes on the bench before flight.
3. Verify the **yaw and vertical signs** with a hand-moved ball, props off —
   confirm the airframe turns/climbs *toward* the ball.
4. Confirm `TRACK_VX_MAX_MS`, `TRACK_VZ_MAX_MS`, and `TRACK_YAWRATE_MAX` are
   conservative for your airframe before arming.
5. Exiting GUIDED always sends a hover/brake; keep a manual mode ready on the
   transmitter to take over.

---

## 11. Web endpoints (quick reference)

| Endpoint | Port | Purpose |
|----------|------|---------|
| `/` | 80 | UI + overlay |
| `/tracking_data` | 80 | JSON telemetry |
| `/trial?start=1` | 80 | start detection trial |
| `/exp?v=N` | 80 | exposure/FPS experiment (`0` = auto) |
| `/reset` | 80 | reset tracker memory |
| `/learn` | 80 | hidden hue-histogram debug path |
| `/stream` | 81 | MJPEG video |
