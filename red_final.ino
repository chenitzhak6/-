/* ===========================================================================
 *  XIAO ESP32-S3 Sense + OV3660  —  Autonomous Red-Ball Tracking Companion
 *  Vision pipeline: HSV red + circular-shape detection -> CamShift back-
 *  projection -> Kalman filter (with velocity feed-forward / lead).
 *  Autopilot: Pixhawk / ArduCopter over MAVLink. Mission in GUIDED:
 *  delay -> scan -> dynamic visual tracking (centering + range hold). NO LAND.
 *
 *  WHAT THIS DOES
 *  --------------
 *  1. Wi-Fi access point + web monitor.
 *       SSID: XIAO_RED_TRACKER   PASS: 12345678
 *       UI + JSON  : http://192.168.4.1/        (port 80)
 *       MJPEG video: http://192.168.4.1:81/stream
 *     The browser draws the tracking box + live telemetry over the stream.
 *
 *  2. Red-ball detection — NO "learn" step.
 *       The target is a fixed red, roughly circular ball. The detector gates
 *       pixels by HSV (red hue wraps both ends of 0..180, plus saturation /
 *       brightness floors) and then validates SHAPE (area, aspect ratio,
 *       bounding-box fill / circularity, border ratio) to reject other red
 *       objects. RED_SAT_MIN was lowered to 40 so a sun-washed ball at altitude
 *       is still caught. The old hue-histogram "LEARN" path survives only as a
 *       hidden /learn debug route; the flight detector does not use it.
 *
 *  3. Tracking — CamShift-style back-projection finds the blob each frame; a
 *       4-state Kalman filter [x, y, vx, vy] smooths position and estimates
 *       pixel velocity. A feed-forward LEAD term aims where the ball is GOING
 *       (not where it is), so a moving target is anticipated, not chased.
 *       Brief loss is handled by a local re-acquisition search; a longer loss
 *       sweeps the whole frame to re-seed.
 *
 *  4. Distance — the tight red bounding-box AREA (px^2) falls off as
 *       1/distance^2, so distance_m = sqrt(K / area), with K calibrated from the
 *       measured table (24 cm ball, K = 2062 px^2*m^2). The controller holds a
 *       set distance (default 1.5 m) by driving forward/back velocity.
 *
 *  5. MAVLink to Pixhawk on Serial1 (RX=44, TX=43, 115200), ArduCopter.
 *
 *  6. Mission logic — runs ONLY in GUIDED. On each new GUIDED entry:
 *       a. wait GUIDED_START_DELAY_MS (5 s).
 *       b. SCAN: rotate in SCAN_YAW_DEG (60°) steps, settling between steps,
 *          via a yaw-RATE setpoint stream, until the ball is confirmed.
 *       c. TRACK: stream BODY-frame velocity + yaw-rate setpoints
 *          (SET_POSITION_TARGET_LOCAL_NED) to keep the ball centered (yaw),
 *          hold range (forward/back), and optionally hold it vertically
 *          centered (climb/descend). This REPLACES the old LAND behavior —
 *          the drone now follows the ball, it does not land on it.
 *       d. If the target is lost while TRACKING, brake to hover; if it stays
 *          lost past TRACK_LOST_RESCAN_MS (2.5 s), return to SCAN.
 *     Exiting and re-entering GUIDED restarts the whole mission.
 *
 *     IMPORTANT: SCAN and TRACK both use the SAME yaw-RATE stream, so they never
 *     fight over the yaw axis. There is no CONDITION_YAW in the active path
 *     (that mixed-architecture conflict was removed). TRACK_YAW_SIGN is -1.0f
 *     for this camera mounting (vflip + hmirror); it was flipped after a field
 *     test where +1.0f drove the airframe AWAY from the target.
 *
 *  BUILT-IN EXPERIMENTS (independent of flight; bench-runnable)
 *  -----------------------------------------------------------
 *   - Detection / distance trial: the web page starts a timed trial; the ESP32
 *     measures how long until the ball is detected for EXP_STABLE_FRAMES
 *     consecutive processed frames (15 s timeout = "no detection").
 *   - FPS / exposure experiment: /exp?v=N switches to manual exposure (shorter
 *     integration -> higher FPS, auto-gain compensates); /exp?v=0 = back to auto.
 *   - Mission detection-time telemetry: time from GUIDED entry to stable lock.
 *
 *  KEY LOW-LEVEL FIXES BAKED IN
 *  ----------------------------
 *   - RGB565 byte-swap in rgb565_to_hsv() (the camera stores the two bytes
 *     swapped; without the swap the hue is scrambled and it locks onto the
 *     wrong color).
 *   - Sensor vflip + hmirror ON (camera mounted upside-down / mirrored), which
 *     is why the control-loop SIGNS (TRACK_YAW_SIGN / TRACK_ALT_SIGN) matter.
 *   - One owner of esp_camera_fb_get(): the tracking loop copies each frame to a
 *     shared preview buffer; the stream task encodes from that copy so it never
 *     steals frames from detection. Separate HTTP servers on ports 80 and 81.
 *
 *  SAFETY
 *  ------
 *   - Bench-test with propellers REMOVED first; verify mode changes and the
 *     yaw / vertical SIGNS before any flight (a wrong sign is positive feedback
 *     and pushes the target out of frame).
 *   - Tracking streams real velocity setpoints — confirm TRACK_VX_MAX_MS /
 *     TRACK_VZ_MAX_MS / TRACK_YAWRATE_MAX are sane for your airframe.
 *   - ArduPilot expires GUIDED targets after ~3 s; setpoints refresh at 10 Hz.
 * =========================================================================*/
#include <Arduino.h>
#include <WiFi.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include "img_converters.h"
#include "esp_heap_caps.h"     // heap_caps_malloc() for the shared preview buffer
#include <MAVLink.h>

// ========================= USER CONFIG =========================

static const char* AP_SSID = "XIAO_RED_TRACKER";
static const char* AP_PASS = "12345678";          // >= 8 chars

// MAVLink UART
static const int      MAV_RX_PIN = 44;             // ESP32 RX <- Pixhawk TX
static const int      MAV_TX_PIN = 43;             // ESP32 TX -> Pixhawk RX
static const uint32_t MAV_BAUD   = 115200;

// ESP32 MAVLink identity
static const uint8_t ESP_SYS_ID  = 42;
static const uint8_t ESP_COMP_ID = MAV_COMP_ID_ONBOARD_COMPUTER;

// ArduCopter custom modes
static const uint32_t COPTER_MODE_GUIDED = 4;
static const uint32_t COPTER_MODE_LAND   = 9;

// Mission timing
static const uint32_t GUIDED_START_DELAY_MS = 5000;
static const uint32_t SCAN_INTERVAL_MS      = 4000;
static const float    SCAN_YAW_DEG          = 60.0f;
static const float    SCAN_YAW_SPEED_DPS    = 15.0f;   // 60 deg / 4 s
static const float    SCAN_YAW_DIRECTION    = +1.0f;   // +1 = CW scan steps, -1 = CCW

// Centering (legacy; folded into TRACKING below, kept so old refs compile)
static const int   CENTER_TOLERANCE_PX   = 40;   // |error_x| under this = centered (QVGA)
static const float CENTER_YAW_SPEED_DPS  = 10.0f;
static const uint32_t CENTER_YAW_MIN_MS  = 1200;
static const int   CENTERED_CONFIRM_N    = 4;

// ===================== DYNAMIC TRACKING (replaces LAND) =====================
// In GUIDED, once the target is confirmed we stream SET_POSITION_TARGET_LOCAL_NED
// velocity + yaw-rate setpoints (BODY frame) to hold the ball centered and at a
// fixed apparent size (=> fixed distance). No landing.
//
// --- DISTANCE HOLD, estimated in METERS from the measured bbox AREA. ---
// The tight red bbox AREA (px^2 = bb_w*bb_h) falls off as 1/distance^2:
//        area_px2  ~=  DIST_CAL_AREA_M2 / distance_m^2
// so we estimate distance and do PID on the distance error in METERS (intuitive).
//        distance_m = sqrt(DIST_CAL_AREA_M2 / area_px2)
//
// CALIBRATED from your table (ball = 24 cm), anchored at the 1.5 m hold point:
//        K = area(1.5m) * 1.5^2 = 916.4 * 2.25 = 2062 px^2*m^2
// Your near-field rows confirm it: est. distance at 1.5/2.0/2.5 m = 1.50/1.99/2.54 m.
// (Past ~3 m the ball loses pixels and the estimate reads long, but we hold at
// 1.5 m where it's accurate, so that bias only makes the approach conservative.)
static const float DIST_CAL_AREA_M2 = 2062.0f;   // px^2 * m^2  (from your measured table)

static const float TRACK_DIST_SET_M      = 1.5f;  // hold distance
static const float TRACK_DIST_DEADBAND_M  = 0.15f; // within +/-0.15 m of 1.5 m -> hold (vx=0)
static const float TRACK_DIST_EST_MAX_M   = 6.0f;  // ignore absurd estimates (tiny/garbage box)

// --- Centering deadbands (px). Halved vs VGA because the QVGA frame is 320 wide. ---
static const int   TRACK_ERRX_DEADBAND_PX = 13;
static const int   TRACK_ERRY_DEADBAND_PX = 13;

// --- Output limits (physical, resolution-independent) ---
static const float TRACK_VX_MAX_MS   = 0.8f;    // m/s max fwd/back
static const float TRACK_VZ_MAX_MS   = 0.4f;    // m/s max climb/descend
static const float TRACK_YAWRATE_MAX = 0.6f;    // rad/s (~34 deg/s)

// --- Yaw direction sign (CRITICAL: verify on the bench with props REMOVED) ---
// The camera runs hmirror+vflip at the sensor (see setupCamera), so the frame the
// tracker measures is mirrored relative to the raw sensor readout. err_x is then
// computed on that mirrored frame (err_x = kf_x - FRAME_CX). Whether err_x>0
// (target on the RIGHT of the BROWSER image) needs a clockwise (+) or
// counter-clockwise (-) BODY yaw to re-center it depends on the physical camera
// mounting (upside-down + mirrored) and CANNOT be known from the code alone.
// If this sign is wrong, the yaw loop is positive feedback: a small offset drives
// the airframe the wrong way, pushing the target out of frame — exactly the
// "rotates the object out of view" symptom.
//
// BENCH TEST (props off, GUIDED, watch the airframe — NOT the screen):
//   Hold the ball to the RIGHT of center in the browser view.
//     - Airframe yaws TOWARD the ball (re-centers it):  keep this value
//     - Airframe yaws AWAY (ball exits frame):           flip the sign
// This mirrors the existing TRACK_ALT_SIGN pattern used for the vertical axis.
// DEFAULT IS NOW -1.0f: in the field, with hmirror+vflip ON, the +1.0f loop drove
// the airframe AWAY from the target ("rotates the object out of view"), so the
// correct sign for this camera mounting is -1.0f. If a future bench test shows it
// turning away again, flip it back to +1.0f.
static const float TRACK_YAW_SIGN = -1.0f;      // was +1.0f; flipped after field test

// --- Kalman velocity LEAD (feed-forward) for tracking a MOVING target ---
// The yaw/alt loops normally steer to the ball's CURRENT pixel position (kf_x,
// kf_y). For a fast-moving ball that means the drone always chases from behind.
// Instead we steer to a PREDICTED position kf_x + kf_vx * lead, so the airframe
// anticipates the motion. kf_vx/kf_vy are in pixels-per-Kalman-step (per frame),
// so TRACK_LEAD_FRAMES is "how many frames ahead to aim".
//   0.0f  = off (steer to current position, original behavior)
//   1-3   = typical; compensates sensor->actuation latency without overshoot
// RAISE it if the drone lags behind a moving ball; LOWER it if tracking
// oscillates/over-anticipates. Bench-verify with a hand-moved ball, props OFF.
static const float TRACK_LEAD_FRAMES = 2.0f;
// Safety clamp: the velocity estimate is noisy right after (re)acquisition, so
// cap how many pixels the lead term may add. Stops a velocity spike from throwing
// a large false yaw/alt correction. Keep it a fraction of the half-frame width.
static const int   TRACK_LEAD_MAX_PX = 40;

// Degrees -> radians, for the yaw-rate scan (SET_POSITION_TARGET uses rad/s).
static const float DEG2RAD = 0.017453292519943295f;
// After each 60-deg scan step, hold still this long so the detector gets a clean,
// motion-blur-free frame to lock onto before the next rotation step begins.
static const uint32_t SCAN_SETTLE_MS = 600;

// --- Slew (smoothing): max change in translational velocity per command tick ---
static const float TRACK_VX_SLEW_MS  = 0.10f;
static const float TRACK_VZ_SLEW_MS  = 0.06f;

// --- Setpoint cadence. ArduPilot expires GUIDED targets after ~3 s; refresh fast. ---
static const uint32_t TRACK_CMD_INTERVAL_MS = 100;   // 10 Hz

// --- Loss handling ---
static const uint32_t TRACK_LOST_RESCAN_MS = 2500;   // lost this long -> re-SCAN

// --- Vertical (err_y -> vz) control: climb/descend to keep the ball vertically
//     centered, i.e. follow the object's vertical motion. ENABLED per your request.
//     The SIGN depends on camera mounting (your sensor runs vflip+hmirror), so
//     VERIFY ON THE BENCH, props off: move the ball toward the TOP of the browser
//     view and confirm track_vz goes the way you expect. If the drone would climb
//     when it should descend, flip TRACK_ALT_SIGN to -1.
//     err_y>0 = ball BELOW center in the shown image.
static const bool  TRACK_ENABLE_ALT_CONTROL = true;
static const float TRACK_ALT_SIGN           = +1.0f;   // flip to -1.0f if inverted

// ----- Gains. Start P-only; add D if it oscillates, add I only if it settles short. -----
// Distance loop: distance error (METERS) -> m/s. 0.3 m error * 1.0 = 0.3 m/s.
//   Raise KP_DIST for snappier closing; lower it (or widen the deadband) on surge.
static const float KP_DIST = 1.0f,    KI_DIST = 0.0f, KD_DIST = 0.20f;
// Yaw loop: err_x (px) -> rad/s. 50px*0.008 = 0.4 rad/s.
static const float KP_YAW  = 0.008f,  KI_YAW  = 0.0f, KD_YAW  = 0.0016f;
// Vertical loop: err_y (px) -> vz (m/s).
static const float KP_ALT  = 0.0050f, KI_ALT  = 0.0f, KD_ALT  = 0.0010f;

// Detection confirmation
static const int DETECTION_CONFIRM_FRAMES = 3;   // consecutive good frames to LATCH ON
// Hysteresis: once locked, require this many consecutive BAD frames to drop the lock.
// Stops a single off-frame (a stray red streak / blob) from killing a stable detection.
static const int LOST_CONFIRM_FRAMES      = 8;   // consecutive bad frames to LATCH OFF

// Frame geometry  (PROCESSING resolution = QVGA 320x240)
static const int FRAME_W  = 320;
static const int FRAME_H  = 240;
static const int FRAME_CX = FRAME_W / 2;
static const int FRAME_CY = FRAME_H / 2;

// Initial ROI (QVGA).
static int ROI_X = 130, ROI_Y = 90, ROI_WIDTH = 60, ROI_HEIGHT = 60;

// Tracker thresholds (QVGA 320x240)
static const uint8_t BP_THRESHOLD    = 40;
static const int     SEARCH_PAD      = 30;   // QVGA
static const float   SCALE_GAIN      = 0.25f;
static const int     MIN_WIN         = 16;   // QVGA
static const int     MAX_WIN         = 200;  // QVGA
static const float   MIN_FILL_RATIO  = 0.04f;
static const int     MAX_LOST_FRAMES = 30;

// Re-acquisition: how many lost frames before we sweep the WHOLE frame again,
// and how big a position jump counts as "re-acquired elsewhere" (reset Kalman).
static const int     REACQUIRE_AFTER_LOST = 5;
static const int     REACQUIRE_JUMP_PX    = 60;   // QVGA
// Re-acquisition evidence gate. A genuine target concentrates most of its
// matching mass in a small region; diffuse background does not. To start a NEW
// lock we require BOTH an absolute floor on the 3x3 block mass AND that the
// block holds a large share of all matching mass in the frame.
//  - If it locks onto background when the target is gone: raise these.
//  - If it won't re-acquire a real target: lower them.
static const uint32_t REACQUIRE_MIN_BLOCK_MASS    = 12000;
static const float    REACQUIRE_MIN_CONCENTRATION = 0.40f;
// NOTE: these two thresholds are mass-based (sum of back-projection) and only
// matter for the optional /learn path; the active red detector uses the
// RED_REACQ_* counts below. They may need empirical re-tuning after a field test.

// ===== Red-ball detection (fixed COLOR + circular SHAPE) =====
// Replaces the old "learn-on-demand" hue histogram: no LEARN step is needed,
// the tracker locks straight onto a red, roughly circular blob.
// Hue is 0..180 (OpenCV-style). Red wraps the ends, so a pixel is "red" when
// hue <= RED_HUE_LO  OR  hue >= RED_HUE_HI, with enough saturation/value.
static const uint8_t  RED_HUE_LO     = 12;
static const uint8_t  RED_HUE_HI     = 160;
// Tuned from your shade/sun field samples: at altitude in bright sun the ball
// washes out to saturation ~40-65 (not 130+), so the old SAT_MIN=80 threw away
// most of the ball. The grass/dirt/shadow background has ~0 red-hue pixels even
// at S>=40, so lowering the saturation floor is safe (no false positives).
static const uint8_t  RED_SAT_MIN    = 40;     // min saturation for a red pixel (was 80)
static const uint8_t  RED_VAL_MIN    = 40;     // min brightness
static const uint8_t  RED_VAL_MAX    = 255;    // allow bright sunlit/specular red (was 250)
static const uint32_t RED_MIN_AREA   = 35;     // min red pixels (ball is ~18-20px at altitude) (was 60)
static const float    RED_FILL_MIN   = 0.35f;  // looser for small/patchy ball (was 0.42)
static const float    RED_ASPECT_LO  = 0.65f;  // bbox aspect: round -> ~1 (ball seen 0.82-1.31)
static const float    RED_ASPECT_HI  = 1.55f;  // reject elongated red objects
static const float    RED_BORDER_MAX = 0.40f;  // looser; background here is clean (was 0.25)
// Circularity: red_area / bounding-box_area. A filled DISK fills ~0.6-0.8 of its
// bbox; a SOLID square/rectangle fills ~1.0; a thin/irregular/multi-blob shape
// fills much less. This band keeps the round ball but rejects other red shapes.
static const float    RED_BBOX_FILL_MIN = 0.38f;  // reject sparse / irregular / multi-blob
static const float    RED_BBOX_FILL_MAX = 0.93f;  // reject solid blocks (ball never fills its bbox)
static const float    RED_WIN_K      = 2.6f;   // window side = K * blob radius
// Whole-frame re-acquisition gate, in RED PIXEL COUNTS (not histogram mass).
static const uint32_t RED_REACQ_MIN_BLOCK_PX = 25;    // small far ball needs a lower floor (was 40)
static const float    RED_REACQ_MIN_CONC     = 0.18f; // (was 0.30)

// Browser preview resolution. Processing is QVGA 320x240, so the preview is the
// same frame encoded directly (no downsample needed at this resolution).
static const int STREAM_W = 320;
static const int STREAM_H = 240;

// MJPEG stream throttle. The stream task encodes JPEG (heavy) and grabs frame
// buffers; running it flat-out starves the tracking loop. The preview is for
// monitoring only, so cap it low (~5 fps) and keep CPU/buffers for detection.
static const uint32_t STREAM_MIN_INTERVAL_MS = 90;   // ~11 FPS cap (= processing rate)
// JPEG quality for the browser preview (0-100; lower = smaller/faster, less CPU &
// bandwidth). 80 was crisp but heavy; ~65 streams noticeably faster.
static const int STREAM_JPEG_QUALITY = 65;

// Histogram / HSV masking
static const int HIST_BINS = 16;
static const int SAT_MIN   = 50;
static const int VAL_MIN   = 40;
static const int VAL_MAX   = 240;

// Kalman tuning
static const float KF_Q_POS = 1.0f;
static const float KF_Q_VEL = 4.0f;
static const float KF_R     = 8.0f;

// ==================== XIAO ESP32-S3 Sense Camera Pins ====================
#define PWDN_GPIO_NUM   -1
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM   10
#define SIOD_GPIO_NUM   40
#define SIOC_GPIO_NUM   39
#define Y9_GPIO_NUM     48
#define Y8_GPIO_NUM     11
#define Y7_GPIO_NUM     12
#define Y6_GPIO_NUM     14
#define Y5_GPIO_NUM     16
#define Y4_GPIO_NUM     18
#define Y3_GPIO_NUM     17
#define Y2_GPIO_NUM     15
#define VSYNC_GPIO_NUM  38
#define HREF_GPIO_NUM   47
#define PCLK_GPIO_NUM   13

// ========================= GLOBAL STATE =========================
static httpd_handle_t http_main   = nullptr;
static httpd_handle_t http_stream = nullptr;

// Target hue histogram
static uint32_t targetHist[HIST_BINS] = {0};
static volatile bool histReady = true;         // red detector is always ready (no LEARN needed)
static volatile bool learnRequest = false;     // set by /learn handler

struct Rect { int x, y, w, h; };
static Rect trackWin = {ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT};

// Measurement
static int   meas_cx = 0, meas_cy = 0;
static float meas_conf = 0.0f;
static bool  meas_valid = false;

// Kalman state [x, y, vx, vy]
static float kf_x = 0, kf_y = 0, kf_vx = 0, kf_vy = 0;
static float kf_P[4][4];
static bool  kf_initialized = false;
static int   pred_x = 0, pred_y = 0;

// Tracking status
static bool object_tracked = false;
static int  consecutive_tracked = 0;
static int  consecutive_lost = 0;

// Shared detection snapshot for mission + web (guarded by mux)
static portMUX_TYPE det_mux = portMUX_INITIALIZER_UNLOCKED;
struct DetSnapshot {
  bool valid = false;
  int  cx = 0, cy = 0;
  int  x = 0, y = 0, w = 0, h = 0;
  int  err_x = 0, err_y = 0;
  // Kalman pixel velocity (px per frame). Published for the LEAD/feed-forward term
  // so the control loop can aim where the ball is GOING, not where it is.
  float vx_px = 0.0f, vy_px = 0.0f;
  float conf = 0.0f;
  int  confirm = 0;
  // [EXPERIMENT] Tight red bounding box = the ACTUAL detected-red-pixel extents,
  // distinct from the square search/track window (x,y,w,h) used for the overlay.
  // These are the values the distance experiment measures (real object pixels).
  int  bb_x = 0, bb_y = 0, bb_w = 0, bb_h = 0;
};
static DetSnapshot snap;

// Control types. Defined here (above the first function) so the Arduino IDE's
// auto-generated prototypes can see them — same reason DetSnapshot lives up here.
struct PID { float kp, ki, kd; float i_sum; float prev_err; bool has_prev; float i_limit; float out_limit; };
struct TrackCmd { float vx, vy, vz, yaw_rate; };

// MAVLink / autopilot
static uint8_t  target_system = 1;
static uint8_t  target_component = 1;
static bool     autopilot_seen = false;
static uint32_t autopilot_custom_mode = 0;
static uint32_t last_autopilot_heartbeat_ms = 0;

static bool guided_now = false;
static bool guided_prev = false;

static uint32_t last_esp_heartbeat_ms = 0;
static uint32_t last_scan_ms = 0;
static uint32_t guided_enter_ms = 0;
static uint32_t last_center_yaw_ms = 0;
static uint32_t last_land_cmd_ms = 0;

static int  centered_count = 0;
static bool landing_command_sent = false;
static uint32_t frame_counter = 0;
static float fps = 0.0f;

// Separate, honest performance counters (the old 'fps' counted loop iterations).
static float processing_fps    = 0.0f;   // QVGA frames actually captured + processed / s
static float streaming_fps     = 0.0f;   // reduced JPEG previews sent to browser / s
static float processing_time_ms = 0.0f;  // avg time of the tracking pipeline per QVGA frame
static volatile uint32_t stream_frame_counter = 0;  // bumped by the stream task (other thread)

// ---- Exposure experiment (raise FPS in dim light by capping exposure) ----
// Default is the known-good AUTO exposure. Switch live from the browser:
//   http://192.168.4.1/exp?v=300   -> manual exposure, aec_value=300 (auto-gain compensates)
//   http://192.168.4.1/exp?v=0     -> back to AUTO exposure
// Lower aec_value = shorter exposure = higher FPS but darker (auto-gain brightens it).
static volatile bool g_manual_exp = false;   // false = sensor auto-exposure (default)
static volatile int  g_aec_value  = 300;     // manual exposure in "lines"
static volatile bool g_exp_apply  = false;   // request to (re)apply settings in loop()

// Shared preview snapshot: the tracking loop owns the ONLY esp_camera_fb_get(), and
// copies each processed frame here. The stream task encodes from this copy instead
// of grabbing its own camera frame, so it no longer steals frames from tracking.
static uint8_t* g_preview = nullptr;                 // RGB565 320x240 snapshot (alloc once)
static volatile bool g_preview_ready = false;        // a frame has been copied at least once
static volatile int  g_stream_clients = 0;           // >0 while a browser is streaming

// ===== Exposure experiment (raise FPS in dim light) =====
// Manual exposure shortens the per-frame integration time -> higher camera FPS,
// at the cost of a darker image (auto-gain compensates). Default OFF so boot keeps
// the known-good auto-exposure baseline; change live from the browser (/exp?v=...).
// Lower aec_value = shorter exposure = more FPS but darker. Sensor calls are made
// from loop() only (the camera sensor API isn't safe to touch from the HTTP task).
static volatile bool manual_exposure = false;   // false = auto (baseline)
static volatile int  aec_value       = 300;     // exposure "lines" when manual (1..1200)
static volatile bool exposure_dirty  = true;     // apply to the sensor on next loop

// [EXPERIMENT] Baseline detection-time measurement (does not affect mission logic)
static uint32_t detection_time_ms = 0;        // time from GUIDED entry to stable detection
static bool     detection_time_valid = false; // true once stable detection confirmed
static uint32_t scan_step_count = 0;          // number of real 60-deg scan commands sent

// ===== Scanning via yaw-RATE streaming (no CONDITION_YAW) =====
// Scanning now uses the SAME SET_POSITION_TARGET_LOCAL_NED stream as tracking, so
// the two no longer fight over the yaw axis. We rotate at SCAN_YAW_SPEED_DPS,
// integrate the angle, and after each SCAN_YAW_DEG (60°) step we hold still for
// SCAN_SETTLE_MS to let the detector grab a clean frame, then rotate again.
static float    scan_angle_acc   = 0.0f;      // deg rotated in the current 60-deg step
static bool     scan_settling    = false;     // true = holding still after a step
static uint32_t scan_settle_ms0  = 0;         // millis() when the settle hold began

// ===== [EXPERIMENT-TRIAL] Browser-driven distance experiment =====
// Independent of the MAVLink mission, so it can be run on the bench (no Pixhawk
// needed). The web page presses "Start New Trial"; the ESP32 times, with millis(),
// how long until the red target is detected for EXP_STABLE_FRAMES consecutive
// PROCESSED frames. The result is frozen until the next trial is started.
// Counting consecutive PROCESSED frames must happen here in the frame task — the
// browser only polls at ~5 Hz and would miss frames if it tried to count them.
enum ExpStatus { EXP_IDLE = 0, EXP_SEARCHING = 1, EXP_DETECTED = 2, EXP_TIMEOUT = 3 };
static const int      EXP_STABLE_FRAMES = 5;     // consecutive good frames = stable detection
static const uint32_t EXP_TIMEOUT_MS    = 15000; // give up after 15 s -> record "no detection"
static volatile ExpStatus exp_status   = EXP_IDLE;
static volatile bool exp_start_request = false;  // set by /trial handler (HTTP task)
static uint32_t exp_trial_start_ms = 0;          // millis() captured when the trial started
static int      exp_stable_count   = 0;          // current run of consecutive good frames
static uint32_t exp_time_ms        = 0;          // frozen detection time (ms)
static bool     exp_time_valid     = false;      // a stable detection has been measured
static int      exp_bb_w = 0, exp_bb_h = 0;      // bbox frozen at the detection moment
static uint32_t exp_seq = 0;                      // ++ on each trial start; lets the browser
                                                  // attribute a result to the correct trial

// [EXPERIMENT] Live tight red bounding box, captured by updateCamShift() on each
// good frame and published into the snapshot. Width/height are real red-pixel
// extents (the object's size on the sensor), which is what shrinks with distance.
static int g_bb_x = 0, g_bb_y = 0, g_bb_w = 0, g_bb_h = 0;

enum MissionState {
  STATE_IDLE,
  STATE_GUIDED_DELAY,
  STATE_SCANNING,
  STATE_TRACKING          // was STATE_CENTERING / STATE_LANDING_COMMAND_SENT
};
static MissionState mission_state = STATE_IDLE;
static const char* state_name = "IDLE";

// ========================= MAVLINK SEND =========================
static void sendMavlinkMessage(const mavlink_message_t& msg) {
  uint8_t buf[MAVLINK_MAX_PACKET_LEN];
  uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
  Serial1.write(buf, len);
}

static void sendEspHeartbeat() {
  mavlink_message_t msg;
  mavlink_msg_heartbeat_pack(ESP_SYS_ID, ESP_COMP_ID, &msg,
    MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE);
  sendMavlinkMessage(msg);
}

// Relative yaw. direction: +1 clockwise, -1 counter-clockwise.
static void sendConditionYawRelative(float angle_deg, float yaw_speed_dps, float direction) {
  if (!autopilot_seen) return;
  mavlink_message_t msg;
  mavlink_msg_command_long_pack(ESP_SYS_ID, ESP_COMP_ID, &msg,
    target_system, target_component,
    MAV_CMD_CONDITION_YAW, 0,
    angle_deg,        // param1: angle
    yaw_speed_dps,    // param2: speed deg/s
    direction,        // param3: direction
    1.0f,             // param4: relative offset
    0, 0, 0);
  sendMavlinkMessage(msg);
  Serial.printf("[YAW] %.1f deg @ %.1f dps dir=%.0f\n", angle_deg, yaw_speed_dps, direction);
}

static void sendLandMode() {
  if (!autopilot_seen) return;
  mavlink_message_t msg;
  mavlink_msg_set_mode_pack(ESP_SYS_ID, ESP_COMP_ID, &msg,
    target_system, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, COPTER_MODE_LAND);
  sendMavlinkMessage(msg);

  mavlink_message_t cmd;
  mavlink_msg_command_long_pack(ESP_SYS_ID, ESP_COMP_ID, &cmd,
    target_system, target_component,
    MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0);
  sendMavlinkMessage(cmd);
  Serial.println("[LAND] Target centered & confirmed. LAND command sent.");
}

static bool isGuidedMode() {
  bool recent = (millis() - last_autopilot_heartbeat_ms) < 3000;
  return autopilot_seen && recent && (autopilot_custom_mode == COPTER_MODE_GUIDED);
}

// SET_POSITION_TARGET_LOCAL_NED, BODY frame: vx fwd(+)/back(-), vy right(+),
// vz down(+), plus yaw_rate (rad/s, +=clockwise). type_mask SET bit = IGNORE.
// We keep velocity + yaw_rate ACTIVE and ignore position, acceleration, yaw angle.
static void sendBodyVelocityYawRate(float vx, float vy, float vz, float yaw_rate) {
  if (!autopilot_seen) return;
  const uint16_t IGNORE_POS = (1 << 0) | (1 << 1) | (1 << 2);   // x,y,z
  const uint16_t IGNORE_ACC = (1 << 6) | (1 << 7) | (1 << 8);   // afx,afy,afz
  const uint16_t IGNORE_YAW = (1 << 10);                        // yaw angle (rate stays active)
  const uint16_t type_mask  = IGNORE_POS | IGNORE_ACC | IGNORE_YAW;   // = 1479

  mavlink_message_t msg;
  mavlink_msg_set_position_target_local_ned_pack(
    ESP_SYS_ID, ESP_COMP_ID, &msg,
    millis(), target_system, target_component,
    MAV_FRAME_BODY_OFFSET_NED,    // body-relative velocity; +X = nose direction
    type_mask,
    0, 0, 0,                      // x,y,z   (ignored)
    vx, vy, vz,                   // velocity setpoint (m/s, body)
    0, 0, 0,                      // ax,ay,az (ignored)
    0.0f, yaw_rate);              // yaw (ignored), yaw_rate (rad/s)
  sendMavlinkMessage(msg);
}
static inline void sendHoverHold() { sendBodyVelocityYawRate(0, 0, 0, 0); }  // brake/hover

// Reset the stepped-scan sub-state. Call whenever we (re)enter SCANNING so the
// next 60-deg step starts cleanly from zero accumulated angle and not mid-settle.
static void resetScanState() {
  scan_angle_acc  = 0.0f;
  scan_settling   = false;
  scan_settle_ms0 = 0;
}

// One scan tick. Streams a yaw-RATE setpoint (zero translational velocity) using
// the SAME message as tracking, so scanning and tracking never fight over yaw.
// Rotates SCAN_YAW_DEG, then holds still SCAN_SETTLE_MS for a clean detector
// frame, then repeats. dt is the time (s) since the previous streamed setpoint.
static void scanYawTick(float dt) {
  if (scan_settling) {
    sendBodyVelocityYawRate(0, 0, 0, 0);          // hold heading, let the detector look
    if (millis() - scan_settle_ms0 >= SCAN_SETTLE_MS) {
      scan_settling  = false;
      scan_angle_acc = 0.0f;
    }
    return;
  }
  float rate = SCAN_YAW_DIRECTION * SCAN_YAW_SPEED_DPS * DEG2RAD;   // rad/s
  sendBodyVelocityYawRate(0, 0, 0, rate);
  scan_angle_acc += SCAN_YAW_SPEED_DPS * dt;
  if (scan_angle_acc >= SCAN_YAW_DEG) {                            // finished a 60-deg step
    scan_settling   = true;
    scan_settle_ms0 = millis();
    scan_step_count++;
    Serial.printf("[MISSION] SCANNING: completed %.0f-deg step #%u (dir=%.0f), settling %lums.\n",
                  SCAN_YAW_DEG, scan_step_count, SCAN_YAW_DIRECTION, (unsigned long)SCAN_SETTLE_MS);
  }
}

// ========================= PID + CONTROL HELPERS =========================
// (struct PID / TrackCmd are defined near DetSnapshot, above the first function.)
static void pidReset(PID& p) { p.i_sum = 0; p.prev_err = 0; p.has_prev = false; }

static float pidStep(PID& p, float err, float dt) {
  if (dt <= 0.0f) dt = 0.001f;
  float out = p.kp * err;                          // P
  if (p.ki != 0.0f) {                              // I (with anti-windup clamp)
    p.i_sum += err * dt;
    float it = p.ki * p.i_sum;
    if (it >  p.i_limit) { it =  p.i_limit; p.i_sum = it / p.ki; }
    if (it < -p.i_limit) { it = -p.i_limit; p.i_sum = it / p.ki; }
    out += it;
  }
  if (p.kd != 0.0f && p.has_prev)                  // D on error
    out += p.kd * (err - p.prev_err) / dt;
  p.prev_err = err; p.has_prev = true;
  if (out >  p.out_limit) out =  p.out_limit;      // output clamp
  if (out < -p.out_limit) out = -p.out_limit;
  return out;
}

static float slew(float target, float current, float max_step) {
  float d = target - current;
  if (d >  max_step) d =  max_step;
  if (d < -max_step) d = -max_step;
  return current + d;
}

// Controller instances (aggregate init order = struct member order)
static PID pid_dist { KP_DIST, KI_DIST, KD_DIST, 0, 0, false, 0.3f, TRACK_VX_MAX_MS };
static PID pid_yaw  { KP_YAW,  KI_YAW,  KD_YAW,  0, 0, false, 0.3f, TRACK_YAWRATE_MAX };
static PID pid_alt  { KP_ALT,  KI_ALT,  KD_ALT,  0, 0, false, 0.2f, TRACK_VZ_MAX_MS };

// Live tracking telemetry (read by the web JSON; written each control tick)
static float track_vx_cmd = 0.0f, track_vz_cmd = 0.0f, track_yawrate_cmd = 0.0f;
static float track_dist_m = 0.0f;   // live distance estimate (m) from bbox area
static uint32_t last_track_cmd_ms = 0;
static uint32_t track_lost_since_ms = 0;

// Estimate distance (m) from the tight bbox area using the table calibration.
// Returns -1 if the box is empty/garbage.  distance = sqrt(K / area).
static inline float estDistanceM(int bb_w, int bb_h) {
  float area = (float)bb_w * (float)bb_h;
  if (area < 1.0f) return -1.0f;
  return sqrtf(DIST_CAL_AREA_M2 / area);
}

// Add the velocity-LEAD term to a position error and clamp the added amount, so
// we steer toward where the target is GOING. err is the current pixel error,
// vel_px is kf velocity (px/frame). Returns the predicted (lead) error.
static inline float applyLead(float err, float vel_px) {
  float lead = vel_px * TRACK_LEAD_FRAMES;
  if (lead >  (float)TRACK_LEAD_MAX_PX) lead =  (float)TRACK_LEAD_MAX_PX;
  if (lead < -(float)TRACK_LEAD_MAX_PX) lead = -(float)TRACK_LEAD_MAX_PX;
  return err + lead;
}

// Pure, testable per-tick control mapping (validated in the g++ harness).
static TrackCmd computeTrackingCmd(const DetSnapshot& d, float dt,
                                   PID& pdist, PID& pyaw, PID& palt) {
  TrackCmd c{0, 0, 0, 0};
  // Distance loop: estimate distance (m) from the TIGHT red bbox area, then PID on
  // the distance error in meters. +err = too far = move forward (+vx).
  float dist_m = estDistanceM(d.bb_w, d.bb_h);
  if (dist_m > 0.0f && dist_m < TRACK_DIST_EST_MAX_M) {
    float derr = dist_m - TRACK_DIST_SET_M;
    if (fabsf(derr) > TRACK_DIST_DEADBAND_M)
      c.vx = pidStep(pdist, derr, dt);
    else pidReset(pdist);                          // within +/-deadband of 1.5 m -> hold
  } else {
    pidReset(pdist);                               // no/absurd box -> hold (no fwd/back)
  }

  // Yaw loop: aim at the PREDICTED horizontal position (current err + velocity
  // lead) so a moving ball is anticipated, not chased. Deadband uses the same
  // predicted error so we keep correcting while the ball drifts across center.
  float ex = applyLead((float)d.err_x, d.vx_px);
  if (fabsf(ex) > (float)TRACK_ERRX_DEADBAND_PX)
    c.yaw_rate = TRACK_YAW_SIGN * pidStep(pyaw, ex, dt); // sign verified on bench
  else { pidReset(pyaw); c.yaw_rate = 0.0f; }      // inside deadband -> explicit zero yaw rate

  if (TRACK_ENABLE_ALT_CONTROL) {
    float ey = applyLead((float)d.err_y, d.vy_px);
    if (fabsf(ey) > (float)TRACK_ERRY_DEADBAND_PX)
      c.vz = TRACK_ALT_SIGN * pidStep(palt, ey, dt);  // sign verified on bench
    else pidReset(palt);
  }
  return c;
}

// ========================= COLOR CONVERSION =========================
static inline void rgb565_to_hsv(uint16_t px, uint8_t& h, uint8_t& s, uint8_t& v) {
  // ESP32 camera stores RGB565 byte-swapped relative to a native little-endian
  // uint16_t read, so swap the two bytes before unpacking R/G/B. Without this the
  // hue is scrambled and the tracker locks onto the wrong colors.
  px = (uint16_t)((px >> 8) | (px << 8));
  uint8_t r5 = (px >> 11) & 0x1F;
  uint8_t g6 = (px >> 5)  & 0x3F;
  uint8_t b5 =  px        & 0x1F;
  uint8_t r = (r5 << 3) | (r5 >> 2);
  uint8_t g = (g6 << 2) | (g6 >> 4);
  uint8_t b = (b5 << 3) | (b5 >> 2);

  uint8_t cmax = r > g ? (r > b ? r : b) : (g > b ? g : b);
  uint8_t cmin = r < g ? (r < b ? r : b) : (g < b ? g : b);
  uint8_t delta = cmax - cmin;
  v = cmax;
  s = cmax ? (uint8_t)((uint16_t)delta * 255 / cmax) : 0;
  if (delta == 0) { h = 0; return; }
  int hue;
  if (cmax == r)      hue = 30 * (int)(g - b) / (int)delta;
  else if (cmax == g) hue = 60 + 30 * (int)(b - r) / (int)delta;
  else                hue = 120 + 30 * (int)(r - g) / (int)delta;
  if (hue < 0) hue += 180;
  h = (uint8_t)hue;
}

// ========================= LEARN TARGET =========================
static void learnTargetFromROI(camera_fb_t* fb) {
  if (!fb || fb->format != PIXFORMAT_RGB565) return;

  if (ROI_X < 0) ROI_X = 0;
  if (ROI_Y < 0) ROI_Y = 0;
  if (ROI_X + ROI_WIDTH  > FRAME_W) ROI_WIDTH  = FRAME_W - ROI_X;
  if (ROI_Y + ROI_HEIGHT > FRAME_H) ROI_HEIGHT = FRAME_H - ROI_Y;

  uint32_t hist[HIST_BINS] = {0};
  const uint16_t* px = (const uint16_t*)fb->buf;
  uint32_t kept = 0;
  for (int y = ROI_Y; y < ROI_Y + ROI_HEIGHT; ++y) {
    for (int x = ROI_X; x < ROI_X + ROI_WIDTH; ++x) {
      uint16_t p = px[y * FRAME_W + x];
      uint8_t h, s, v;
      rgb565_to_hsv(p, h, s, v);
      if (s < SAT_MIN || v < VAL_MIN || v > VAL_MAX) continue;
      int bin = (h * HIST_BINS) / 180;
      if (bin >= HIST_BINS) bin = HIST_BINS - 1;
      hist[bin]++;
      kept++;
    }
  }

  if (kept > 50) {
    memcpy(targetHist, hist, sizeof(targetHist));
    histReady = true;
    trackWin = { ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT };
    kf_initialized = false;
    consecutive_tracked = 0;
    consecutive_lost = 0;
    Serial.printf("[LEARN] target locked, kept=%u valid pixels\n", kept);
  } else {
    Serial.printf("[LEARN] FAILED, only %u valid pixels (aim target into the box, more light)\n", kept);
  }
}

// ===== Automatic default RED target (no button press needed) =====
// The target is a predefined red circular object, so we initialize the profile
// automatically at boot. NOTE: the ACTIVE detector (isRedPixel + circular-shape
// gate) reads the RED_* thresholds directly and does not need this histogram;
// we still fill targetHist for consistency and for the hidden /learn debug path.
// Hue is 0..179 and red wraps both ends, so weight both edges of the scale.
static void initDefaultRedHistogram() {
  for (int i = 0; i < HIST_BINS; ++i) targetHist[i] = 0;
  for (int h = 0; h < 180; ++h) {
    if (h <= RED_HUE_LO || h >= RED_HUE_HI) {     // red wraps near 0 and near 179
      int bin = (h * HIST_BINS) / 180;
      if (bin >= HIST_BINS) bin = HIST_BINS - 1;
      targetHist[bin] += 100;                     // (saturation/brightness still filtered at runtime)
    }
  }
  histReady = true;
  trackWin = { ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT };   // QVGA ROI
  kf_initialized = false;
  consecutive_tracked = 0;
  consecutive_lost = 0;
  Serial.println("[TARGET] Default red target profile initialized automatically.");
}

// ========================= RED-BALL DETECTION =========================
// A pixel is "red" when it is saturated/bright enough and its hue sits at
// either end of the 0..180 hue circle (red wraps around 0/180).
static inline bool isRedPixel(uint16_t p) {
  uint8_t h, s, v;
  rgb565_to_hsv(p, h, s, v);
  if (s < RED_SAT_MIN || v < RED_VAL_MIN || v > RED_VAL_MAX) return false;
  return (h <= RED_HUE_LO) || (h >= RED_HUE_HI);
}

// Full-frame re-acquisition: split the frame into a coarse grid and COUNT red
// pixels per cell. A real ball piles most of its red into a small region, so we
// only accept a lock when the densest 3x3 block holds enough red AND a large
// share of all red in the frame. This stops it locking onto scattered reddish
// background.
static bool reacquireSeed(const uint16_t* px, int& outCx, int& outCy) {
  const int GW = 16, GH = 12;          // grid columns / rows
  const int cw = FRAME_W / GW;         // 320/16 = 20 px (QVGA)
  const int ch = FRAME_H / GH;         // 240/12 = 20 px (QVGA)
  static uint32_t cell[GH][GW];
  memset(cell, 0, sizeof(cell));

  uint64_t total = 0;
  // QVGA full-frame scan is cheap (~75 ms worst case) and only runs while searching,
  // so scan every pixel to catch a small/distant ball.
  for (int y = 0; y < FRAME_H; ++y) {
    const uint16_t* row = px + y * FRAME_W;
    int gy = y / ch; if (gy >= GH) gy = GH - 1;
    for (int x = 0; x < FRAME_W; ++x) {
      if (!isRedPixel(row[x])) continue;
      int gx = x / cw; if (gx >= GW) gx = GW - 1;
      cell[gy][gx]++;
      total++;
    }
  }
  if (total == 0) return false;

  // densest single cell
  uint32_t best = 0; int bx = 0, by = 0;
  for (int gy = 0; gy < GH; ++gy)
    for (int gx = 0; gx < GW; ++gx)
      if (cell[gy][gx] > best) { best = cell[gy][gx]; bx = gx; by = gy; }

  // red count of the 3x3 block centered on the densest cell
  uint64_t block = 0;
  for (int gy = by - 1; gy <= by + 1; ++gy)
    for (int gx = bx - 1; gx <= bx + 1; ++gx)
      if (gx >= 0 && gx < GW && gy >= 0 && gy < GH) block += cell[gy][gx];

  float concentration = (float)block / (float)total;
  bool ok = (block >= RED_REACQ_MIN_BLOCK_PX) &&
            (concentration >= RED_REACQ_MIN_CONC);

  // Tuning aid: see the real numbers on the serial monitor.
  Serial.printf("[REACQ] redblock=%llu total=%llu conc=%.2f -> %s\n",
                (unsigned long long)block, (unsigned long long)total,
                concentration, ok ? "LOCK" : "reject");

  if (!ok) return false;
  outCx = bx * cw + cw / 2;
  outCy = by * ch + ch / 2;
  return true;
}

static void updateCamShift(camera_fb_t* fb) {
  meas_valid = false;
  meas_conf  = 0.0f;
  if (!fb || fb->format != PIXFORMAT_RGB565) return;

  const uint16_t* px = (const uint16_t*)fb->buf;
  Rect w = trackWin;

  // (1) While locked, lead the search with the Kalman prediction so a fast-moving
  //     ball stays inside the search window instead of escaping it.
  if (kf_initialized && consecutive_lost == 0) {
    w.x = constrain(pred_x - w.w / 2, 0, FRAME_W - w.w);
    w.y = constrain(pred_y - w.h / 2, 0, FRAME_H - w.h);
  }

  // (2) Not locked yet, or lost for a while -> sweep the WHOLE frame for the
  //     densest red region and seed the window there (finds the ball from scratch,
  //     no LEARN step needed).
  if (!kf_initialized || consecutive_lost >= REACQUIRE_AFTER_LOST) {
    int rcx, rcy;
    if (reacquireSeed(px, rcx, rcy)) {
      w.w = ROI_WIDTH; w.h = ROI_HEIGHT;          // nominal start size
      w.x = constrain(rcx - w.w / 2, 0, FRAME_W - w.w);
      w.y = constrain(rcy - w.h / 2, 0, FRAME_H - w.h);
    } else {
      meas_valid = false; return;                 // no solid red blob out there
    }
  }

  // (3) Mean-shift on the RED mask: recenter the window on the red centroid and
  //     size it from the red area (side ~ K * blob radius) so it hugs the ball.
  int cx = w.x + w.w / 2, cy = w.y + w.h / 2;
  for (int it = 0; it < 3; ++it) {
    int sx = max(0, w.x - SEARCH_PAD);
    int sy = max(0, w.y - SEARCH_PAD);
    int ex = min(FRAME_W, w.x + w.w + SEARCH_PAD);
    int ey = min(FRAME_H, w.y + w.h + SEARCH_PAD);
    if (ex <= sx + 2 || ey <= sy + 2) break;

    uint64_t M00 = 0, M10 = 0, M01 = 0;
    for (int y = sy; y < ey; ++y) {
      const uint16_t* row = px + y * FRAME_W;
      for (int x = sx; x < ex; ++x) {
        if (!isRedPixel(row[x])) continue;
        M00++; M10 += (uint64_t)x; M01 += (uint64_t)y;
      }
    }
    if (M00 == 0) { meas_valid = false; return; }

    cx = (int)(M10 / M00);
    cy = (int)(M01 / M00);

    float R = sqrtf((float)M00 / 3.14159265f);
    int side = (int)constrain(RED_WIN_K * R, (float)MIN_WIN, (float)MAX_WIN);
    w.w = side; w.h = side;
    w.x = constrain(cx - side / 2, 0, FRAME_W - side);
    w.y = constrain(cy - side / 2, 0, FRAME_H - side);
  }

  // (4) SHAPE gate. Inside the final (scale-adapted) window measure:
  //       - circle fill : how well the red fills the fitted circle (disk -> high)
  //       - bbox aspect : red bounding box should be ~square for a ball
  //       - border      : the ball must be self-contained (little red on the rim)
  //     This is the "color AND shape" test that rejects stripes / scattered red.
  int side = w.w;
  float R = side / 2.0f;
  int x0 = w.x, y0 = w.y;
  int x1 = min(FRAME_W, w.x + side), y1 = min(FRAME_H, w.y + side);

  uint32_t area = 0, inside = 0, border = 0, border_tot = 0;
  int minx = FRAME_W, miny = FRAME_H, maxx = -1, maxy = -1;
  const int BW = 3;                       // border ring width (px)
  for (int y = y0; y < y1; ++y) {
    const uint16_t* row = px + y * FRAME_W;
    bool yedge = (y < y0 + BW) || (y >= y1 - BW);
    for (int x = x0; x < x1; ++x) {
      bool edge = yedge || (x < x0 + BW) || (x >= x1 - BW);
      if (edge) border_tot++;
      if (!isRedPixel(row[x])) continue;
      area++;
      if (x < minx) minx = x;
      if (x > maxx) maxx = x;
      if (y < miny) miny = y;
      if (y > maxy) maxy = y;
      float dx = (float)x - cx, dy = (float)y - cy;
      if (dx * dx + dy * dy <= R * R) inside++;
      if (edge) border++;
    }
  }

  float circle_area = 3.14159265f * R * R;
  float fill_circle = (circle_area > 1.0f) ? (float)inside / circle_area : 0.0f;
  int   bbw = (maxx >= minx) ? (maxx - minx + 1) : 0;
  int   bbh = (maxy >= miny) ? (maxy - miny + 1) : 0;
  float aspect = (bbh > 0) ? (float)bbw / (float)bbh : 99.0f;
  float border_frac = (border_tot > 0) ? (float)border / (float)border_tot : 1.0f;
  // Circularity: how much of the bounding box the red actually fills.
  float bbox_fill = (bbw > 0 && bbh > 0) ? (float)area / ((float)bbw * (float)bbh) : 0.0f;

  bool circular = (area >= RED_MIN_AREA) &&
                  (fill_circle >= RED_FILL_MIN) &&
                  (aspect >= RED_ASPECT_LO && aspect <= RED_ASPECT_HI) &&
                  (bbox_fill >= RED_BBOX_FILL_MIN && bbox_fill <= RED_BBOX_FILL_MAX) &&
                  (border_frac <= RED_BORDER_MAX);

  // DEBUG: print the exact shape numbers so we can see which gate fails.
  // bf = bbox-fill (circularity). Compare against the RED_* thresholds.
  static uint32_t last_det_log = 0;
  if (area > 0 && millis() - last_det_log > 400) {
    last_det_log = millis();
    Serial.printf("[DET] area=%u fill=%.2f aspect=%.2f bf=%.2f border=%.2f side=%d -> %s\n",
                  area, fill_circle, aspect, bbox_fill, border_frac, side,
                  circular ? "DETECT" : "reject");
  }

  meas_cx = cx; meas_cy = cy;
  meas_conf = constrain(fill_circle, 0.0f, 1.0f);
  meas_valid = circular;

  if (meas_cx < 2 || meas_cx > FRAME_W - 3 ||
      meas_cy < 2 || meas_cy > FRAME_H - 3) meas_valid = false;

  if (meas_valid) {
    // [EXPERIMENT] Publish the tight red bounding box (actual red-pixel extents,
    // computed just above as minx/miny/bbw/bbh) so the web UI can report the real
    // object size in pixels. Purely additive — the detection logic is unchanged.
    if (bbw > 0 && bbh > 0) {
      g_bb_x = minx; g_bb_y = miny; g_bb_w = bbw; g_bb_h = bbh;
    }
    // Re-acquired far from the previous position? Snap the Kalman filter to the
    // new measurement instead of slowly drifting the box across the frame.
    if (kf_initialized) {
      float dx = (float)meas_cx - kf_x, dy = (float)meas_cy - kf_y;
      if (dx * dx + dy * dy > (float)(REACQUIRE_JUMP_PX * REACQUIRE_JUMP_PX))
        kf_initialized = false;
    }
    trackWin = w;
    if (!kf_initialized) {
      kf_x = meas_cx; kf_y = meas_cy; kf_vx = 0; kf_vy = 0;
      for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) kf_P[i][j] = 0;
      kf_P[0][0] = kf_P[1][1] = kf_P[2][2] = kf_P[3][3] = 100;
      kf_initialized = true;
      pred_x = meas_cx; pred_y = meas_cy;
    }
  }
}

// ========================= KALMAN =========================
static void kalmanPredict() {
  if (!kf_initialized) return;
  kf_x += kf_vx; kf_y += kf_vy;
  float p00=kf_P[0][0]+kf_P[0][2]+kf_P[2][0]+kf_P[2][2]+KF_Q_POS;
  float p01=kf_P[0][1]+kf_P[0][3]+kf_P[2][1]+kf_P[2][3];
  float p02=kf_P[0][2]+kf_P[2][2];
  float p03=kf_P[0][3]+kf_P[2][3];
  float p10=kf_P[1][0]+kf_P[1][2]+kf_P[3][0]+kf_P[3][2];
  float p11=kf_P[1][1]+kf_P[1][3]+kf_P[3][1]+kf_P[3][3]+KF_Q_POS;
  float p12=kf_P[1][2]+kf_P[3][2];
  float p13=kf_P[1][3]+kf_P[3][3];
  float p20=kf_P[2][0]+kf_P[2][2];
  float p21=kf_P[2][1]+kf_P[2][3];
  float p22=kf_P[2][2]+KF_Q_VEL;
  float p23=kf_P[2][3];
  float p30=kf_P[3][0]+kf_P[3][2];
  float p31=kf_P[3][1]+kf_P[3][3];
  float p32=kf_P[3][2];
  float p33=kf_P[3][3]+KF_Q_VEL;
  kf_P[0][0]=p00;kf_P[0][1]=p01;kf_P[0][2]=p02;kf_P[0][3]=p03;
  kf_P[1][0]=p10;kf_P[1][1]=p11;kf_P[1][2]=p12;kf_P[1][3]=p13;
  kf_P[2][0]=p20;kf_P[2][1]=p21;kf_P[2][2]=p22;kf_P[2][3]=p23;
  kf_P[3][0]=p30;kf_P[3][1]=p31;kf_P[3][2]=p32;kf_P[3][3]=p33;
  pred_x = (int)(kf_x + kf_vx);
  pred_y = (int)(kf_y + kf_vy);
}

static void kalmanUpdate(float zx, float zy) {
  if (!kf_initialized) return;
  float yx = zx - kf_x, yy = zy - kf_y;
  float s00=kf_P[0][0]+KF_R, s01=kf_P[0][1];
  float s10=kf_P[1][0], s11=kf_P[1][1]+KF_R;
  float det = s00*s11 - s01*s10;
  if (fabsf(det) < 1e-6f) return;
  float i00= s11/det, i01=-s01/det, i10=-s10/det, i11= s00/det;
  float K[4][2];
  for (int i=0;i<4;i++){
    K[i][0]=kf_P[i][0]*i00+kf_P[i][1]*i10;
    K[i][1]=kf_P[i][0]*i01+kf_P[i][1]*i11;
  }
  kf_x += K[0][0]*yx+K[0][1]*yy;
  kf_y += K[1][0]*yx+K[1][1]*yy;
  kf_vx+= K[2][0]*yx+K[2][1]*yy;
  kf_vy+= K[3][0]*yx+K[3][1]*yy;
  float nP[4][4];
  for (int i=0;i<4;i++) for(int j=0;j<4;j++)
    nP[i][j]=kf_P[i][j]-K[i][0]*kf_P[0][j]-K[i][1]*kf_P[1][j];
  memcpy(kf_P,nP,sizeof(kf_P));
}

// ========================= TRACK STATUS + SNAPSHOT =========================
static void updateTrackingStatus() {
  // Hysteresis latch: it takes DETECTION_CONFIRM_FRAMES good frames to turn the
  // detection ON, and LOST_CONFIRM_FRAMES consecutive bad frames to turn it OFF.
  // In between, a single off-frame (stray red streak/blob) no longer resets it,
  // which stops the "flicker" where conf kept jumping back to 0.
  if (meas_valid) {
    consecutive_tracked++;
    consecutive_lost = 0;
    if (consecutive_tracked >= DETECTION_CONFIRM_FRAMES) object_tracked = true;
  } else {
    consecutive_lost++;
    if (consecutive_lost >= LOST_CONFIRM_FRAMES) {
      object_tracked = false;
      consecutive_tracked = 0;
    }
  }

  DetSnapshot s;
  s.valid   = object_tracked;
  s.cx      = (int)kf_x;
  s.cy      = (int)kf_y;
  s.x       = trackWin.x;
  s.y       = trackWin.y;
  s.w       = trackWin.w;
  s.h       = trackWin.h;
  s.err_x   = (int)kf_x - FRAME_CX;
  s.err_y   = (int)kf_y - FRAME_CY;
  s.vx_px   = kf_vx;        // px/frame, for the tracking LEAD term
  s.vy_px   = kf_vy;
  s.conf    = meas_conf;
  s.confirm = consecutive_tracked;
  // [EXPERIMENT] tight red bbox (real detected-pixel extents)
  s.bb_x = g_bb_x; s.bb_y = g_bb_y; s.bb_w = g_bb_w; s.bb_h = g_bb_h;

  portENTER_CRITICAL(&det_mux);
  snap = s;
  portEXIT_CRITICAL(&det_mux);
}

static DetSnapshot getSnap() {
  DetSnapshot s;
  portENTER_CRITICAL(&det_mux);
  s = snap;
  portEXIT_CRITICAL(&det_mux);
  return s;
}

// [EXPERIMENT] Wipe ALL tracker memory so the next frame starts with zero
// knowledge of the previous frame: clears the Kalman state + covariance, the
// prediction, the detection latch/counters, the live bbox, and recenters the
// track window on the default ROI. After this, updateCamShift() is forced to
// re-find the target with a full-frame sweep (reacquireSeed) from scratch.
static void resetTrackerMemory() {
  // Kalman filter: state, velocity, covariance, prediction.
  kf_initialized = false;
  kf_x = 0; kf_y = 0; kf_vx = 0; kf_vy = 0;
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) kf_P[i][j] = 0;
  pred_x = 0; pred_y = 0;

  // Detection latch + confirm/lost counters.
  object_tracked      = false;
  consecutive_tracked = 0;
  consecutive_lost    = 0;

  // Last raw measurement.
  meas_valid = false; meas_conf = 0.0f; meas_cx = 0; meas_cy = 0;

  // Track window back to the centered default ROI (no leftover position/size).
  trackWin = { ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT };

  // Live tight bbox (so the web readout shows nothing until a fresh detection).
  g_bb_x = 0; g_bb_y = 0; g_bb_w = 0; g_bb_h = 0;
}

// ========================= [EXPERIMENT-TRIAL] =========================
// Called once per PROCESSED frame from loop(), so "consecutive frames" means
// consecutive processed camera frames (not browser polls). Uses the raw per-frame
// detection result (meas_valid) so a single dropped frame resets the run to zero,
// exactly as required: a stable detection needs EXP_STABLE_FRAMES (5) in a row.
static void updateExperimentTrial() {
  // Service a pending "Start New Trial" request (set by the /trial HTTP handler).
  // Doing the reset here keeps the millis() start and the counter reset atomic
  // with frame processing.
  if (exp_start_request) {
    exp_start_request  = false;
    exp_trial_start_ms = millis();
    exp_stable_count   = 0;
    exp_time_ms        = 0;
    exp_bb_w = 0; exp_bb_h = 0;
    exp_time_valid     = false;   // clear result BEFORE bumping the sequence number

    // [EXPERIMENT] Forget EVERYTHING about the previous object so each trial is a
    // truly clean measurement: this wipes the Kalman state + covariance + the
    // prediction, the detection latch/counters, the last measurement, the track
    // window, and the live bbox. updateCamShift() is then forced to re-acquire the
    // target with a full-frame sweep next frame — it has no info on the prior frame.
    // NOTE: this also momentarily drops the mission's detection latch, which is the
    // intended "clean slate" for a bench distance experiment.
    resetTrackerMemory();

    exp_status         = EXP_SEARCHING;
    exp_seq++;                    // ++ last: a browser poll that sees the new seq
                                  // will already see exp_time_valid == false.
  }

  if (exp_status == EXP_SEARCHING) {
    if (meas_valid) {
      exp_stable_count++;
      if (exp_stable_count >= EXP_STABLE_FRAMES) {
        // Stable detection achieved -> stop the timer and freeze the result.
        exp_time_ms    = millis() - exp_trial_start_ms;
        exp_time_valid = true;
        exp_bb_w = g_bb_w; exp_bb_h = g_bb_h;   // bbox at the detection moment
        exp_status = EXP_DETECTED;
      }
    } else {
      // Target disappeared before reaching the threshold -> reset the run.
      exp_stable_count = 0;
    }

    // Timeout: no stable detection within EXP_TIMEOUT_MS -> record "no detection".
    // Checked only if a detection did not just complete this frame.
    if (exp_status == EXP_SEARCHING &&
        (millis() - exp_trial_start_ms) >= EXP_TIMEOUT_MS) {
      exp_time_ms    = millis() - exp_trial_start_ms;  // ~15000 ms, informational
      exp_time_valid = false;                          // no valid detection
      exp_bb_w = 0; exp_bb_h = 0;
      exp_stable_count = 0;
      exp_status = EXP_TIMEOUT;
    }
  }
  // EXP_DETECTED / EXP_TIMEOUT / EXP_IDLE: nothing to time. The live bounding box
  // keeps updating through the snapshot regardless, and we never auto-restart —
  // only a fresh "Start New Trial" request begins a new measurement.
}

// ========================= MAVLINK RECEIVE =========================
static void readMavlink() {
  mavlink_message_t msg;
  mavlink_status_t status;
  while (Serial1.available()) {
    uint8_t c = Serial1.read();
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      switch (msg.msgid) {
        case MAVLINK_MSG_ID_HEARTBEAT: {
          mavlink_heartbeat_t hb;
          mavlink_msg_heartbeat_decode(&msg, &hb);
          if (msg.sysid == ESP_SYS_ID) break;
          if (hb.type == MAV_TYPE_GCS) break;
          target_system = msg.sysid;
          target_component = msg.compid;
          autopilot_custom_mode = hb.custom_mode;
          autopilot_seen = true;
          last_autopilot_heartbeat_ms = millis();
          break;
        }
        case MAVLINK_MSG_ID_COMMAND_ACK: {
          mavlink_command_ack_t ack;
          mavlink_msg_command_ack_decode(&msg, &ack);
          Serial.printf("[ACK] cmd=%u result=%u\n", ack.command, ack.result);
          break;
        }
        case MAVLINK_MSG_ID_STATUSTEXT: {
          mavlink_statustext_t st;
          mavlink_msg_statustext_decode(&msg, &st);
          char t[51]; memcpy(t, st.text, 50); t[50] = '\0';
          Serial.printf("[STATUSTEXT] %s\n", t);
          break;
        }
      }
    }
  }
}

// ========================= MISSION STATE MACHINE =========================
static void resetMissionForNewGuidedEntry() {
  mission_state = STATE_GUIDED_DELAY;
  state_name = "GUIDED_DELAY";
  guided_enter_ms = millis();
  last_scan_ms = 0;
  last_center_yaw_ms = 0;
  landing_command_sent = false;
  last_land_cmd_ms = 0;
  centered_count = 0;
  // [EXPERIMENT] Reset detection-time measurement for this new GUIDED mission
  detection_time_ms = 0;
  detection_time_valid = false;
  scan_step_count = 0;
  resetScanState();
  pidReset(pid_dist); pidReset(pid_yaw); pidReset(pid_alt);
  last_track_cmd_ms = 0;
  track_lost_since_ms = 0;
  track_vx_cmd = track_vz_cmd = track_yawrate_cmd = 0.0f;
  Serial.println("[MISSION] New GUIDED entry. Waiting 5 s...");
}

static void setMissionIdle() {
  mission_state = STATE_IDLE;
  state_name = "IDLE";
  last_scan_ms = 0;
  landing_command_sent = false;
  centered_count = 0;
}

static void updateMission() {
  uint32_t now = millis();
  guided_now = isGuidedMode();

  if (guided_now && !guided_prev) resetMissionForNewGuidedEntry();

  if (!guided_now) {
    if (guided_prev) {
      Serial.println("[MISSION] Exited GUIDED. Reset.");
      sendHoverHold();              // don't leave a stale velocity target latched
    }
    guided_prev = guided_now;
    setMissionIdle();
    return;
  }

  DetSnapshot d = getSnap();

  // GUIDED_DELAY -> SCANNING
  if (mission_state == STATE_GUIDED_DELAY) {
    if (now - guided_enter_ms >= GUIDED_START_DELAY_MS) {
      mission_state = STATE_SCANNING;
      state_name = "SCANNING";
      last_scan_ms = 0;
      resetScanState();                  // start the first 60-deg step from zero
      Serial.println("[MISSION] Delay done. Entering SCANNING state.");
    }
  }

  // SCANNING: rotate in 60-deg steps via the SAME yaw-rate setpoint stream used
  // for tracking (no CONDITION_YAW -> nothing to cancel, no two-mechanism fight).
  if (mission_state == STATE_SCANNING) {
    if (d.valid) {
      // ---- Target acquired: just switch the stream over to tracking. ----
      Serial.println("[MISSION] Target detected during SCAN.");
      mission_state = STATE_TRACKING;
      state_name = "TRACKING";
      pidReset(pid_dist); pidReset(pid_yaw); pidReset(pid_alt);
      last_track_cmd_ms = 0; track_lost_since_ms = 0;
      // [EXPERIMENT] Stable detection confirmed (SCANNING -> TRACKING). Stop timer.
      if (!detection_time_valid) {
        detection_time_ms = now - guided_enter_ms;
        detection_time_valid = true;
      }
      Serial.printf("[EXPERIMENT] Stable target detected after %.2f s and %u scan steps.\n",
                    detection_time_ms / 1000.0f, scan_step_count);
      Serial.println("[MISSION] Entering TRACKING state.");
    } else if (last_scan_ms == 0 || now - last_scan_ms >= TRACK_CMD_INTERVAL_MS) {
      // Stream the scan setpoint at the same 10 Hz cadence as tracking.
      float dt = (last_scan_ms == 0) ? (TRACK_CMD_INTERVAL_MS / 1000.0f)
                                     : (now - last_scan_ms) / 1000.0f;
      last_scan_ms = now;
      scanYawTick(dt);
    }
  }

  // TRACKING: continuously center (yaw) + hold range (vx) [+ optional vz]
  if (mission_state == STATE_TRACKING) {
    if (last_track_cmd_ms == 0 || now - last_track_cmd_ms >= TRACK_CMD_INTERVAL_MS) {
      float dt = (last_track_cmd_ms == 0) ? (TRACK_CMD_INTERVAL_MS / 1000.0f)
                                          : (now - last_track_cmd_ms) / 1000.0f;
      last_track_cmd_ms = now;

      if (!d.valid) {
        // Lost: brake to hover immediately; if it stays lost, go re-scan.
        track_vx_cmd = track_vz_cmd = track_yawrate_cmd = 0.0f;
        sendHoverHold();
        if (track_lost_since_ms == 0) {
          track_lost_since_ms = now;
          Serial.println("[MISSION] Target temporarily lost. Holding (hover), trying to reacquire.");
        }
        if (now - track_lost_since_ms >= TRACK_LOST_RESCAN_MS) {
          mission_state = STATE_SCANNING;
          state_name = "SCANNING";
          last_scan_ms = now;
          resetScanState();              // restart the stepped scan from zero
          pidReset(pid_dist); pidReset(pid_yaw); pidReset(pid_alt);
          Serial.printf("[MISSION] Target lost > %lu ms. Restarting 60-deg SCAN.\n",
                        (unsigned long)TRACK_LOST_RESCAN_MS);
        }
      } else {
        track_lost_since_ms = 0;
        TrackCmd c = computeTrackingCmd(d, dt, pid_dist, pid_yaw, pid_alt);
        track_dist_m = estDistanceM(d.bb_w, d.bb_h);

        // Slew-limit the translational axes for smoothness (yaw rate is fine raw).
        float vx = slew(c.vx, track_vx_cmd, TRACK_VX_SLEW_MS);
        float vz = slew(c.vz, track_vz_cmd, TRACK_VZ_SLEW_MS);
        track_vx_cmd = vx; track_vz_cmd = vz; track_yawrate_cmd = c.yaw_rate;

        sendBodyVelocityYawRate(vx, 0.0f, vz, c.yaw_rate);

        // Throttled tracking debug (~4 Hz) so the Serial Monitor stays readable.
        static uint32_t last_trk_log = 0;
        if (now - last_trk_log >= 250) {
          last_trk_log = now;
          Serial.printf("[TRACK] err_x=%d (lead=%.0f vx_px=%.1f) err_y=%d yaw_rate=%.3f vx=%.2f vz=%.2f dist=%.2fm\n",
                        d.err_x, applyLead((float)d.err_x, d.vx_px), d.vx_px,
                        d.err_y, c.yaw_rate, vx, vz, track_dist_m);
        }
      }
    }
  }

  guided_prev = guided_now;
}

// ========================= CAMERA =========================
// Apply the current exposure mode to the sensor. Called from setup() and from
// loop() whenever the value changes (NOT from the HTTP task).
static void applyExposure() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  if (manual_exposure) {
    s->set_exposure_ctrl(s, 0);              // manual exposure
    s->set_aec_value(s, aec_value);          // shorter -> higher FPS, darker
    s->set_gain_ctrl(s, 1);                  // AUTO gain compensates brightness
    s->set_gainceiling(s, GAINCEILING_16X);  // allow more gain so it doesn't go too dark
  } else {
    s->set_exposure_ctrl(s, 1);              // auto exposure (baseline behavior)
    s->set_gain_ctrl(s, 1);
  }
  Serial.printf("[EXP] manual=%d aec_value=%d\n", manual_exposure ? 1 : 0, aec_value);
}

static bool setupCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM; c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM; c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM; c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM; c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM; c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM; c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;       // QVGA 320x240 processing (fast: ~30 FPS)
  c.jpeg_quality = 12;
  c.fb_count = psramFound() ? 3 : 1;   // 3 buffers: stream + tracker don't collide
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;

  if (esp_camera_init(&c) != ESP_OK) {
    Serial.println("[CAM] init failed");
    return false;
  }
  sensor_t* s = esp_camera_sensor_get();
  if (s) {
    s->set_vflip(s, 1);          // camera mounted upside-down (your setup)
    s->set_hmirror(s, 1);        // mirror horizontally (image was flipped)
    s->set_brightness(s, 0);
    s->set_saturation(s, 1);
    s->set_contrast(s, 1);
    s->set_whitebal(s, 1);
    s->set_awb_gain(s, 1);
    s->set_exposure_ctrl(s, 1);
  }
  applyExposure();                 // set initial exposure mode (auto baseline)
  exposure_dirty = false;
  Serial.printf("[CAM] OK, PSRAM=%s\n", psramFound() ? "YES" : "NO");
  return true;
}

// Apply the current exposure mode to the sensor. Called from loop() (owns the
// camera) when a /exp request changes it, so SCCB writes don't race the HTTP task.
static void applyExposureSettings() {
  sensor_t* s = esp_camera_sensor_get();
  if (!s) return;
  if (g_manual_exp) {
    s->set_exposure_ctrl(s, 0);              // manual exposure (fixed integration time)
    s->set_aec_value(s, g_aec_value);        // shorter -> faster frames, darker
    s->set_gain_ctrl(s, 1);                  // AUTO gain compensates the brightness
    s->set_gainceiling(s, GAINCEILING_16X);  // headroom so auto-gain can brighten dim scenes
    Serial.printf("[EXP] MANUAL exposure ON, aec_value=%d, auto-gain\n", g_aec_value);
  } else {
    s->set_exposure_ctrl(s, 1);              // AUTO exposure (default, known-good)
    s->set_gain_ctrl(s, 1);
    Serial.println("[EXP] AUTO exposure");
  }
}

// ========================= WEB =========================
static String jsonTracking() {
  DetSnapshot d = getSnap();
  // [EXPERIMENT] Live elapsed time in GUIDED; 0 when not in GUIDED.
  float elapsed_guided_s = guided_now ? (millis() - guided_enter_ms) / 1000.0f : 0.0f;
  String s = "{";
  s += "\"state\":\"" + String(state_name) + "\",";
  s += "\"hist_ready\":" + String(histReady ? "true" : "false") + ",";
  s += "\"guided\":" + String(guided_now ? "true" : "false") + ",";
  s += "\"autopilot_seen\":" + String(autopilot_seen ? "true" : "false") + ",";
  s += "\"custom_mode\":" + String(autopilot_custom_mode) + ",";
  s += "\"detected\":" + String(d.valid ? "true" : "false") + ",";
  s += "\"x\":" + String(d.x) + ",\"y\":" + String(d.y) + ",";
  s += "\"w\":" + String(d.w) + ",\"h\":" + String(d.h) + ",";
  s += "\"cx\":" + String(d.cx) + ",\"cy\":" + String(d.cy) + ",";
  s += "\"err_x\":" + String(d.err_x) + ",\"err_y\":" + String(d.err_y) + ",";
  s += "\"conf\":" + String(d.conf, 2) + ",";
  s += "\"confirm\":" + String(d.confirm) + ",";
  s += "\"centered\":" + String(centered_count) + ",";
  s += "\"landing_sent\":" + String(landing_command_sent ? "true" : "false") + ",";
  s += "\"roi_x\":" + String(ROI_X) + ",\"roi_y\":" + String(ROI_Y) + ",";
  s += "\"roi_w\":" + String(ROI_WIDTH) + ",\"roi_h\":" + String(ROI_HEIGHT) + ",";
  s += "\"fps\":" + String(fps, 1) + ",\"frame\":" + String(frame_counter);
  // Honest, separated performance metrics
  s += ",\"processing_fps\":" + String(processing_fps, 1);
  s += ",\"streaming_fps\":" + String(streaming_fps, 1);
  s += ",\"processing_time_ms\":" + String(processing_time_ms, 1);
  s += ",\"manual_exp\":" + String(g_manual_exp ? "true" : "false");
  s += ",\"aec_value\":" + String(g_aec_value);
  // [EXPERIMENT] detection-time telemetry for the baseline experiment
  s += ",\"detection_time_valid\":" + String(detection_time_valid ? "true" : "false");
  s += ",\"detection_time_s\":" + String(detection_time_ms / 1000.0f, 2);
  s += ",\"elapsed_guided_time_s\":" + String(elapsed_guided_s, 2);
  s += ",\"scan_steps\":" + String(scan_step_count);
  // Kalman PREDICTION (where the filter expects the target next). Shown as a
  // dashed orange box in the browser. Box size reuses the current track window.
  s += ",\"pred_valid\":" + String(kf_initialized ? "true" : "false");
  s += ",\"pred_x\":" + String(pred_x) + ",\"pred_y\":" + String(pred_y);
  // [EXPERIMENT-TRIAL] live tight red bounding box (real detected-pixel extents)
  s += ",\"bb_x\":" + String(d.bb_x) + ",\"bb_y\":" + String(d.bb_y);
  s += ",\"bb_w\":" + String(d.bb_w) + ",\"bb_h\":" + String(d.bb_h);
  // [EXPERIMENT-TRIAL] browser-driven trial state
  s += ",\"exp_status\":" + String((int)exp_status);           // 0 idle / 1 searching / 2 detected
  s += ",\"exp_stable\":" + String(exp_stable_count);          // consecutive good frames so far
  s += ",\"exp_target\":" + String(EXP_STABLE_FRAMES);         // frames needed (5)
  s += ",\"exp_time_valid\":" + String(exp_time_valid ? "true" : "false");
  s += ",\"exp_time_s\":" + String(exp_time_ms / 1000.0f, 3);  // frozen detection time (s)
  s += ",\"exp_bb_w\":" + String(exp_bb_w) + ",\"exp_bb_h\":" + String(exp_bb_h);
  s += ",\"exp_seq\":" + String(exp_seq);                      // trial id for the browser
  s += ",\"exp_timeout_s\":" + String(EXP_TIMEOUT_MS / 1000);  // trial give-up time (s)
  // Dynamic-tracking control outputs
  s += ",\"track_vx\":" + String(track_vx_cmd, 3);
  s += ",\"track_vz\":" + String(track_vz_cmd, 3);
  s += ",\"track_yawrate\":" + String(track_yawrate_cmd, 3);
  s += ",\"track_dist_m\":" + String(track_dist_m, 2);
  s += "}";
  return s;
}

static esp_err_t indexHandler(httpd_req_t* req) {
  static const char html[] PROGMEM = R"rawliteral(
<!doctype html><html><head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>XIAO Red Tracker</title>
<style>
 body{font-family:Arial;margin:0;background:#111;color:#eee;text-align:center}
 h2{margin:12px 0 6px 0;font-size:20px}
 #wrap{position:relative;display:inline-block;max-width:100%;}
 #stream{width:640px;max-width:100%;height:auto;border:2px solid #555;display:block;}
 #overlay{position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none;}
 .panel{max-width:640px;margin:10px auto;padding:10px;background:#222;border-radius:10px;text-align:left;font-size:14px;line-height:1.6}
 #hud{max-width:640px;margin:10px auto;padding:10px;background:#222;border-radius:10px;text-align:left;font-size:14px;line-height:1.6}
 .ok{color:#5cff7a}.bad{color:#ff6262}.warn{color:#ffd166}
 .big{font-size:18px;font-weight:bold}
 button{font-size:15px;padding:8px 14px;margin:4px;border:0;border-radius:8px;cursor:pointer}
 #startBtn{background:#2e7d32;color:#fff}
 #clearBtn{background:#8a2be2;color:#fff}
 input[type=number]{font-size:15px;padding:6px;width:90px;border-radius:6px;border:1px solid #555;background:#111;color:#eee}
 label{font-size:14px}
 table{border-collapse:collapse;width:100%;margin-top:8px;font-size:13px}
 th,td{border:1px solid #444;padding:4px 6px;text-align:center}
 th{background:#333}
 .si{color:#ffd166}.ss{color:#66b2ff}.sd{color:#5cff7a}
</style></head><body>
<h2>ESP32-S3 Red Target Tracker (QVGA 320x240)</h2>
<div id="wrap">
  <img id="stream" src="http://192.168.4.1:81/stream">
  <canvas id="overlay"></canvas>
</div>

<!-- [EXPERIMENT] Distance / detection-time trial panel -->
<div class="panel">
  <div>
    <label>Distance [m]:
      <input type="number" id="distance" step="0.1" min="0" placeholder="e.g. 5">
    </label>
    <button id="startBtn">Start New Trial</button>
  </div>
  <div style="margin-top:8px">
    <b>Experiment status:</b>
    <span id="expStatus" class="big si">Idle</span>
  </div>
  <div><b>Stable detection result:</b>
    <span id="expTime" class="big">Detection time: --</span>
  </div>
  <div><b>Stability:</b>
    <span id="expStable">Consecutive detected frames: 0 / 5</span>
  </div>
  <hr style="border-color:#333">
  <div><b>Bounding-box (detected red pixels):</b></div>
  <div>Width: <span id="bbW">--</span> px &nbsp; Height: <span id="bbH">--</span> px</div>
  <div>Area: <span id="bbA">--</span> px&sup2;</div>
  <div>Center: (<span id="bbCX">--</span>, <span id="bbCY">--</span>) px</div>
  <div id="trialDist" style="margin-top:6px"></div>
</div>

<div id="hud">Loading...</div>

<!-- [EXPERIMENT] Completed-trial results (browser memory only) -->
<div class="panel">
  <div><b>Trial results (this session)</b>
    <button id="clearBtn" style="float:right">Clear Results</button>
  </div>
  <table id="results">
    <thead><tr>
      <th>#</th><th>Distance [m]</th><th>Time [s]</th>
      <th>BBox W [px]</th><th>BBox H [px]</th><th>BBox Area [px&sup2;]</th>
    </tr></thead>
    <tbody></tbody>
  </table>
</div>

<script>
const img=document.getElementById('stream');
const canvas=document.getElementById('overlay');
const ctx=canvas.getContext('2d');
const hud=document.getElementById('hud');
const nativeW=320, nativeH=240;
let last={};

// [EXPERIMENT] trial bookkeeping (browser-side only; not persisted across restart)
let trialArmed=false;     // true after Start pressed, until a result is recorded
let armSeq=0;             // exp_seq observed at arm time; result must have a higher seq
let trialDistance='';     // distance entered for the current armed trial
let trialCount=0;         // completed trials this session

const elStatus=document.getElementById('expStatus');
const elTime=document.getElementById('expTime');
const elStable=document.getElementById('expStable');
const elBbW=document.getElementById('bbW');
const elBbH=document.getElementById('bbH');
const elBbA=document.getElementById('bbA');
const elBbCX=document.getElementById('bbCX');
const elBbCY=document.getElementById('bbCY');
const elTrialDist=document.getElementById('trialDist');
const tbody=document.querySelector('#results tbody');

document.getElementById('startBtn').onclick=async()=>{
  trialDistance=document.getElementById('distance').value||'';
  armSeq=(last.exp_seq|0);         // attribute the next NEW-seq result to this trial
  trialArmed=true;
  elTrialDist.innerHTML='Trial distance: <b>'+(trialDistance===''?'(not set)':trialDistance+' m')+'</b>';
  try{await fetch('/trial?start=1',{cache:'no-store'});}catch(e){}
};

document.getElementById('clearBtn').onclick=()=>{ tbody.innerHTML=''; trialCount=0; };

function addRow(dist,detected,timeS,w,h){
  trialCount++;
  const tr=document.createElement('tr');
  let timeCell,wCell,hCell,aCell;
  if(detected){
    timeCell=Number(timeS).toFixed(3); wCell=w; hCell=h; aCell=(w*h);
  }else{
    timeCell='No detection'; wCell='-'; hCell='-'; aCell='-';
    tr.style.color='#ff9b9b';
  }
  tr.innerHTML='<td>'+trialCount+'</td>'+
    '<td>'+(dist===''?'-':dist)+'</td>'+
    '<td>'+timeCell+'</td>'+
    '<td>'+wCell+'</td>'+'<td>'+hCell+'</td>'+'<td>'+aCell+'</td>';
  tbody.appendChild(tr);
}

function resizeCanvas(){canvas.width=img.clientWidth;canvas.height=img.clientHeight;}
window.addEventListener('resize',resizeCanvas);
img.onload=resizeCanvas;
setInterval(resizeCanvas,1000);

function draw(d){
  resizeCanvas();
  ctx.clearRect(0,0,canvas.width,canvas.height);
  const sx=canvas.width/nativeW, sy=canvas.height/nativeH;

  // center crosshair
  ctx.lineWidth=2;ctx.strokeStyle='rgba(255,255,255,0.5)';
  ctx.beginPath();ctx.moveTo(canvas.width/2,0);ctx.lineTo(canvas.width/2,canvas.height);
  ctx.moveTo(0,canvas.height/2);ctx.lineTo(canvas.width,canvas.height/2);ctx.stroke();

  // green track-window box + center marker (unchanged overlay)
  if(d.detected){
    ctx.lineWidth=4;ctx.strokeStyle='#00ff66';
    ctx.strokeRect(d.x*sx,d.y*sy,d.w*sx,d.h*sy);
    ctx.fillStyle='#00ff66';
    ctx.beginPath();ctx.arc(d.cx*sx,d.cy*sy,5,0,Math.PI*2);ctx.fill();
    ctx.font='18px Arial';
    ctx.fillText('TARGET',d.x*sx,Math.max(20,d.y*sy-8));
  }

  // Kalman PREDICTION: dashed orange box + a connector line from the tracked
  // center to the predicted center + a dot. Drawn whenever the filter is running
  // (even while 'detected' is false during occlusion), and with a minimum box
  // size so it stays visible when the ball is nearly still (otherwise it hides
  // under the thicker green TARGET box).
  if(d.pred_valid){
    const px=d.pred_x*sx, py=d.pred_y*sy;
    const pw=Math.max(24,(d.w||0)*sx), ph=Math.max(24,(d.h||0)*sy);
    ctx.lineWidth=2;ctx.strokeStyle='#ff9500';ctx.setLineDash([]);
    ctx.beginPath();ctx.moveTo(d.cx*sx,d.cy*sy);ctx.lineTo(px,py);ctx.stroke(); // connector
    ctx.setLineDash([7,5]);
    ctx.strokeRect(px-pw/2, py-ph/2, pw, ph);                                   // predicted box
    ctx.setLineDash([]);
    ctx.fillStyle='#ff9500';
    ctx.beginPath();ctx.arc(px,py,5,0,Math.PI*2);ctx.fill();                    // predicted center
    ctx.font='14px Arial';
    ctx.fillText('PREDICT', px-pw/2, Math.max(14, py-ph/2-4));
  }

  // ---- existing telemetry HUD (preserved) ----
  const detC=d.detected?'ok':'bad';
  const gC=d.guided?'ok':'warn';
  const winArea=(d.w*d.h);
  const detTime=d.detection_time_valid
      ? ('DETECTED IN '+Number(d.detection_time_s).toFixed(2)+' s')
      : (Number(d.elapsed_guided_time_s).toFixed(2)+' s (running)');
  hud.innerHTML=`
   <b>GUIDED:</b> <span class="${gC}">${d.guided}</span> | <b>Mode:</b> ${d.custom_mode}<br>
   <b>Target detected:</b> <span class="${detC}">${d.detected}</span> | <b>Confirm:</b> ${d.confirm}<br>
   <b>Processing FPS:</b> ${d.processing_fps} | <b>Streaming FPS:</b> ${d.streaming_fps}<br>
   <b>Processing time/frame:</b> ${d.processing_time_ms} ms<br>
   <b>Track window:</b> w=${d.w} h=${d.h} | <b>Win area:</b> ${winArea} px<br>
   <b>Mission detection time:</b> ${detTime} | <b>Scan steps:</b> ${d.scan_steps}
  `;

  // ---- [EXPERIMENT] trial panel ----
  const st=d.exp_status|0;
  const toS=(d.exp_timeout_s|0)||15;
  if(st===2){elStatus.textContent='Target detected';elStatus.className='big sd';}
  else if(st===1){elStatus.textContent='Searching for target...';elStatus.className='big ss';}
  else if(st===3){elStatus.textContent='No detection (timeout '+toS+' s)';elStatus.className='big bad';}
  else{elStatus.textContent='Idle';elStatus.className='big si';}

  if(st===3){
    elTime.textContent='Detection time: no detection';
  }else{
    elTime.textContent = d.exp_time_valid
      ? ('Detection time: '+Number(d.exp_time_s).toFixed(3)+' seconds')
      : 'Detection time: --';
  }

  elStable.textContent='Consecutive detected frames: '+(d.exp_stable|0)+' / '+(d.exp_target|0);

  // live tight bounding box (updates continuously while the target is visible)
  const bw=d.bb_w|0, bh=d.bb_h|0;
  if(bw>0 && bh>0){
    elBbW.textContent=bw; elBbH.textContent=bh;
    elBbA.textContent=(bw*bh);
    elBbCX.textContent=((d.bb_x|0)+Math.round(bw/2));
    elBbCY.textContent=((d.bb_y|0)+Math.round(bh/2));
  }else{
    elBbW.textContent='--'; elBbH.textContent='--'; elBbA.textContent='--';
    elBbCX.textContent='--'; elBbCY.textContent='--';
  }

  // record a completed trial exactly once: a fresh trial (seq advanced past arm
  // time) that has reached a terminal state — a frozen valid detection (st=2)
  // OR a 15 s timeout with no detection (st=3).
  if(trialArmed && (d.exp_seq|0)>armSeq){
    if(st===2 && d.exp_time_valid){
      addRow(trialDistance, true, d.exp_time_s, d.exp_bb_w|0, d.exp_bb_h|0);
      trialArmed=false;
    }else if(st===3){
      addRow(trialDistance, false);
      trialArmed=false;
    }
  }
}
async function poll(){
  try{const r=await fetch('/tracking_data',{cache:'no-store'});last=await r.json();draw(last);}
  catch(e){hud.innerHTML='<span class="bad">Telemetry error</span>';}
}
setInterval(poll,200);poll();
</script></body></html>
)rawliteral";
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t jsonHandler(httpd_req_t* req) {
  String s = jsonTracking();
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, s.c_str(), s.length());
}

// NOTE: /learn and /reset are kept as HIDDEN debug endpoints (no browser buttons).
// The red target is initialized automatically at boot, but during development you
// can still hit http://192.168.4.1/learn manually (after aiming the ball into the
// ROI) to re-learn the exact target shade, or /reset to clear it.
static esp_err_t learnHandler(httpd_req_t* req) {
  learnRequest = true;   // serviced in loop() where we own a frame buffer
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "LEARN_QUEUED", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t resetHandler(httpd_req_t* req) {
  histReady = false;
  kf_initialized = false;
  consecutive_tracked = 0;
  consecutive_lost = 0;
  trackWin = { ROI_X, ROI_Y, ROI_WIDTH, ROI_HEIGHT };
  Serial.println("[RESET] target cleared. Re-learn required.");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, "RESET_OK", HTTPD_RESP_USE_STRLEN);
}

// Live exposure control for the FPS experiment.
//   /exp          -> report current setting
//   /exp?v=0      -> AUTO exposure (default)
//   /exp?v=300    -> MANUAL exposure, aec_value=300 (auto-gain). Lower v = higher FPS.
static esp_err_t expHandler(httpd_req_t* req) {
  char q[40], vbuf[16];
  int v = -1;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "v", vbuf, sizeof(vbuf)) == ESP_OK) {
    v = atoi(vbuf);
  }
  if (v == 0) {
    g_manual_exp = false; g_exp_apply = true;
  } else if (v > 0) {
    if (v > 1200) v = 1200;            // clamp to a sane max
    g_aec_value = v; g_manual_exp = true; g_exp_apply = true;
  }   // v < 0 (no param): just report current state

  char resp[80];
  snprintf(resp, sizeof(resp), "{\"manual_exp\":%s,\"aec_value\":%d}",
           g_manual_exp ? "true" : "false", g_aec_value);
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  return httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
}

// [EXPERIMENT-TRIAL] Start a new measurement trial from the web UI.
//   /trial?start=1  -> reset counters, start the millis() timer, status=SEARCHING
// The actual reset/timer-start runs in the frame task (updateExperimentTrial) for
// clean timing; this handler only sets the request flag.
static esp_err_t trialHandler(httpd_req_t* req) {
  char q[40], vbuf[8];
  bool start = false;
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK &&
      httpd_query_key_value(q, "start", vbuf, sizeof(vbuf)) == ESP_OK) {
    start = (atoi(vbuf) != 0);
  }
  if (start) exp_start_request = true;   // serviced in updateExperimentTrial()
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  const char* r = start ? "{\"trial\":\"started\"}" : "{\"trial\":\"noop\"}";
  return httpd_resp_send(req, r, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t streamHandler(httpd_req_t* req) {
  static const char* BND = "123456789000000000000987654321";
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=123456789000000000000987654321");
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

  g_stream_clients++;                      // tell the loop to start publishing frames
  uint32_t last_stream_ms = 0;
  esp_err_t res = ESP_OK;
  const size_t frameBytes = (size_t)FRAME_W * FRAME_H * 2;

  while (true) {
    // Throttle to STREAM_MIN_INTERVAL_MS. Fine granularity so it actually reaches
    // the target rate instead of rounding down.
    uint32_t nw = millis();
    if (nw - last_stream_ms < STREAM_MIN_INTERVAL_MS) { delay(2); continue; }
    last_stream_ms = nw;

    // Encode from the shared snapshot the tracking loop publishes — we do NOT call
    // esp_camera_fb_get() here, so the tracker keeps every camera frame to itself.
    if (!g_preview || !g_preview_ready) { delay(5); continue; }
    uint8_t* jpg = nullptr; size_t jlen = 0;
    bool ok = fmt2jpg(g_preview, frameBytes, FRAME_W, FRAME_H,
                      PIXFORMAT_RGB565, STREAM_JPEG_QUALITY, &jpg, &jlen);
    if (!ok || !jpg) { if (jpg) free(jpg); delay(5); continue; }

    char hdr[96];
    int hl = snprintf(hdr, sizeof(hdr),
      "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
      BND, (unsigned)jlen);
    res = httpd_resp_send_chunk(req, hdr, hl);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)jpg, jlen);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, "\r\n", 2);
    free(jpg);
    if (res != ESP_OK) break;                // browser disconnected
    stream_frame_counter++;
    delay(2);
  }

  if (g_stream_clients > 0) g_stream_clients--;   // loop can stop publishing if none left
  return res;
}

static void startWebServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80; cfg.ctrl_port = 32768; cfg.max_uri_handlers = 10;
  if (httpd_start(&http_main, &cfg) == ESP_OK) {
    httpd_uri_t u_root  = { "/",              HTTP_GET, indexHandler, nullptr };
    httpd_uri_t u_json  = { "/tracking_data", HTTP_GET, jsonHandler,  nullptr };
    httpd_uri_t u_learn = { "/learn",         HTTP_GET, learnHandler, nullptr };
    httpd_uri_t u_reset = { "/reset",         HTTP_GET, resetHandler, nullptr };
    httpd_uri_t u_exp   = { "/exp",           HTTP_GET, expHandler,   nullptr };
    httpd_uri_t u_trial = { "/trial",         HTTP_GET, trialHandler, nullptr };
    httpd_register_uri_handler(http_main, &u_root);
    httpd_register_uri_handler(http_main, &u_json);
    httpd_register_uri_handler(http_main, &u_learn);
    httpd_register_uri_handler(http_main, &u_reset);
    httpd_register_uri_handler(http_main, &u_exp);
    httpd_register_uri_handler(http_main, &u_trial);
  }
  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81; scfg.ctrl_port = 32769; scfg.stack_size = 8192;
  if (httpd_start(&http_stream, &scfg) == ESP_OK) {
    httpd_uri_t u_stream = { "/stream", HTTP_GET, streamHandler, nullptr };
    httpd_register_uri_handler(http_stream, &u_stream);
  }
}

// ========================= SETUP / LOOP =========================
void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println("\n=== XIAO ESP32-S3 Learn+Track + Scan + Center + Land ===");

  // Bring the WiFi AP up FIRST, before the ~1-2 s camera init, so the network
  // appears within a few hundred ms of boot instead of after the whole pipeline.
  // Fixed channel (1) skips any channel selection. The web server still starts
  // AFTER the camera (below) so its handlers have a ready sensor.
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);                       // no power-save: faster, lower latency
  bool ap = WiFi.softAP(AP_SSID, AP_PASS, 1); // channel 1
  Serial.printf("[WIFI] AP %s  SSID=%s  IP=%s\n",
    ap ? "up" : "FAIL", AP_SSID, WiFi.softAPIP().toString().c_str());

  Serial1.begin(MAV_BAUD, SERIAL_8N1, MAV_RX_PIN, MAV_TX_PIN);
  Serial.printf("[MAV] Serial1 RX=%d TX=%d baud=%lu\n", MAV_RX_PIN, MAV_TX_PIN, (unsigned long)MAV_BAUD);

  if (!setupCamera()) { Serial.println("[CAM] halt"); while (true) delay(1000); }

  // Predefined red circular target -> initialize the profile automatically (no button).
  initDefaultRedHistogram();

  // Shared preview buffer: lets the stream reuse the tracker's frame (no second
  // camera grab), so the browser preview never steals frames from tracking.
  g_preview = (uint8_t*)heap_caps_malloc((size_t)FRAME_W * FRAME_H * 2, MALLOC_CAP_SPIRAM);
  if (!g_preview) g_preview = (uint8_t*)heap_caps_malloc((size_t)FRAME_W * FRAME_H * 2, MALLOC_CAP_8BIT);
  if (!g_preview) Serial.println("[STREAM] preview buffer alloc FAILED (browser preview disabled)");

  // -------- Startup diagnostics --------
  bool psram = psramFound();
  Serial.println("---------------------------------------------");
  Serial.println("Camera processing resolution: 320x240 (QVGA)");
  Serial.println("Browser preview resolution: 320x240");
  Serial.println("Browser stream limit: approximately 5 FPS");
  Serial.printf ("PSRAM available: %s\n", psram ? "YES" : "NO");
  Serial.println("Default red target profile: initialized");
  if (!psram) {
    Serial.println("[WARN] PSRAM NOT found. QVGA works in DRAM but with fewer frame");
    Serial.println("[WARN] buffers; enable OPI PSRAM for the XIAO_ESP32S3 for best results.");
  }
  Serial.println("---------------------------------------------");

  startWebServer();
  Serial.println("[WEB] Open http://192.168.4.1/");
  Serial.println("[INFO] Red target is auto-initialized. Just arm + switch to GUIDED.");
  Serial.println("[SAFETY] Props removed for first tests.");
}

void loop() {
  uint32_t now = millis();
  readMavlink();

  if (exposure_dirty) { exposure_dirty = false; applyExposure(); }

  if (now - last_esp_heartbeat_ms >= 1000) {
    sendEspHeartbeat();
    last_esp_heartbeat_ms = now;
  }

  // Apply a pending /exp change here (loop owns the camera -> safe SCCB write).
  if (g_exp_apply) { g_exp_apply = false; applyExposureSettings(); }

  static uint32_t proc_frames = 0;          // QVGA frames processed this 1s window
  static uint64_t proc_time_us = 0;         // accumulated pipeline time this window

  camera_fb_t* fb = esp_camera_fb_get();
  if (fb) {
    // Validate the capture really is the expected QVGA size before the tracker
    // (which indexes with FRAME_W/FRAME_H) touches it.
    if ((int)fb->width != FRAME_W || (int)fb->height != FRAME_H) {
      esp_camera_fb_return(fb);
    } else {
      if (learnRequest) {
        learnRequest = false;
        learnTargetFromROI(fb);
      }
      uint32_t t_us = micros();
      kalmanPredict();
      updateCamShift(fb);
      if (meas_valid) kalmanUpdate((float)meas_cx, (float)meas_cy);
      updateTrackingStatus();
      updateExperimentTrial();   // [EXPERIMENT-TRIAL] count consecutive PROCESSED frames
      proc_time_us += (uint32_t)(micros() - t_us);
      // Publish a copy for the stream task, but only while a browser is watching.
      if (g_stream_clients > 0 && g_preview) {
        size_t n = (size_t)FRAME_W * FRAME_H * 2;
        if (fb->len < n) n = fb->len;
        memcpy(g_preview, fb->buf, n);
        g_preview_ready = true;
      }
      esp_camera_fb_return(fb);
      frame_counter++;
      proc_frames++;                          // only count frames we actually processed
    }
  }

  // Once per second: compute REAL processing FPS, streaming FPS and per-frame time.
  static uint32_t fps_t0 = 0;
  static uint32_t last_stream_count = 0;
  if (now - fps_t0 >= 1000) {
    float dt = (now - fps_t0) / 1000.0f;
    processing_fps = proc_frames / dt;
    processing_time_ms = proc_frames ? (proc_time_us / 1000.0f) / proc_frames : 0.0f;
    uint32_t sc = stream_frame_counter;
    streaming_fps = (sc - last_stream_count) / dt;
    last_stream_count = sc;
    fps = processing_fps;                   // keep legacy "fps" = processing fps
    fps_t0 = now; proc_frames = 0; proc_time_us = 0;

    DetSnapshot d = getSnap();
    Serial.printf("[STATUS] state=%s guided=%d mode=%lu det=%d conf=%d errx=%d centered=%d procFPS=%.1f strmFPS=%.1f t=%.1fms\n",
      state_name, guided_now, (unsigned long)autopilot_custom_mode,
      d.valid, d.confirm, d.err_x, centered_count, processing_fps, streaming_fps, processing_time_ms);
  }

  updateMission();
  delay(5);
}
