/* ========================================
 *
 * Copyright Hamish Johnson, 2026
 * All Rights Reserved
 * UNPUBLISHED, LICENSED SOFTWARE.
 *
 * CONFIDENTIAL AND PROPRIETARY INFORMATION
 * WHICH IS THE PROPERTY OF 
 * Quantum Internet Systems Lab (QISL),
 * Department of Physics, SFU, Canada.
 *
 * Author: Hamish Johnson (2026)
 *
 * ========================================
 *
 * Shared context + state enums for the HFSM.
*/

#ifndef APP_CTX_H
#define APP_CTX_H

#include "debug_usbcdc.h"           // For debug UART to go to micro USB.
#include <project.h>
#include "psoc_eeprom.h"            // row geometry for the NV_PARAMS_ROWS_FIT assert
#include "hamfly_core_control.h"    // for hamfly_control_mode_t
#include "hamfly_core_gimbal.h"     // For hamfly_gimbal_t

// Timing constants
#define CONTROL_PERIOD_MS            50u  // Fixed control-tick period. 20 Hz. Halves ZOH lag
                                          // vs the old 100 ms; RATE heartbeat only needs <500 ms.
#define CONTROL_DT_S            (CONTROL_PERIOD_MS * 1e-3f)  // constant PID dt for P and I (0.05 s)
#define DIAG_PERIOD_MS             5000u  // 0.2 Hz diagnostic print
#define QUERY_TIMEOUT_MS           2000u  // max wait for attr response in QUERY
#define AUTO_HOLD_TO_SPIRAL_MS    10000u  // AUTO_HOLD -> SPIRAL if no centroid
#define TRACKING_LOSS_TIMEOUT_MS   5000u  // TRACKING -> LOSS if no centroid
#define NUDGE_BURST_MS               80u  // velocity burst, tbd.
#define TELEM_STABLE_MS            5000u  // Consecutive gimbal telemetry before leaving defer.

// TEMP: Nudge constants
// Smallest representable ABSOLUTE command step: one int16 LSB over +/-180 deg.
// HamflyAPI encodes pan/tilt as int16 * 32767 of the DEG_TO_UNIT() (deg/180)
// value, so nudge_apply() accumulating this into tgt_pan/tilt_deg produces
// exactly one command LSB. Derived from HamflyAPI's encoder scale; if that
// scale changes, this must move with it.
#define ABS_CMD_LSB_DEG   (180.0f / 32767.0f)   /* 0.005493 deg = 95.9 urad */

// payload_nudge_t on-wire LSB (SBC -> MCU nudge packet). Unrelated to ABS_CMD_LSB_DEG.
#define NUDGE_WIRE_LSB_DEG  1e-4f   /* 1e-4 deg = 1.75 urad */
#define NUDGE_FINE_DEG    0.5f
#define NUDGE_COARSE_DEG  1.0f
#define NUDGE_SETTLE_DEG  0.05f   /* "arrived" tolerance */
#define NUDGE_MIN_DWELL_MS 150u   /* hold long enough for the step to land */
#define NUDGE_TIMEOUT_MS  2000u   /* give up if it never settles */

/* Hard ceiling on a rate burst, independent of the requested duration. The SBC
   range-checks rate_burst_dur_ms, but the SBC is not what moves the motor: a
   corrupted duration, or a caller passing something absurd, must not be able to
   command an unbounded slew. The bound belongs on the side that owns the actuator. */
#define RATE_BURST_MAX_MS 5000u
    
// HFSM states %==============================================================%
// ROOT is a sentinel; STBY/MANU/AUTO/ERROR are parents (never set directly).
// All other entries are leaves and ARE the only legal values of ctx.state.
typedef enum {
    ROOT = 0,
    // Parents
    STBY, MANU, AUTO, ERROR,
    // STBY leaves
    STBY_DEFER, STBY_HOLD,
    // MANU leaves
    MANU_JOYSTICK,
    // AUTO leaves
    AUTO_HOME,                      // Go to software origin
    AUTO_HOLD,                      // Hold vel=0 and look for centroids
    AUTO_ACQ_GPS, AUTO_ACQ_SPIRAL,  // TODO: Open loop acquisition patterns
    AUTO_TRACKING,                  // TODO: Closed loop tracking
    AUTO_LOSS, AUTO_NO_LOCK,        // No lock states.
    // ERROR leaf (one leaf, severity carried on ctx)
    ERROR_ACTIVE,  // Has flag for error severity
    ERROR_KILL,  // Manual trigger kill
    STATE_COUNT  // This is the value of the max state!
} state_t;

// Error severity %===========================================================%
// USER  : invalid input; print and reject, no state change.
// WARN  : transient issue; ERROR_ACTIVE, ack -> STBY_HOLD.
// SOFTWARE: internal bug / bad assumption; ERROR_ACTIVE, ack -> STBY_HOLD.
// FATAL : hardware/protocol break; ERROR_ACTIVE, ctl.kill latched, 
//         only Ctrl+R / power cycle clears.
typedef enum {
    SEV_USER = 0,
    SEV_WARN,
    SEV_SOFTWARE,
    SEV_FATAL
} err_sev_t;

// Shared context %===========================================================%
typedef struct {
    // Shared gimbal context for HamflyAPI. Initialized in main, never changes.
    hamfly_gimbal_t *gimbal;

    // HFSM
    state_t   state;  // current leaf (never a parent)
    state_t   prev_leaf;  // for return-to-last-state ergonomics
    // HFSM Flow
    uint8_t  auto_flow;  // Bool, if true then auto flow through states
    uint8_t  home_return_stby;  // Bool, if true then AUTO_HOME exits to STBY
    // Timer for how long in AUTO HOLD
    uint32_t auto_hold_entry_ms;
    // Timer for good telemetry from gimbal
    uint32_t telem_stable_since_ms;
    
    // Error
    err_sev_t   err_sev;
    const char *err_msg;  // string literal; lifetime = program
    uint8_t     fatal_latched;  // 1 once FATAL fires, cleared only by ctrl+R
    
    // Control mode toggle, used for joystick.
    // Deprecated, joystick always rate now.
    // hamfly_control_mode_t ctrl_mode;   // DEFER, RATE, ABSOLUTE
    hamfly_control_mode_t hold_mode;
    
    // Absolute target (used by AUTO_HOME, and eventualy GPS pointing too.)
    float    abs_pan_target;  // units [-1, +1]
    float    abs_tilt_target;
    
    // GPS Pointing target
    // Written by app_sbc_tick any time.
    // Read only by app_sbc_tick and AUTO_ACQ_GPS.
    int32_t  gps_target_lat_raw;   // /1e7 deg
    int32_t  gps_target_lon_raw;   // /1e7 deg
    int32_t  gps_target_alt_mm;    // mm above MSL
    uint8_t  gps_target_set;       // 1 once any target has been received
    uint8_t  gps_new_target;       // 1 when a new target arrived during ACQ_GPS

    // Working copy of coordinates to point at so we dont overwrite mid point.
    int32_t  gps_work_lat_raw;
    int32_t  gps_work_lon_raw;
    int32_t  gps_work_alt_mm;

    // Settle state (valid only while in AUTO_ACQ_GPS)
    uint8_t  gps_settled;
    float    gps_last_pan_deg;
    float    gps_last_tilt_deg;
    uint32_t gps_last_sample_ms;

    // AUTO_TRACKING proportional control
    float    track_kp;             // P gain  (norm_rate per mrad)
    float    track_ki;             // I gain  (norm_rate per (mrad·s))
    float    track_kd;             // D gain  (norm_rate per (mrad/s))
    float    track_rate_max;

    // Runtime-tunable params (were compile-time). Exposed over the param link
    // (report section 10.3). Timing values are NOT persisted; they reset to the
    // compile-time defaults on boot.
    float    track_i_gate_mrad;   // integrator gate (PARAM 0x05)
    uint32_t control_period_ms;   // control tick period (PARAM 0x06)
    uint32_t stale_limit_ms;      // age gate (PARAM 0x07); 0 = AUTO, derived
                                  // from the measured centroid period
    uint32_t loss_timeout_ms;     // TRACKING -> LOSS timeout (PARAM 0x08)
    float    gimbal_k_mrad_s;     // mrad/s per normalized unit, from T1 (PARAM 0x09).
                                  // Now PERSISTED, and the day-2 KF control law
                                  // divides by it -- no longer informational.

    // Effective age gate actually applied this tick: stale_limit_ms in manual
    // mode, or the value derived from the observed stream period in AUTO mode.
    // Published in telemetry so a log states which gate was in force instead of
    // leaving it to be inferred from the param block.
    uint32_t stale_effective_ms;

    // --- Coasting + KF (report section 13) ---------------------------------
    // coast_enable gates what happens when no usable measurement is available.
    // TODAY (PID): 1 = hold the last command through the stale zone, 0 = command
    // zero rate as soon as the sample goes stale. DAY 2 (KF): 1 = propagate the
    // filter and keep driving from the estimate, 0 = command zero.
    // Making it switchable on the PID too is deliberate: it is what turns the
    // pre/post-coast comparison into a controlled A/B rather than two unrelated
    // runs. Collect the coast_enable=0 baseline BEFORE the KF lands.
    uint8_t  coast_enable;
    uint32_t coast_max_ms;        // hard ceiling on any single coast episode
    uint32_t coast_start_ms;      // wall clock when the current coast began
    uint8_t  coasting;            // 1 while actively coasting
    uint16_t coast_events;        // coast episodes entered this tracking episode
    uint32_t coast_total_ms;      // summed coast time this tracking episode
    uint16_t coast_longest_ms;    // longest single coast this episode

    // KF tuning. Stored and echoed from day 0 so the SBC implements the param
    // surface once; read by the controller from the day-2 commit onward.
    float    kf_sigma_a;          // disturbance accel PSD, mrad/s^2/sqrt(Hz)
    float    kf_tau_c;            // disturbance correlation time, s
    float    kf_gate_nsig;        // innovation gate in sigmas (0 = gate off)
    float    kf_sigma_trip_mrad;  // sqrt(P00) that trips AUTO_LOSS

    // KF published state. Zero until the day-2 commit fills them; on the wire
    // from v4 so the SBC decoder and the replay harness are written once.
    float    kf_e_pan,  kf_e_tilt;      // estimated error, mrad
    float    kf_v_pan,  kf_v_tilt;      // estimated disturbance rate, mrad/s
    float    kf_sig_pan, kf_sig_tilt;   // sqrt(P00), mrad
    float    kf_nu_pan, kf_nu_tilt;     // last innovation, mrad
    uint16_t kf_rejects;                // innovation-gate rejections this episode

    // PID running state values
    float    track_i_pan;
    float    track_i_tilt;
    float    track_pan_cmd;   // Cached command
    float    track_tilt_cmd;
    // Differential errors
    float    track_de_pan;    // d(error)/dt, mrad/s (per-SAMPLE quantity, sensor clock)
    float    track_de_tilt;
    float    track_dt;        // constant PID dt for P and I (= CONTROL_DT_S)

    // Derivative-on-measurement state. de uses the sensor clock (rx_ms deltas)
    // and holds across duplicate samples; P and I use the constant tick dt.
    float    track_e_prev_pan;   // last differentiated error, mrad
    float    track_e_prev_tilt;
    uint32_t track_rx_ms_prev;   // rx_ms of the sample D last differentiated
    uint8_t  track_d_valid;      // 0 => emit de = 0 this tick (first tick / after a gap)
    uint32_t loss_entry_ms;      // AUTO_LOSS entry time, for the TRACK_I_KEEP_MS dwell test
    uint16_t track_stale_ticks;  // diag: control ticks that failed the age gate
    // PKT_TELEM_CTRL snapshot (updated each AUTO_TRACKING control tick)
    uint16_t track_seq;          // control-tick counter; gaps == dropped ticks
    uint16_t track_sample_age_ms;// age of the sample used this tick, clamped 65535
    uint8_t  track_flags;        // CTRL_FLAG_* bitfield for the last tick
    uint16_t ctrl_tx_err;       // hamfly_send_control() rejections; 0 is good (;

    int16_t  track_cx_last;
    int16_t  track_cy_last;
    
    // Origin (set by '[')
    // Defines relative origin for software attitude limits.
    float    origin_pan_deg;
    float    origin_tilt_deg;
    uint8_t  origin_set;
    
    // Telemetry / loop bookkeeping
    uint32_t last_tx_ms;
    uint32_t last_diag_ms;
    uint32_t state_entry_ms;  // wall clock at last transition; per-state timers
    uint8_t  diag_active;

    // TEMP: Manual control vars
    uint8_t  nudge_hold;          // 1 = streaming absolute target; 0 = joystick rate
    // AUTO_HOME's own liveness flag. AUTO_HOME *moves* by borrowing the nudge
    // overlay (it sets nudge_hold so app_build_control emits build_manu_joystick),
    // but its arrival/timeout logic must NOT be gated on nudge_hold: that flag is
    // owned by nudge and rate-burst, and anything clearing it would strand AUTO_HOME
    // forever with no error and no transition. Gate completion on this instead.
    uint8_t  home_active;         // 1 while AUTO_HOME is slewing to origin
    uint32_t nudge_start_ms;      // episode start, for the release timeout
    float    nudge_base_pan_deg;  // attitude captured at episode start
    float    nudge_base_tilt_deg;

    // Constant-rate test (MANU diagnostic)
    uint8_t  rate_burst_active;     // 1 while a test is in flight
    float    rate_burst_pan;        // normalized rate to emit
    float    rate_burst_tilt;
    uint32_t rate_burst_start_ms;   // wall clock at test start
    uint32_t rate_burst_dur_ms;     // requested duration

    float    tgt_pan_deg;         // accumulated targets, MoVI frame degree
    float    tgt_tilt_deg;
} app_ctx_t;

void app_ctx_init(app_ctx_t *ctx);

// Non-volatile parameter block (report section 10.2). Persisted in EEPROM only on
// an explicit PKT_PARAM_SAVE (never on PARAM_SET -- EEPROM endurance ~1e5/row).
// Layout is validated on load by magic, version, len, and crc16; any failure
// falls back to compile-time defaults and raises SEV_WARN.
#define NV_PARAMS_MAGIC    0x594C4648u  /* 'HFLY' little-endian */
// v2 (2026-08-02): added gimbal_k_mrad_s, coast_enable, coast_max_ms and the
// four kf_* fields. A v1 block now fails the version check and the compile-time
// defaults are used instead -- which is safe ONLY because those defaults were
// updated to the tuned values in the same commit. See TRACK_KP_DEFAULT.
#define NV_PARAMS_VERSION  2u
typedef struct {
    uint32_t magic;        // NV_PARAMS_MAGIC
    uint16_t version;      // NV_PARAMS_VERSION
    uint16_t len;          // sizeof(nv_params_t) -- cheap forward-compat check
    float    track_kp, track_ki, track_kd, track_rate_max;
    float    i_gate_mrad;
    float    origin_pan_deg, origin_tilt_deg;
    uint8_t  origin_set;
    uint8_t  _pad[3];
    // --- v2 additions ------------------------------------------------------
    // gimbal_k belongs in NV: the day-2 control law divides by it, so a value
    // that resets to zero on every boot is a divide-by-zero in the loop, not
    // merely a lost note. It was previously runtime-only and undefaulted.
    float    gimbal_k_mrad_s;
    uint8_t  coast_enable;
    uint8_t  _pad2[3];
    uint32_t coast_max_ms;
    float    kf_sigma_a, kf_tau_c, kf_gate_nsig, kf_sigma_trip_mrad;
    uint16_t crc16;        // CRC-16-CCITT over every byte above
} nv_params_t;

// The v2 block overflowed its old 3-row (48 B) EEPROM reservation, and the
// only symptom was psoc_eeprom_write_blob() range-checking the length and
// returning 0 -- PKT_PARAM_SAVE would just never succeed. Catch the next such
// growth at compile time instead. Negative-array-size idiom rather than
// _Static_assert: the PSoC Creator toolchain builds this project as C99.
typedef char NV_PARAMS_ROWS_FIT[
    (sizeof(nv_params_t) <= PSOC_EEPROM_NV_PARAMS_ROWS * PSOC_EEPROM_ROW_SIZE)
    ? 1 : -1];

// Load persisted params into ctx (call after app_ctx_init, before AUTO). Returns
// 1 if a valid block was applied, 0 if defaults were kept (caller raises SEV_WARN).
uint8_t app_params_load(app_ctx_t *ctx);
// Persist the current ctx params to EEPROM, read back, and verify. Returns 1 on
// verified success. Call only from the PKT_PARAM_SAVE handler.
uint8_t app_params_save(const app_ctx_t *ctx);

// Manual control macros
#define DEG_TO_UNIT(d)   ((float)(d) / 180.0f)
#define UNIT_TO_DEG(u)   ((float)(u) * 180.0f)
#define DEG_TO_RAD            0.017453f
#define RAD_TO_DEG            57.2958f
#define CLAMP(v,lo,hi)   ((v)<(lo)?(lo):((v)>(hi)?(hi):(v)))
// Firmware limits relative to software origin
#define LIMIT_PAN_MAX_DEG   30.0f
#define LIMIT_PAN_MIN_DEG  -30.0f
#define LIMIT_TILT_MAX_DEG  20.0f
#define LIMIT_TILT_MIN_DEG -20.0f

// Compile-time defaults. These are now the values tuned on hardware (2026-08),
// NOT placeholders. That matters because NV_PARAMS_VERSION moved 1 -> 2 this
// commit: every previously saved EEPROM block fails the version check and the
// firmware falls back to exactly these numbers. Had they been left at the old
// 0.001/0/0 placeholders, the version bump would have silently un-tuned the
// loop on the next boot. Re-save with PKT_PARAM_SAVE after the first boot on
// this firmware to repopulate EEPROM at v2.
#define TRACK_KP_DEFAULT      0.005f    // norm_rate per mrad  (tuned 2026-08)
#define TRACK_KI_DEFAULT      0.002f    // norm_rate per mrad*s
#define TRACK_KD_DEFAULT      0.002f    // norm_rate per mrad/s
#define TRACK_RATE_MAX_DEFAULT  0.20f   // Hard cut off for oscillations.

// Gimbal rate gain from experiment T1: commanded normalized rate -> achieved
// angular rate. Loop gain is track_kp * GIMBAL_K, so at the tuned Kp the
// crossover is 0.005 * 420 = 2.1 rad/s ~ 0.33 Hz.
#define GIMBAL_K_DEFAULT      420.0f    // mrad/s per normalized unit

// Coasting defaults. Coast ON, with a 1 s ceiling: at the tuned bandwidth the
// disturbance estimate is only trustworthy for a fraction of a correlation
// time, and an unbounded coast is an open-loop slew with no one watching.
#define COAST_ENABLE_DEFAULT     1u
#define COAST_MAX_MS_DEFAULT  1000u

// KF defaults (day-2 controller; stored and echoed from day 0).
// KF_TAU_C matches the ~32 s disturbance correlation time already assumed by
// the TRACK_I_KEEP_MS reasoning in entry_auto_tracking().
#define KF_SIGMA_A_DEFAULT       2.0f   // mrad/s^2/sqrt(Hz), tune offline first
#define KF_TAU_C_DEFAULT        32.0f   // s
#define KF_GATE_NSIG_DEFAULT     3.0f   // reject beyond 3 sigma of innovation
#define KF_SIGMA_TRIP_DEFAULT    1.0f   // mrad of 1-sigma error -> AUTO_LOSS

// AUTO stale-limit derivation. With stale_limit_ms == 0 the age gate is derived
// from the measured centroid period instead of a compile-time constant:
//   stale = clamp(STALE_AUTO_MULT * dt_ewma, STALE_AUTO_MIN_MS, STALE_AUTO_MAX_MS)
// This exists because the stream is moving from 8.6 Hz to 50-71 Hz. A constant
// tuned for one rate is wrong by ~8x at the other: 290 ms is 2.5 frames at
// 8.6 Hz but 20 frames at 71 Hz, which would let the loop drive on a sample old
// enough to be meaningless. Set a non-zero PARAM_STALE_LIMIT to pin it manually.
#define STALE_AUTO_MULT        3u
#define STALE_AUTO_MIN_MS     30u
#define STALE_AUTO_MAX_MS    500u
// Dropout threshold, as a multiple of the measured period. Kept separate from
// the stale multiplier: "the loop may not use this sample" and "the link
// dropped a frame" are different questions and want different sensitivities.
#define DROP_AUTO_MULT         3u

// Gate for integrator: Only accumulate integration error when err is small
// enough that we are in the linear regime and dont wind-up duing acq.
// TODO: expose later if we want user control.
#define TRACK_I_GATE_MRAD     2.5f

// Fixed-rate control-tick age gate (report section 5.2, commit-4 rules).
// Three zones by centroid sample age: fresh -> run PID; stale -> hold + freeze
// integrator; safe -> command zero rate. Sample age is a logged observable.
#define STALE_LIMIT_MS   290u    // 2.5 x 116 ms (today's 8.6 Hz stream). -> 125u at 20 fps.
#define HOLD_ZERO_MS     500u    // beyond this staleness, command zero (matches QX DEFER timeout)
#define TRACK_I_KEEP_MS  10000u  // preserve integrator across an AUTO_LOSS shorter than this

// PKT_TELEM_CTRL flag bits (ctx->track_flags), reported once per control tick.
#define CTRL_FLAG_SAT_PAN     0x01u  // pan command clamped to rate_max
#define CTRL_FLAG_SAT_TILT    0x02u  // tilt command clamped to rate_max
#define CTRL_FLAG_I_GATED     0x04u  // |error| outside the integrator gate this tick
#define CTRL_FLAG_STALE_HOLD  0x08u  // sample too old: held/zeroed, integrator frozen
#define CTRL_FLAG_FINE_USED   0x10u  // fine centroid stream drove the loop (unused today)
#define CTRL_FLAG_COASTING    0x20u  // bridging a gap on held command / filter estimate
#define CTRL_FLAG_COAST_CAP   0x40u  // coast ended because coast_max_ms was hit
#define CTRL_FLAG_KF_REJECT   0x80u  // innovation gate rejected this sample (day 2)

// Todo: Update with relevant params for pointing when in Vancouver and in Waterloo.
// Todo: Think about letting the GPS hand off early as long as speed is low enough, and centroids coming.
#define GPS_EARTH_R_M         6371000.0f
#define GPS_POINT_SETTLE_DEG  0.5f      // "arrived" tolerance for slew-done
#define GPS_RATE_SETTLE_DPS   1.0f      // "slow" threshold for slew-done
#define GPS_SETTLE_PERIOD_MS  50u       // settle-check / rate finite-diff cadence

#endif /* APP_CTX_H */

/* [] END OF FILE */