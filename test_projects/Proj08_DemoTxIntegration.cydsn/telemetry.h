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
 * Representation of in-memory outbound telemetry.
 * Agnostic and useable for SBC comms as well as local debug.
*/

#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include "app_ctx.h"

// Hot packet
// Critical telemetry at 10 Hz
typedef struct {
    uint32_t t_ms;              //  PSoC monotonic ms
    uint8_t  state;             //  app state enum (leaf)
    uint8_t  ctrl_mode_pan;     //  hamfly_control_mode_t
    uint8_t  ctrl_mode_tilt;
    uint8_t  ctrl_mode_roll;
    uint8_t  flags;             // State machine flags (fatal, origin, nudging)
    uint8_t  kill;
    int16_t  input_pan;         //  ctl.pan * 32767 (matches QX wire, units depend on mode)
    int16_t  input_tilt;
    int16_t  input_roll;
    uint8_t  gimbal_status1;    //  QX287 raw status bytes
    uint8_t  gimbal_status2;
    int16_t  q_i, q_j, q_k, q_r;//  QX quaternion * 32767
} telem_hot_t;

// For the uint8 state machine flag positions
#define HOT_FLAG_FATAL_LATCHED 0x01u
#define HOT_FLAG_ORIGIN_SET    0x02u
#define HOT_FLAG_NUDGE_HOLD    0x04u

// Link (SBC comms) packet
// SBC comms quality at 1 Hz
typedef struct {
    uint32_t t_ms;
    uint16_t crc_fail;
    uint16_t ver_err;               // SBC_PROTO_VERSION mismatches (stale/foreign peer)
    uint16_t uart_err;
    uint16_t unknown_magic;
    uint32_t rx_pkt_count;
    uint16_t last_centroid_dt_ms;   // coarse stream
    uint16_t movi_telem_age_ms;     // ms since last valid MoVI telemetry, clamped 65535
    uint16_t movi_invalid_count;    // cumulative invalid/stale reads (loop-rate scaled)
    uint16_t movi_ctrl_tx;          // cumulative control packets sent to MoVI
    int32_t  sensor_latency_ms;     // mcu_rx_t_ms - sbc_t_ms for the last coarse centroid;
                                    // constant offset + jitter = end-to-end sensor latency
    // --- MoVI-side link health, from hamfly_get_statistics() ---------------
    // Everything above this line describes the SBC link. Without these, "was the
    // gimbal UART noisy during this run?" is unanswerable from the recorded log,
    // which is a real hole when defending a pointing result. Counters are
    // cumulative since boot: the useful quantity is the slope, not the value.
    uint32_t movi_rx_packets;       // checksum-valid QX frames received
    uint16_t movi_rx_bad_csum;      // frames that failed checksum (clamped)
    uint16_t movi_rxbuf_drops;      // ring-buffer overruns: ISR outran hamfly_pump()
    uint8_t  movi_uart_err_flags;   // latched PSoC UART error bits (parity/frame/overrun)
    uint16_t ctrl_tx_err;           // hamfly_send_control() rejections; 0 in a healthy run
    // --- shared-request-slot health (v4) -----------------------------------
    // The direct observable for the slot-leak class of bug: attr_replies should
    // climb steadily (~5/s, dominated by ATTITUDE) and attr_timeouts should stay
    // near zero. attr_replies frozen at a small number with the loop otherwise
    // healthy is the signature of the slot being held and never released -- the
    // failure that silently emptied BARO and MAG for an entire session.
    // A persistently climbing attr_timeouts means the gimbal is not answering a
    // scheduled attribute; check which one before assuming a link fault.
    uint16_t movi_attr_replies;
    uint16_t movi_attr_timeouts;
} telem_link_t;   // wire: 43 B (was 39)

// Control-loop telemetry at the control rate (report section 12). Lets the loop
// be reconstructed offline: sensitivity, achieved crossover, saturation duty,
// stale-hold fraction, and the actual dt distribution. Flags are CTRL_FLAG_* from
// app_ctx.h. u_*/i_* are int16 @ 32767 (== the QX wire scale).
//
// v4 additions (2026-08-02): the measurement sigma actually used, the filter
// state, and the innovation. The sigma fields matter even before the KF exists:
// cxerr/cyerr have been arriving on every centroid since v1 and nothing has ever
// looked at them, so there is currently no way to tell from a log whether the
// SBC is producing a real per-frame uncertainty or a constant. Logging them is
// the precondition for trusting them as a measurement covariance.
// kf_* read zero until the day-2 controller lands; they are on the wire now so
// the SBC decoder and the replay parser are written exactly once.
typedef struct {
    uint32_t t_ms;          // MCU tick at which the command was built
    uint16_t seq;           // control-tick counter; gaps == dropped ticks
    int16_t  cx, cy;        // error actually used this tick, 0.01 mrad
    uint16_t sample_age_ms; // now - centroid arrival
    uint16_t dt_us;         // PID dt this tick (control period), microseconds
    int16_t  u_pan, u_tilt; // command as sent, int16 @ 32767
    int16_t  i_pan, i_tilt; // integrator contribution Ki*I, same scale
    uint8_t  flags;         // CTRL_FLAG_* (sat/i_gated/stale_hold/fine/coasting)
    // --- v4 ---------------------------------------------------------------
    uint16_t cxerr, cyerr;  // measurement 1-sigma as received, 0.1 urad LSB
    uint16_t stale_eff_ms;  // age gate in force this tick (AUTO or manual)
    int16_t  kf_e_pan,  kf_e_tilt;   // filter error estimate,  0.01 mrad
    int16_t  kf_v_pan,  kf_v_tilt;   // filter rate estimate,   0.01 mrad/s
    uint16_t kf_sig_pan, kf_sig_tilt;// sqrt(P00),              0.01 mrad
    int16_t  kf_nu_pan, kf_nu_tilt;  // innovation,             0.01 mrad
} telem_ctrl_t;   // wire: 45 B (was 23)

// Gimbal Euler angles + body rates, decoded from MoVI attr 22. The rate channel
// is the propagation input the KF wants; the angles let the image-frame error be
// related to gimbal attitude.
//
// CAUTION, and this must be resolved on the bench before the filter trusts it:
// HamFlyAPI's decoder comments the rate scaling as "off 9-14 LE int16 /100 dps,
// TODO: verify rate values against iOS Charts screen" -- an earlier revision
// placed the rates at off 13-18 with /10. The offsets and the scale factor are
// BOTH unconfirmed. Log this packet against a known slew (PKT_RATE_BURST at a
// commanded rate) and confirm the numbers before wiring it into anything.
typedef struct {
    uint32_t t_ms;
    uint8_t  flags;         // bit 0 = att_valid
    int16_t  pitch_c;       // deg * 100
    int16_t  yaw_c;         // deg * 100
    int16_t  roll_c;        // deg * 100
    int16_t  roll_rate_c;   // dps * 100  (SCALE UNVERIFIED -- see above)
    int16_t  pitch_rate_c;  // dps * 100  (SCALE UNVERIFIED)
    int16_t  yaw_rate_c;    // dps * 100  (SCALE UNVERIFIED)
    uint16_t age_ms;        // ms since the last attr-22 reply, clamped 65535
} telem_att_t;   // wire: 19 B

// Centroid dropout statistics for the tracking episode (report section 13.4).
// Episode-scoped: reset on AUTO_TRACKING entry. This is the pre/post-coast
// benchmark -- capture it with coast_enable=0 on the PID first to get a
// baseline, then again with coasting on, then again with the KF.
typedef struct {
    uint32_t t_ms;
    uint32_t episode_ms;        // time since AUTO_TRACKING entry
    uint32_t samples;           // centroids received this episode
    uint16_t events;            // gaps over threshold
    uint16_t longest_ms;        // longest single gap
    uint32_t total_dropout_ms;  // summed gap duration
    uint16_t bucket[6];         // <50 / 50-100 / 100-250 / 250-500 / 500-1k / >1k ms
    uint16_t dt_ewma_ms_x16;    // smoothed inter-arrival, 1/16 ms LSB
    uint16_t thresh_ms;         // dropout threshold in force
    // Coast side of the same story: how often the controller had to bridge a
    // gap, and for how long. Meaningful on the PID (stale-hold) and on the KF.
    uint16_t coast_events;
    uint32_t coast_total_ms;
    uint16_t coast_longest_ms;
    uint16_t kf_rejects;        // innovation-gate rejections (0 until day 2)
    uint8_t  coast_enable;      // the setting in force, so a log is self-describing
} telem_drop_t;   // wire: 47 B

// Power telemetry from all relevant ATTRs for validation
// TODO: Validate and trim
typedef struct {
    uint32_t t_ms;
    uint16_t vbat_left_mv;     //  QX287 battery_v_left * 1000
    uint16_t vbat_right_mv;    //  QX287 battery_v_right * 1000
    uint16_t sysstat_batt_mv;  //  sysstat_batt_v * 1000
    int16_t  sysstat_batt_ma;  //  sysstat_batt_a * 1000
    uint8_t  sysstat_cpu_pct;
    int8_t   mcu_temp_c;       //  PSoC DieTemp, or 0 if component absent
} telem_power_t;

// Environmental telemetry from sensors
typedef struct {
    uint32_t t_ms;
    int16_t  sysstat_temp_c10;   //  sysstat_temp_c * 10 (0.1 deg C)
    uint32_t sysstat_press_Pa;   //  sysstat_pressure_mb * 100 (Pa)
} telem_env_t;

typedef struct {
    uint32_t t_ms;
    uint8_t  flags;         //  bit 0 = gps_valid, bit 1 = gps_locked
    uint8_t  sats;          //  sysstat_gps_sats (free from SYSSTAT pump)
    int32_t  raw_lat;       //  /1e7 deg
    int32_t  raw_lon;       //  /1e7 deg
    int32_t  raw_alt;
    int16_t  raw_spd;       //  /100 m/s
    int16_t  raw_hdg;
    uint16_t hacc;          //  /100 m
    uint16_t vacc;          //  /100 m
    uint16_t sacc;          //  /100 m/s
} telem_gps_t;

//  BARO — altitude + climb rate. 1 Hz cadence. Needs HAMFLY_ATTR_BARO pumped.
typedef struct {
    uint32_t t_ms;
    uint8_t  flags;        //  bit 0 = baro_valid
    int32_t  alt_dm;       //  baro_alt_m * 10 (0.1 m)
    int16_t  roc_cms;      //  baro_roc_ms * 100 (0.01 m/s)
} telem_baro_t;

typedef struct {
    uint32_t t_ms;
    uint8_t  flags;        //  bit 0 = mag_valid
    int16_t  x_raw;        //  mag_x * 1000
    int16_t  y_raw;        //  mag_y * 1000
    int16_t  z_raw;        //  mag_z * 1000
    int16_t  decl_raw;     //  mag_declination * 10
} telem_mag_t;

// Helpers: Collect needed data into struct
void telemetry_collect_hot  (const app_ctx_t *ctx, telem_hot_t  *out);
void telemetry_collect_link (const app_ctx_t *ctx, telem_link_t *out);
void telemetry_collect_power(const app_ctx_t *ctx, telem_power_t *out);
void telemetry_collect_env  (const app_ctx_t *ctx, telem_env_t  *out);
void telemetry_collect_gps  (const app_ctx_t *ctx, telem_gps_t  *out);
void telemetry_collect_baro (const app_ctx_t *ctx, telem_baro_t *out);
void telemetry_collect_mag  (const app_ctx_t *ctx, telem_mag_t *out);
void telemetry_collect_ctrl (const app_ctx_t *ctx, telem_ctrl_t *out);
void telemetry_collect_att  (const app_ctx_t *ctx, telem_att_t  *out);
void telemetry_collect_drop (const app_ctx_t *ctx, telem_drop_t *out);
void telemetry_observe_movi(const app_ctx_t *ctx);   // call each main loop
void telemetry_note_ctrl_tx(void);                   // call after each hamfly_send_control

// Transport convenience function: collect + encode + sbc_send_frame
void telemetry_send_hot_sbc  (const app_ctx_t *ctx);
void telemetry_send_link_sbc (const app_ctx_t *ctx);
void telemetry_send_power_sbc(const app_ctx_t *ctx);
void telemetry_send_env_sbc  (const app_ctx_t *ctx);
void telemetry_send_gps_sbc  (const app_ctx_t *ctx);
void telemetry_send_baro_sbc (const app_ctx_t *ctx);
void telemetry_send_mag_sbc (const app_ctx_t *ctx);
void telemetry_send_att_sbc (const app_ctx_t *ctx);
void telemetry_send_drop_sbc(const app_ctx_t *ctx);
void telemetry_send_ctrl_sbc(const app_ctx_t *ctx);  // call each control tick (AUTO_TRACKING only)

// ---------------------------------------------------------------------------
// HOT / COLD telemetry tiers.
//
// HOT is anything whose value depends on the control loop: it goes out at a
// fixed high rate, on its own schedule, and is never displaced by other
// traffic. PKT_TELEM_HOT (state, command, quaternion) and PKT_TELEM_CTRL (the
// loop itself, emitted from the control tick in main) are the hot set.
//
// COLD is everything else -- housekeeping, environment, link health. Cold
// packets are ROLLING: at most ONE is emitted per cold slot, choosing the most
// overdue entry whose period has elapsed.
//
// Why rolling rather than a burst: the previous code emitted LINK + POWER + ENV
// + GPS + BARO + MAG back-to-back in a single pass every 5 s, ~115 B queued at
// once. That burst lands in whatever main-loop pass happens to cross the
// boundary, and it competes with the control tick's own TX. Spreading one
// packet per slot gives the same average bandwidth with a bounded per-pass
// cost, which matters more once the centroid stream is at 71 Hz.
//
// Cadence is per-entry, so a cold packet can still be fast: ATT runs at 5 Hz
// because the KF wants the rate channel, while BARO/MAG stay at 0.2 Hz.
// ---------------------------------------------------------------------------
#define TELEM_HOT_PERIOD_MS   50u   // 20 Hz. Was CONTROL_PERIOD_MS, whose comment
                                    // claimed 10 Hz; decoupled and named so the
                                    // telemetry rate no longer silently tracks a
                                    // change to the control period.
#define TELEM_COLD_SLOT_MS   200u   // minimum spacing between cold packets

// Emits at most one due cold packet. Call every main loop; self-throttling.
void telemetry_cold_tick(app_ctx_t *ctx);

// Uses s_attrs[] to schedule getting the requested attributes.
void telemetry_pump(app_ctx_t *ctx);

// Diagnostics for the shared MoVI request slot (see telemetry_pump).
uint16_t telemetry_attr_replies(void);
uint16_t telemetry_attr_timeouts(void);

#endif
/* [] END OF FILE */
