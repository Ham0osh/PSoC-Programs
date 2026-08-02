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
 * For inter-device communications with Raspberry Pi SBC.
*/

#ifndef SBC_COMMS_H
#define SBC_COMMS_H

#include <stdint.h>

// Index for both camera streams, accepts up to two inputs for now!
// ATTENTION: Hard coded definition of camera based centroid streams.
// Add or reduce according to needs, and sensor types!
// TODO: Is there a more generalizable way to handle N streams?
//       Or maybe stream-wise packet types for different sensors?
#define STREAM_COARSE  0u
#define STREAM_FINE    1u
#define STREAM_COUNTS  2u

#define SBC_MAGIC   0xAB  // Pi <-> PSoC both; signals packet start

// Wire protocol version. Frame is [MAGIC][VER][TYPE][LEN][PAYLOAD...][CRC8].
// The CRC covers VER+TYPE+LEN+PAYLOAD. A peer sending a different version is
// rejected on the VER byte before any decode, and s_ver_err is incremented.
// Bump this on any breaking wire change so a stale peer fails loudly.
//   v3 (2026-07-22): telem_link_t grew 28 -> 39 B (gimbal-side link health);
//                    added PKT_GCU_SET/GET/RESULT and ACK_BUSY.
//   v4 (2026-08-02): KF prep. telem_ctrl_t 23 -> 39 B (measurement sigma, filter
//                    state, innovation); added PKT_TELEM_ATT (gimbal Euler +
//                    body rates, attr 22) and PKT_TELEM_DROP (dropout stats);
//                    added PARAM_COAST_ENABLE/COAST_MAX/KF_* ids.
//                    BREAKING: the SBC must move to v4 in lockstep -- a v3 peer
//                    is rejected on the VER byte and every packet is dropped.
#define SBC_PROTO_VERSION  4u

// Control
#define PKT_CENTROID_C  0x01u  // Pi   -> PSoC Coarse
#define PKT_CENTROID_F  0x02u  // Pi   -> PSoC Fine
#define PKT_GPS_TARGET  0x0Fu  // Pi   -> PSoC GPS target
#define PKT_STATE_REQ   0x10u  // Pi   -> PSoC
#define PKT_PARAM_SET   0x11u  // Pi   -> PSoC Param setter like Kp
#define PKT_PARAM_GET   0x12u  // Pi   -> PSoC param read
#define PKT_SET_ORIGIN  0x13u  // Pi   -> PSoC Set software origin.
#define PKT_NUDGE       0x14u  // Pi   -> PSoC General nudge in deg
#define PKT_RATE_BURST  0x15u  // Pi   -> PSoC Rate based nudge
#define PKT_FATAL_CLEAR 0x16u  // Pi   -> PSoC clear FATAL
#define PKT_PARAM_SAVE  0x17u  // Pi   -> PSoC persist current params to EEPROM
#define PKT_GCU_SET     0x18u  // Pi   -> PSoC write one MoVI GCU setting field
#define PKT_GCU_GET     0x19u  // Pi   -> PSoC read  one MoVI GCU setting field

// telemetry
#define PKT_TELEM_HOT   0x20u  // PSoC -> Pi
#define PKT_TELEM_POWER 0x21u  // PSoC -> Pi
#define PKT_TELEM_ENV   0x22u  // PSoC -> Pi
#define PKT_TELEM_LINK  0x23u  // PSoC -> Pi
#define PKT_TELEM_GPS   0x24u  // PSoC -> Pi
#define PKT_TELEM_BARO  0x25u  // PSoC -> Pi
#define PKT_TELEM_MAG   0x26u  // PSoC -> Pi
#define PKT_TELEM_CTRL  0x27u  // PSoC -> Pi control-loop telemetry, at the control rate
#define PKT_GCU_RESULT  0x28u  // PSoC -> Pi outcome of a PKT_GCU_SET / PKT_GCU_GET job
#define PKT_TELEM_ATT   0x29u  // PSoC -> Pi gimbal Euler + body rates (attr 22)
#define PKT_TELEM_DROP  0x2Au  // PSoC -> Pi centroid dropout statistics
#define PKT_PARAM_VALUE 0x34u  // PSoC -> Pi
    
#define PKT_ACK         0x30u  // PSoC -> Pi (consolidated; replaces STATE_ACK/CMD_ACK). 0x31 free.
    
// Incoming packet types from SBC
typedef struct {
    uint32_t t_ms;          // Pi monotonic ms
    int16_t  cx, cy;        // wire LSB: 0.01 mrad on PKT_CENTROID_C, 1 urad on PKT_CENTROID_F
    uint16_t cxerr, cyerr;  // one sigma stdev, 0.1 urad LSB, 0 = undef
} payload_centroid_t;

// Centroid wire LSB in mrad per count. The coarse stream keeps the wide 0.01 mrad
// LSB (+/-327 mrad range) for acquisition; the fine stream uses a 1 urad LSB
// (+/-32.77 mrad = +/-1.88 deg range) for closed-loop tracking resolution.
// Report section 4.2. Apply the fine LSB when the fine stream drives the loop.
#define CENTROID_C_LSB_MRAD   0.01f     // PKT_CENTROID_C: 0.01 mrad = 10 urad
#define CENTROID_F_LSB_MRAD   0.001f    // PKT_CENTROID_F: 1 urad

// ---------------------------------------------------------------------------
// Centroid dropout statistics (report section 13.4).
//
// WHY THIS LIVES IN THE ISR PATH, NOT IN THE CONTROL TICK: at 50-71 Hz the
// sensor is 2.5-3.5x faster than the 20 Hz control tick, so a tick-side counter
// sees only every third or fourth arrival and would report gap statistics that
// are an artifact of the tick period. Every arrival is counted here, in
// decode_centroid(), where none can be missed.
//
// A "dropout" is an inter-arrival gap longer than dropout_thresh_ms. The
// threshold is supplied by the caller (sbc_set_dropout_thresh) rather than
// hard-coded because the meaningful value is a multiple of the CURRENT stream
// period, and that period is about to change by 8x.
//
// Counters are episode-scoped: sbc_dropout_reset() is called on AUTO_TRACKING
// entry so each tracking episode reports its own statistics. This is the
// pre-coast baseline for the KF A/B -- collect it with the PID before changing
// the controller, or there is nothing to compare against.
// ---------------------------------------------------------------------------
#define SBC_DROP_BUCKETS  6u
// Fixed millisecond bucket edges, deliberately NOT scaled to the stream period:
// absolute duration is what the link budget and the coast design care about,
// and fixed edges stay comparable across the 8.6 Hz and 71 Hz runs.
//   [0] <50   [1] 50-100   [2] 100-250   [3] 250-500   [4] 500-1000   [5] >1000
typedef struct {
    uint32_t episode_ms;        // wall time since the last reset
    uint32_t samples;           // centroids received this episode
    uint16_t events;            // gaps exceeding the threshold
    uint16_t longest_ms;        // longest single gap, clamped 65535
    uint32_t total_dropout_ms;  // summed duration of all gaps over threshold
    uint16_t bucket[SBC_DROP_BUCKETS];
    uint16_t dt_ewma_ms_x16;    // smoothed inter-arrival, 1/16 ms LSB
    uint16_t thresh_ms;         // threshold in force
} sbc_dropout_t;

void     sbc_dropout_reset(uint8_t stream);
void     sbc_get_dropout(uint8_t stream, sbc_dropout_t *out);
void     sbc_set_dropout_thresh(uint8_t stream, uint16_t thresh_ms);
// Smoothed centroid inter-arrival period in ms. Returns 0 until at least two
// frames have arrived. This is what the auto stale-limit is derived from, so
// the age gate tracks the real stream rate instead of a compile-time guess.
uint16_t sbc_centroid_dt_ewma_ms(uint8_t stream);

#define SBC_STATE_REQ_LEN   1u     // single byte: state_t value
typedef struct {
    uint8_t requested_state;       // state_t value — SBC must use the same enum
} payload_state_req_t;

#define SBC_GPS_TARGET_LEN  12u    // 3x int32
typedef struct {
    int32_t lat_raw;               // /1e7 deg
    int32_t lon_raw;
    int32_t alt_mm;                // mm above MSL
} payload_gps_target_t;

#define SBC_NUDGE_LEN   4u
typedef struct {
    int16_t dpan_e4deg;    // int16 @ 1e-4 deg (1.75 urad LSB, +/-3.27 deg range)
    int16_t dtilt_e4deg;
} payload_nudge_t;

#define SBC_RATE_BURST_LEN 10u
typedef struct {
    float    pan;
    float    tilt;
    uint16_t duration_ms;
    // TODO: float ramp_ms — accel/decel ramp at start/end of burst (future)
} payload_rate_burst_t;

#define SBC_PARAM_LEN   5u
// Parameter IDs (report section 10.3). All carry a float value on the wire.
#define PARAM_TRACK_KP        0x01u
#define PARAM_TRACK_KI        0x02u
#define PARAM_TRACK_KD        0x03u
#define PARAM_TRACK_RATE_MAX  0x04u   // normalized rate clamp, e.g. 0.20
#define PARAM_TRACK_I_GATE    0x05u   // mrad (was compile-time TRACK_I_GATE_MRAD)
#define PARAM_CONTROL_PERIOD  0x06u   // ms   (float-encoded; was compile-time)
#define PARAM_STALE_LIMIT     0x07u   // ms   (age gate)
#define PARAM_LOSS_TIMEOUT    0x08u   // ms   (age gate; 0 = auto from observed rate)
#define PARAM_GIMBAL_K        0x09u   // mrad/s per unit, from T1. NO LONGER
                                      // informational: persisted, and the KF
                                      // control law divides by it.
// --- KF / coasting (report section 13) -------------------------------------
// Present on the wire from v4 so the SBC implements the param surface once.
// The KF itself lands in the day-2 commit; until then KF_* are stored and
// echoed but not yet read by the controller, and COAST_ENABLE gates the
// existing PID stale-hold zone (see app_control_tick).
#define PARAM_COAST_ENABLE    0x0Au   // 0 = stale -> command zero, 1 = coast
#define PARAM_COAST_MAX_MS    0x0Bu   // hard ceiling on any single coast, ms
#define PARAM_KF_SIGMA_A      0x0Cu   // disturbance accel PSD, mrad/s^2/sqrt(Hz)
#define PARAM_KF_TAU_C        0x0Du   // disturbance correlation time, s
#define PARAM_KF_GATE_NSIG    0x0Eu   // innovation gate, sigmas (0 = gate off)
#define PARAM_KF_SIGMA_TRIP   0x0Fu   // sqrt(P00) that trips AUTO_LOSS, mrad

typedef struct {
    uint8_t id;
    float value;
} payload_param_t;

#define SBC_SET_ORIGIN_LEN  0u

#define SBC_PARAM_GET_LEN     1u
typedef struct {
    uint8_t id;
} payload_param_get_t;

#define SBC_FATAL_CLEAR_LEN   0u

#define SBC_PARAM_SAVE_LEN    0u   // zero-payload command: persist params to EEPROM

#define SBC_ACK_LEN           3u
typedef struct {
    uint8_t in_reply_to;    // the PKT_* type being acknowledged
    uint8_t result;         // ACK_* code below
    uint8_t detail;         // actual state_t for a STATE_REQ; param id for a PARAM_SET; else 0
} payload_ack_t;

#define SBC_PARAM_VALUE_LEN   5u
typedef struct {
    uint8_t id;
    float value;
} payload_param_value_t;

// Consolidated ACK result codes (one enum for state changes and commands: they
// already shared OK/REJECTED/INVALID semantics). Carried in payload_ack_t.result.
#define ACK_OK            0x00u  // accepted
#define ACK_REJECTED      0x01u  // state-disallowed (bad state / FATAL latch active)
#define ACK_INVALID       0x02u  // unknown id, malformed payload, or non-requestable state
#define ACK_NO_TELEM      0x03u  // operation needs telemetry it doesn't have
#define ACK_FATAL_LATCHED 0x04u  // refused while ERROR_KILL / fatal latch active
#define ACK_BUSY          0x05u  // a GCU settings transaction is already in flight

// ---------------------------------------------------------------------------
// GCU settings access (PKT_GCU_SET / PKT_GCU_GET -> PKT_GCU_RESULT).
//
// Two-stage by design. A settings write is a JOB, not a set/get: HamFlyAPI runs
// a read-modify-write transaction over hundreds of ms and many UART round
// trips. The immediate PKT_ACK means "I took the job"; the later
// PKT_GCU_RESULT says what happened. See gcu_settings.h.
//
// The field is identified BY NAME (e.g. "Max Control Rate"), not by offset, so
// the attribute layout table lives in exactly one place -- HamFlyAPI. The Pi
// never needs offset/type tables, and adding a field later touches neither side.
// ---------------------------------------------------------------------------
#define SBC_GCU_FIELD_LEN   24u   // NUL-padded field name, not NUL-required
#define SBC_GCU_SET_LEN     31u   // u16 attr + 24 name + f32 value + u8 verify
#define SBC_GCU_GET_LEN     26u   // u16 attr + 24 name
#define SBC_GCU_RESULT_LEN  32u   // u16 attr + 24 name + f32 value + u8 status + u8 clamped

typedef struct {
    uint16_t attr;                       // e.g. 83
    char     field[SBC_GCU_FIELD_LEN];   // e.g. "Max Control Rate"
    float    value;
    uint8_t  verify;                     // 1 = read back and confirm after writing
} payload_gcu_set_t;

typedef struct {
    uint16_t attr;
    char     field[SBC_GCU_FIELD_LEN];
} payload_gcu_get_t;

// PKT_GCU_RESULT status. One code per distinct outcome, deliberately not folded
// into ok/fail: a refusal with no reason is the failure mode that has bitten
// this codebase repeatedly. Mirrors HamFlyAPI's own RMW/read state enums.
#define GCU_OK                0x00u  // completed (verified, if verify was set)
#define GCU_ERR_ARG           0x01u  // bad argument, refused before any I/O
#define GCU_ERR_UNKNOWN_FIELD 0x02u  // no such field under this attribute
#define GCU_ERR_NOT_WRITABLE  0x03u  // field exists but is not hardware-proven writable
#define GCU_ERR_RANGE         0x04u  // value was NaN/Inf
#define GCU_ERR_BUSY          0x05u  // gimbal request slot already claimed
#define GCU_ERR_NO_READ       0x06u  // initial read failed -> NOTHING was written
#define GCU_ERR_TOO_SHORT     0x07u  // reply too short for this field (stale table row)
#define GCU_ERR_TX            0x08u  // UART fault mid-frame. If this was a write, the
                                     // gimbal's value is INDETERMINATE -- re-read to settle
#define GCU_ERR_UNVERIFIED    0x09u  // write went out, but read-back did not confirm it
#define GCU_ERR_ABORTED       0x0Au  // torn down by a fatal/kill transition
#define GCU_ERR_INTERNAL      0x0Bu  // unmapped engine state (should never appear)


void     sbc_init(void);
void     sbc_on_rx_byte(uint8_t b);             // fed by isr_rx_sbc_Handler
void     sbc_on_uart_err_flags(uint8_t flags);  // fed by isr_rx_sbc_Handler
uint8_t  sbc_get_centroid(uint8_t stream, payload_centroid_t *out);  // 1 if a new frame arrived (consumes)
// Non-destructive read for the fixed-rate control tick: copies the newest sample
// and its arrival timestamp under one critical section WITHOUT clearing the fresh
// bit. Returns 1 iff a sample has ever arrived on this stream. The caller gates
// on sample age, not on freshness. See report section 5.2.
uint8_t  sbc_peek_centroid(uint8_t stream, payload_centroid_t *out, uint32_t *rx_ms);
uint32_t sbc_last_rx_ms(uint8_t stream);
uint32_t sbc_last_centroid_t_ms(uint8_t stream);  // the Pi's t_ms from the last decoded frame
uint16_t sbc_crc_errors(void);
uint16_t sbc_version_errors(void);
uint16_t sbc_uart_errors(void);
uint16_t sbc_unknown_magic(void);
uint32_t sbc_rx_pkt_count(void);
uint16_t sbc_last_centroid_dt_ms(uint8_t stream);
void     sbc_send_frame(uint8_t type, const uint8_t *payload, uint8_t len);
void     sbc_discard_centroid(uint8_t stream);

uint8_t sbc_get_state_req (payload_state_req_t  *out);  // 1 if a new request arrived
uint8_t sbc_get_gps_target(payload_gps_target_t *out);  // 1 if a new target arrived
// Consolidated ACK: in_reply_to = PKT_* being acknowledged, result = ACK_*,
// detail = actual state_t (STATE_REQ) / param id (PARAM_SET) / 0.
void    sbc_send_ack(uint8_t in_reply_to, uint8_t result, uint8_t detail);

uint8_t sbc_get_nudge     (payload_nudge_t *out);
uint8_t sbc_get_param     (payload_param_t *out);
uint8_t sbc_get_param_request(payload_param_get_t *out);  // 1 if a PKT_PARAM_GET arrived
uint8_t sbc_get_rate_burst(payload_rate_burst_t *out);
uint8_t sbc_get_set_origin(void);

uint8_t sbc_get_fatal_clear(void);
uint8_t sbc_get_param_save(void);   // 1 if a PKT_PARAM_SAVE arrived
void    sbc_send_param_value(uint8_t id, float value);

uint8_t sbc_get_gcu_set(payload_gcu_set_t *out);  // 1 if a PKT_GCU_SET arrived
uint8_t sbc_get_gcu_get(payload_gcu_get_t *out);  // 1 if a PKT_GCU_GET arrived
// `field` is a NUL-terminated C string; it is NUL-padded to SBC_GCU_FIELD_LEN
// on the wire. Truncated (not overflowed) if longer.
void    sbc_send_gcu_result(uint16_t attr, const char *field, float value,
                            uint8_t status, uint8_t was_clamped);

#endif /* SBC_COMMS_H */
/* [] END OF FILE */
