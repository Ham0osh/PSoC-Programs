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
#include "hamfly_core_gimbal.h"
#include "telemetry.h"
#include "sbc_comms.h"
#include "hamfly.h"

#include <string.h>
#include <project.h>

extern volatile uint32_t g_tick_ms;

// Movi Link freshness:
static uint32_t s_movi_last_valid_ms = 0u;
static uint16_t s_movi_invalid_count = 0u;
static uint16_t s_movi_ctrl_tx       = 0u;

// Quaternion encoding helper
static int16_t sat_i16(float f)
{
    if (f >=  32767.0f) return  32767;
    if (f <= -32768.0f) return -32768;
    // Round-to-nearest, not truncate-toward-zero: truncation adds a half-LSB
    // bias and an artificial dead zone at low scales (report section 4.1).
    return (int16_t)(f + (f >= 0.0f ? 0.5f : -0.5f));
}
// Helper for unsigned ints and avoid rollovers.
static uint32_t sat_u32(float f)
{
    if (f <= 0.0f)          return 0u;
    if (f >= 4294967295.0f) return 0xFFFFFFFFu;
    return (uint32_t)f;
}
static uint16_t sat_u16(float f)
{
    if (f <= 0.0f)          return 0u;
    if (f >= 65535.0f)      return 0xFFFFu;
    return (uint16_t)f;
}

// Helpers: Collectors
void telemetry_collect_hot(const app_ctx_t *ctx, telem_hot_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms  = g_tick_ms;
    out->state = (uint8_t)ctx->state;

    if (!ctx->gimbal) return;

    const hamfly_control_t *ctl = &ctx->gimbal->ctl;
    out->ctrl_mode_pan  = (uint8_t)ctl->pan_mode;
    out->ctrl_mode_tilt = (uint8_t)ctl->tilt_mode;
    out->ctrl_mode_roll = (uint8_t)ctl->roll_mode;
    out->flags = (uint8_t)(
        (ctx->fatal_latched ? HOT_FLAG_FATAL_LATCHED : 0u) |  // Is fatal?
        (ctx->origin_set    ? HOT_FLAG_ORIGIN_SET    : 0u) |  // Soft origin set?
        (ctx->nudge_hold    ? HOT_FLAG_NUDGE_HOLD    : 0u)    // Active nudging?
    );
    out->kill           = ctl->kill;
    // The EXACT int16 words the last hamfly_send_control() put on the QX277
    // wire, not a re-scaling of the float. Same scale 32767 as before (report
    // section 4.1), but asking the library removes a second implementation of
    // its rounding and clamping that could silently drift from the real one --
    // and it just did drift: v2 added a +/-1.0 clamp in the send path.
    hamfly_get_control_wire_i16(ctx->gimbal, &out->input_pan,
                                &out->input_tilt, &out->input_roll);

    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->gimbal_status1 = tel.gimbal_status1;
    out->gimbal_status2 = tel.gimbal_status2;
    out->q_i = sat_i16(tel.gimbal_i * 32767.0f);
    out->q_j = sat_i16(tel.gimbal_j * 32767.0f);
    out->q_k = sat_i16(tel.gimbal_k * 32767.0f);
    out->q_r = sat_i16(tel.gimbal_r * 32767.0f);
}

void telemetry_collect_link(const app_ctx_t *ctx, telem_link_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms                = g_tick_ms;
    out->crc_fail            = sbc_crc_errors();
    out->ver_err             = sbc_version_errors();
    out->uart_err            = sbc_uart_errors();
    out->unknown_magic       = sbc_unknown_magic();
    out->rx_pkt_count        = sbc_rx_pkt_count();
    out->last_centroid_dt_ms = sbc_last_centroid_dt_ms(STREAM_COARSE);
    uint32_t age = g_tick_ms - s_movi_last_valid_ms;
    out->movi_telem_age_ms   = (age > 0xFFFFu)
                             ? 0xFFFFu
                             : (uint16_t)age;
    out->movi_invalid_count  = s_movi_invalid_count;
    out->movi_ctrl_tx        = s_movi_ctrl_tx;
    // End-to-end sensor latency: MCU rx time minus the Pi's t_ms on the last
    // coarse centroid. The constant offset is uninteresting; its variance is the
    // latency jitter (report section 12). Zero until a centroid has arrived.
    if (sbc_last_rx_ms(STREAM_COARSE) != 0u)
        out->sensor_latency_ms = (int32_t)(sbc_last_rx_ms(STREAM_COARSE)
                                         - sbc_last_centroid_t_ms(STREAM_COARSE));
    else
        out->sensor_latency_ms = 0;

    // MoVI-side link health. Everything above describes the SBC link; these
    // describe the gimbal link, which was previously invisible in the log.
    out->ctrl_tx_err = ctx->ctrl_tx_err;
    if (ctx->gimbal) {
        hamfly_statistics_t st;
        hamfly_get_statistics(ctx->gimbal, &st);
        out->movi_rx_packets     = st.rx_packets;
        // Clamp the two 32-bit counters into 16 bits rather than truncating:
        // a saturated 65535 reads as "many" instead of wrapping to a small
        // number that looks healthy.
        out->movi_rx_bad_csum    = (st.rx_bad_checksum > 0xFFFFu)
                                 ? 0xFFFFu : (uint16_t)st.rx_bad_checksum;
        out->movi_rxbuf_drops    = st.rxbuf_drops;
        out->movi_uart_err_flags = st.uart_err_flags;
    }
}

void telemetry_collect_power(const app_ctx_t *ctx, telem_power_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->vbat_left_mv    = sat_u16(tel.battery_left_v  * 1000.0f);
    out->vbat_right_mv   = sat_u16(tel.battery_right_v * 1000.0f);
    out->sysstat_batt_mv = sat_u16(tel.sysstat_batt_v  * 1000.0f);
    out->sysstat_batt_ma = sat_i16(tel.sysstat_batt_a  * 1000.0f);
    out->sysstat_cpu_pct = tel.sysstat_cpu_pct;

    //  TODO: wire DieTemp component if/when added to TopDesign.
    out->mcu_temp_c = 0;
}

void telemetry_collect_env(const app_ctx_t *ctx, telem_env_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->sysstat_temp_c10  = sat_i16(tel.sysstat_temp_c     * 10.0f);
    out->sysstat_press_Pa  = sat_u32(tel.sysstat_pressure_mb * 100.0f);
}

void telemetry_collect_gps(const app_ctx_t *ctx, telem_gps_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->flags   = (uint8_t)((tel.gps_valid  ? 0x01u : 0u)
                           | (tel.gps_locked ? 0x02u : 0u));
    out->sats    = tel.sysstat_gps_sats;   //  comes from SYSSTAT, not GPS attr
    out->raw_lat = tel.gps_raw_lat;
    out->raw_lon = tel.gps_raw_lon;
    out->raw_alt = tel.gps_raw_alt;
    out->raw_spd = tel.gps_raw_spd;
    out->raw_hdg = tel.gps_raw_hdg;
    out->hacc    = tel.gps_raw_hacc;
    out->vacc    = tel.gps_raw_vacc;
    out->sacc    = tel.gps_raw_sacc;
}

void telemetry_collect_baro(const app_ctx_t *ctx, telem_baro_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->flags   = (uint8_t)(tel.baro_valid ? 0x01u : 0u);
    out->alt_dm  = (int32_t)(tel.baro_alt_m * 10.0f);  //  saturate not needed: alt range fits int32 easily
    out->roc_cms = sat_i16(tel.baro_roc_ms * 100.0f);
}

void telemetry_collect_mag(const app_ctx_t *ctx, telem_mag_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->flags    = (uint8_t)(tel.mag_valid ? 0x01u : 0u);
    out->x_raw    = sat_i16(tel.mag_x          * 1000.0f);
    out->y_raw    = sat_i16(tel.mag_y          * 1000.0f);
    out->z_raw    = sat_i16(tel.mag_z          * 1000.0f);
    out->decl_raw = sat_i16(tel.mag_declination * 10.0f);
}

void telemetry_observe_movi(const app_ctx_t *ctx)
{
    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);
    if (tel.valid) {
        s_movi_last_valid_ms = g_tick_ms;
    } else if (s_movi_invalid_count < 0xFFFFu) {
        s_movi_invalid_count++;
    }
}

// Hook called from main.c immediately after hamfly_send_control.
void telemetry_note_ctrl_tx(void)
{
    if (s_movi_ctrl_tx < 0xFFFFu) s_movi_ctrl_tx++;
}

// Packet encoders on the SBC wire
#define TELEM_HOT_LEN   26u
#define TELEM_LINK_LEN  39u   // was 28; +11 for MoVI-side link health
#define TELEM_CTRL_LEN  23u
#define TELEM_POWER_LEN 14u
#define TELEM_ENV_LEN   10u
#define TELEM_GPS_LEN   28u
#define TELEM_BARO_LEN  11u
#define TELEM_MAG_LEN   13u

static uint8_t encode_hot(const telem_hot_t *h, uint8_t *buf)
{
    uint8_t *p = buf;
    memcpy(p, &h->t_ms,         4); p += 4;
    *p++ = h->state;
    *p++ = h->ctrl_mode_pan;
    *p++ = h->ctrl_mode_tilt;
    *p++ = h->ctrl_mode_roll;
    *p++ = h->flags;
    *p++ = h->kill;
    memcpy(p, &h->input_pan,    2); p += 2;
    memcpy(p, &h->input_tilt,   2); p += 2;
    memcpy(p, &h->input_roll,   2); p += 2;
    *p++ = h->gimbal_status1;
    *p++ = h->gimbal_status2;
    memcpy(p, &h->q_i,          2); p += 2;
    memcpy(p, &h->q_j,          2); p += 2;
    memcpy(p, &h->q_k,          2); p += 2;
    memcpy(p, &h->q_r,          2); p += 2;
    return (uint8_t)(p - buf);  //  == TELEM_HOT_LEN
}

static uint8_t encode_link(const telem_link_t *l, uint8_t *buf)
{
    uint8_t *p = buf;
    memcpy(p, &l->t_ms,                4); p += 4;
    memcpy(p, &l->crc_fail,            2); p += 2;
    memcpy(p, &l->ver_err,             2); p += 2;
    memcpy(p, &l->uart_err,            2); p += 2;
    memcpy(p, &l->unknown_magic,       2); p += 2;
    memcpy(p, &l->rx_pkt_count,        4); p += 4;
    memcpy(p, &l->last_centroid_dt_ms, 2); p += 2;
    memcpy(p, &l->movi_telem_age_ms,   2); p += 2;
    memcpy(p, &l->movi_invalid_count,  2); p += 2;
    memcpy(p, &l->movi_ctrl_tx,        2); p += 2;
    memcpy(p, &l->sensor_latency_ms,   4); p += 4;
    memcpy(p, &l->movi_rx_packets,     4); p += 4;
    memcpy(p, &l->movi_rx_bad_csum,    2); p += 2;
    memcpy(p, &l->movi_rxbuf_drops,    2); p += 2;
    memcpy(p, &l->movi_uart_err_flags, 1); p += 1;
    memcpy(p, &l->ctrl_tx_err,         2); p += 2;
    return (uint8_t)(p - buf);  //  == TELEM_LINK_LEN
}

static uint8_t encode_power(const telem_power_t *p, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &p->t_ms,            4); q += 4;
    memcpy(q, &p->vbat_left_mv,    2); q += 2;
    memcpy(q, &p->vbat_right_mv,   2); q += 2;
    memcpy(q, &p->sysstat_batt_mv, 2); q += 2;
    memcpy(q, &p->sysstat_batt_ma, 2); q += 2;
    *q++ = p->sysstat_cpu_pct;
    *q++ = (uint8_t)p->mcu_temp_c;
    return (uint8_t)(q - buf);  //  == TELEM_POWER_LEN
}

static uint8_t encode_env(const telem_env_t *e, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &e->t_ms,             4); q += 4;
    memcpy(q, &e->sysstat_temp_c10, 2); q += 2;
    memcpy(q, &e->sysstat_press_Pa, 4); q += 4;
    return (uint8_t)(q - buf);  //  == TELEM_ENV_LEN
}

static uint8_t encode_gps(const telem_gps_t *g, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &g->t_ms,    4); q += 4;
    *q++ = g->flags;
    *q++ = g->sats;
    memcpy(q, &g->raw_lat, 4); q += 4;
    memcpy(q, &g->raw_lon, 4); q += 4;
    memcpy(q, &g->raw_alt, 4); q += 4;
    memcpy(q, &g->raw_spd, 2); q += 2;
    memcpy(q, &g->raw_hdg, 2); q += 2;
    memcpy(q, &g->hacc,    2); q += 2;
    memcpy(q, &g->vacc,    2); q += 2;
    memcpy(q, &g->sacc,    2); q += 2;
    return (uint8_t)(q - buf);  //  == TELEM_GPS_LEN
}

static uint8_t encode_baro(const telem_baro_t *b, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &b->t_ms,    4); q += 4;
    *q++ = b->flags;
    memcpy(q, &b->alt_dm,  4); q += 4;
    memcpy(q, &b->roc_cms, 2); q += 2;
    return (uint8_t)(q - buf);  //  == TELEM_BARO_LEN
}

static uint8_t encode_mag(const telem_mag_t *m, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &m->t_ms,     4); q += 4;
    *q++ = m->flags;
    memcpy(q, &m->x_raw,    2); q += 2;
    memcpy(q, &m->y_raw,    2); q += 2;
    memcpy(q, &m->z_raw,    2); q += 2;
    memcpy(q, &m->decl_raw, 2); q += 2;
    return (uint8_t)(q - buf);  //  == TELEM_MAG_LEN
}

static uint8_t encode_ctrl(const telem_ctrl_t *c, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &c->t_ms,          4); q += 4;
    memcpy(q, &c->seq,           2); q += 2;
    memcpy(q, &c->cx,            2); q += 2;
    memcpy(q, &c->cy,            2); q += 2;
    memcpy(q, &c->sample_age_ms, 2); q += 2;
    memcpy(q, &c->dt_us,         2); q += 2;
    memcpy(q, &c->u_pan,         2); q += 2;
    memcpy(q, &c->u_tilt,        2); q += 2;
    memcpy(q, &c->i_pan,         2); q += 2;
    memcpy(q, &c->i_tilt,        2); q += 2;
    *q++ = c->flags;
    return (uint8_t)(q - buf);  //  == TELEM_CTRL_LEN
}

// Packet senders -- These are what the code publicly calls!
void telemetry_send_hot_sbc(const app_ctx_t *ctx)
{
    telem_hot_t h;
    telemetry_collect_hot(ctx, &h);
    uint8_t buf[TELEM_HOT_LEN];
    uint8_t n = encode_hot(&h, buf);
    sbc_send_frame(PKT_TELEM_HOT, buf, n);
}

void telemetry_send_link_sbc(const app_ctx_t *ctx)
{
    telem_link_t l;
    telemetry_collect_link(ctx, &l);
    uint8_t buf[TELEM_LINK_LEN];
    uint8_t n = encode_link(&l, buf);
    sbc_send_frame(PKT_TELEM_LINK, buf, n);
}

void telemetry_send_power_sbc(const app_ctx_t *ctx)
{
    telem_power_t p;
    telemetry_collect_power(ctx, &p);
    uint8_t buf[TELEM_POWER_LEN];
    uint8_t n = encode_power(&p, buf);
    sbc_send_frame(PKT_TELEM_POWER, buf, n);
}

void telemetry_send_env_sbc(const app_ctx_t *ctx)
{
    telem_env_t e;
    telemetry_collect_env(ctx, &e);
    uint8_t buf[TELEM_ENV_LEN];
    uint8_t n = encode_env(&e, buf);
    sbc_send_frame(PKT_TELEM_ENV, buf, n);
}

void telemetry_send_gps_sbc(const app_ctx_t *ctx)
{
    telem_gps_t g;
    telemetry_collect_gps(ctx, &g);
    uint8_t buf[TELEM_GPS_LEN];
    uint8_t n = encode_gps(&g, buf);
    sbc_send_frame(PKT_TELEM_GPS, buf, n);
}

void telemetry_send_baro_sbc(const app_ctx_t *ctx)
{
    telem_baro_t b;
    telemetry_collect_baro(ctx, &b);
    uint8_t buf[TELEM_BARO_LEN];
    uint8_t n = encode_baro(&b, buf);
    sbc_send_frame(PKT_TELEM_BARO, buf, n);
}

void telemetry_send_mag_sbc(const app_ctx_t *ctx)
{
    telem_mag_t m;
    telemetry_collect_mag(ctx, &m);
    uint8_t buf[TELEM_MAG_LEN];
    uint8_t n = encode_mag(&m, buf);
    sbc_send_frame(PKT_TELEM_MAG, buf, n);
}

void telemetry_collect_ctrl(const app_ctx_t *ctx, telem_ctrl_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms          = g_tick_ms;
    out->seq           = ctx->track_seq;
    out->cx            = ctx->track_cx_last;
    out->cy            = ctx->track_cy_last;
    out->sample_age_ms = ctx->track_sample_age_ms;
    // dt this tick (control period) in microseconds, clamped to the field.
    uint32_t dt_us = ctx->control_period_ms * 1000u;
    out->dt_us         = (dt_us > 0xFFFFu) ? 0xFFFFu : (uint16_t)dt_us;
    // Commands and integrator contribution at the QX wire scale (int16 @ 32767).
    out->u_pan  = sat_i16(ctx->track_pan_cmd  * 32767.0f);
    out->u_tilt = sat_i16(ctx->track_tilt_cmd * 32767.0f);
    out->i_pan  = sat_i16(ctx->track_ki * ctx->track_i_pan  * 32767.0f);
    out->i_tilt = sat_i16(ctx->track_ki * ctx->track_i_tilt * 32767.0f);
    out->flags  = ctx->track_flags;
}

void telemetry_send_ctrl_sbc(const app_ctx_t *ctx)
{
    // Control-rate telemetry only exists while the loop is closed.
    if (ctx->state != AUTO_TRACKING) return;
    telem_ctrl_t c;
    telemetry_collect_ctrl(ctx, &c);
    uint8_t buf[TELEM_CTRL_LEN];
    uint8_t n = encode_ctrl(&c, buf);
    sbc_send_frame(PKT_TELEM_CTRL, buf, n);
}

// Gimbal sensor attribultes and request scheduling
typedef struct {
    uint16_t attr_id;           // HAMFLY_ATTR_SYSSTAT, etc.
    uint32_t period_ms;         // Should all be uniform
    uint32_t last_request_ms;   // Tiebreaker
} attr_sched_t;

static attr_sched_t s_attrs[] = {
    { HAMFLY_ATTR_SYSSTAT, 5000u, 0u },  //  POWER + ENV
    { HAMFLY_ATTR_GPS,     5000u, 0u },  //  GPS
    { HAMFLY_ATTR_BARO,    5000u, 0u },  //  BARO
    { HAMFLY_ATTR_MAG,     5000u, 0u },  //  MAG
    //  ... examples (magnetometer! IMU? etc).
};
#define N_ATTRS (sizeof s_attrs / sizeof s_attrs[0])

void telemetry_pump(app_ctx_t *ctx)
{
    // Do a HamflyAttr request if on schedule and no control in process.
    // Early check if gimbal exists, and there are attrs to grab
    if (!ctx->gimbal || N_ATTRS == 0u) return;
    // One request at a time, dont cut off a settings command with telemetry!
    if (hamfly_request_busy(ctx->gimbal)) return;
    // Yield to control packet being sent to Movi
    if (g_tick_ms - ctx->last_tx_ms < 5u) return;

    uint32_t now = g_tick_ms;
    // Pick the oldest telemetry getter.
    size_t   chosen = (size_t)-1;
    uint32_t worst_overdue = 0u;
    for (size_t i = 0u; i < N_ATTRS; i++) {
        uint32_t age = now - s_attrs[i].last_request_ms;
        if (age >= s_attrs[i].period_ms && age >= worst_overdue) {
            worst_overdue = age;
            chosen = i;
        }
    }
    if (chosen == (size_t)-1) return;  // No attr passed its period.
    
    (void)hamfly_request_attr(ctx->gimbal, s_attrs[chosen].attr_id);
    s_attrs[chosen].last_request_ms = now;
}

/* [] END OF FILE */
