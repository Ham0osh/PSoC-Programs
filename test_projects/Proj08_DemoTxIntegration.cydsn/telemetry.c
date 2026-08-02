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
// Wall clock of the last attr-22 (attitude) reply. Written by telemetry_pump()
// below, read by telemetry_collect_att(): att_valid is sticky once the
// attribute has ever decoded, so freshness has to be tracked separately or a
// KF could propagate on a rate sample of unknown age.
static uint32_t s_att_last_ms        = 0u;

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
    out->ctrl_tx_err        = ctx->ctrl_tx_err;
    out->movi_attr_replies  = telemetry_attr_replies();
    out->movi_attr_timeouts = telemetry_attr_timeouts();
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

void telemetry_collect_att(const app_ctx_t *ctx, telem_att_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    if (!ctx->gimbal) return;
    hamfly_telemetry_t tel;
    hamfly_get_telemetry(ctx->gimbal, &tel);

    out->flags = (uint8_t)(tel.att_valid ? 0x01u : 0u);
    // att_valid is sticky once attr 22 has ever decoded, so it says nothing
    // about freshness. age_ms is the field to gate on: a KF must never
    // propagate on a rate sample it cannot date.
    uint32_t age = (s_att_last_ms != 0u) ? (g_tick_ms - s_att_last_ms) : 0xFFFFFFFFu;
    out->age_ms = (age > 0xFFFFu) ? 0xFFFFu : (uint16_t)age;

    out->pitch_c      = sat_i16(tel.att_pitch_deg      * 100.0f);
    out->yaw_c        = sat_i16(tel.att_yaw_deg        * 100.0f);
    out->roll_c       = sat_i16(tel.att_roll_deg       * 100.0f);
    out->roll_rate_c  = sat_i16(tel.att_roll_rate_dps  * 100.0f);
    out->pitch_rate_c = sat_i16(tel.att_pitch_rate_dps * 100.0f);
    out->yaw_rate_c   = sat_i16(tel.att_yaw_rate_dps   * 100.0f);
}

void telemetry_collect_drop(const app_ctx_t *ctx, telem_drop_t *out)
{
    memset(out, 0, sizeof *out);
    out->t_ms = g_tick_ms;

    sbc_dropout_t d;
    sbc_get_dropout(STREAM_COARSE, &d);
    out->episode_ms       = d.episode_ms;
    out->samples          = d.samples;
    out->events           = d.events;
    out->longest_ms       = d.longest_ms;
    out->total_dropout_ms = d.total_dropout_ms;
    for (uint8_t i = 0u; i < SBC_DROP_BUCKETS; i++) out->bucket[i] = d.bucket[i];
    out->dt_ewma_ms_x16   = d.dt_ewma_ms_x16;
    out->thresh_ms        = d.thresh_ms;

    out->coast_events     = ctx->coast_events;
    out->coast_total_ms   = ctx->coast_total_ms;
    out->coast_longest_ms = ctx->coast_longest_ms;
    out->kf_rejects       = ctx->kf_rejects;
    out->coast_enable     = ctx->coast_enable;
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
#define TELEM_LINK_LEN  43u   // was 39; +4 for attr-slot health (v4)
#define TELEM_CTRL_LEN  45u   // was 23; +22 for sigma / filter state (v4)
#define TELEM_POWER_LEN 14u
#define TELEM_ENV_LEN   10u
#define TELEM_GPS_LEN   28u
#define TELEM_BARO_LEN  11u
#define TELEM_MAG_LEN   13u
#define TELEM_ATT_LEN   19u
#define TELEM_DROP_LEN  47u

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
    memcpy(p, &l->movi_attr_replies,   2); p += 2;
    memcpy(p, &l->movi_attr_timeouts,  2); p += 2;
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
    // --- v4 -------------------------------------------------------------
    memcpy(q, &c->cxerr,         2); q += 2;
    memcpy(q, &c->cyerr,         2); q += 2;
    memcpy(q, &c->stale_eff_ms,  2); q += 2;
    memcpy(q, &c->kf_e_pan,      2); q += 2;
    memcpy(q, &c->kf_e_tilt,     2); q += 2;
    memcpy(q, &c->kf_v_pan,      2); q += 2;
    memcpy(q, &c->kf_v_tilt,     2); q += 2;
    memcpy(q, &c->kf_sig_pan,    2); q += 2;
    memcpy(q, &c->kf_sig_tilt,   2); q += 2;
    memcpy(q, &c->kf_nu_pan,     2); q += 2;
    memcpy(q, &c->kf_nu_tilt,    2); q += 2;
    return (uint8_t)(q - buf);  //  == TELEM_CTRL_LEN
}

static uint8_t encode_att(const telem_att_t *a, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &a->t_ms,         4); q += 4;
    *q++ = a->flags;
    memcpy(q, &a->pitch_c,      2); q += 2;
    memcpy(q, &a->yaw_c,        2); q += 2;
    memcpy(q, &a->roll_c,       2); q += 2;
    memcpy(q, &a->roll_rate_c,  2); q += 2;
    memcpy(q, &a->pitch_rate_c, 2); q += 2;
    memcpy(q, &a->yaw_rate_c,   2); q += 2;
    memcpy(q, &a->age_ms,       2); q += 2;
    return (uint8_t)(q - buf);  //  == TELEM_ATT_LEN
}

static uint8_t encode_drop(const telem_drop_t *d, uint8_t *buf)
{
    uint8_t *q = buf;
    memcpy(q, &d->t_ms,             4); q += 4;
    memcpy(q, &d->episode_ms,       4); q += 4;
    memcpy(q, &d->samples,          4); q += 4;
    memcpy(q, &d->events,           2); q += 2;
    memcpy(q, &d->longest_ms,       2); q += 2;
    memcpy(q, &d->total_dropout_ms, 4); q += 4;
    for (uint8_t i = 0u; i < 6u; i++) { memcpy(q, &d->bucket[i], 2); q += 2; }
    memcpy(q, &d->dt_ewma_ms_x16,   2); q += 2;
    memcpy(q, &d->thresh_ms,        2); q += 2;
    memcpy(q, &d->coast_events,     2); q += 2;
    memcpy(q, &d->coast_total_ms,   4); q += 4;
    memcpy(q, &d->coast_longest_ms, 2); q += 2;
    memcpy(q, &d->kf_rejects,       2); q += 2;
    *q++ = d->coast_enable;
    return (uint8_t)(q - buf);  //  == TELEM_DROP_LEN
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

    // --- v4 ----------------------------------------------------------------
    // Measurement sigma AS RECEIVED, unscaled and unfiltered: this is the raw
    // SBC claim about its own centroid quality, and the first thing to check is
    // whether it varies at all. Peek rather than consume -- the control tick
    // owns the freshness token.
    payload_centroid_t c;
    uint32_t rx_ms = 0u;
    if (sbc_peek_centroid(STREAM_COARSE, &c, &rx_ms)) {
        out->cxerr = c.cxerr;
        out->cyerr = c.cyerr;
    }
    out->stale_eff_ms = (ctx->stale_effective_ms > 0xFFFFu)
                      ? 0xFFFFu : (uint16_t)ctx->stale_effective_ms;

    // Filter state, 0.01 mrad / 0.01 mrad/s LSB to match cx/cy. Zero until the
    // day-2 controller writes them.
    out->kf_e_pan    = sat_i16(ctx->kf_e_pan    * 100.0f);
    out->kf_e_tilt   = sat_i16(ctx->kf_e_tilt   * 100.0f);
    out->kf_v_pan    = sat_i16(ctx->kf_v_pan    * 100.0f);
    out->kf_v_tilt   = sat_i16(ctx->kf_v_tilt   * 100.0f);
    out->kf_sig_pan  = sat_u16(ctx->kf_sig_pan  * 100.0f);
    out->kf_sig_tilt = sat_u16(ctx->kf_sig_tilt * 100.0f);
    out->kf_nu_pan   = sat_i16(ctx->kf_nu_pan   * 100.0f);
    out->kf_nu_tilt  = sat_i16(ctx->kf_nu_tilt  * 100.0f);
}

void telemetry_send_att_sbc(const app_ctx_t *ctx)
{
    telem_att_t a;
    telemetry_collect_att(ctx, &a);
    uint8_t buf[TELEM_ATT_LEN];
    uint8_t n = encode_att(&a, buf);
    sbc_send_frame(PKT_TELEM_ATT, buf, n);
}

void telemetry_send_drop_sbc(const app_ctx_t *ctx)
{
    telem_drop_t d;
    telemetry_collect_drop(ctx, &d);
    uint8_t buf[TELEM_DROP_LEN];
    uint8_t n = encode_drop(&d, buf);
    sbc_send_frame(PKT_TELEM_DROP, buf, n);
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

// %==========================================================================%
// %              MoVI attribute request scheduling (shared slot)             %
// %==========================================================================%
// THE BUG THIS REPLACES, because it will be tempting to "simplify" back:
//
// hamfly_gimbal_t has exactly ONE outstanding-request slot. Since the settings
// submodule landed, hamfly_request_busy() means "claimed from the moment a
// request is sent until the consumer calls hamfly_request_release()" -- it is
// deliberately NOT `pending_attr && !pending_ready`. The settings engines were
// written to that contract and release on their terminal states.
//
// This function was not. It called hamfly_request_attr(), never consumed
// pending_ready, never released, and left pending_sent_ms at 0 (the library
// documents that the CALLER stamps it, so nothing else could time it out
// either). The result: the first attribute request of the session claimed the
// slot permanently, this function returned at the busy check forever, and every
// request-only attribute stayed empty for the rest of the run. BARO and MAG are
// request-only, so they were the visible casualties; SYSSTAT and GPS survived
// only because the gimbal also pushes them unsolicited and hamfly_pump()
// decodes any attribute that arrives. gcu_settings.h documents this exact leak
// as the hazard to avoid -- the GCU path defends against it, this one did not.
//
// Rules now: we own the slot only between request and release, we always
// release (on reply OR on timeout), and we never issue while anyone owns it.
// ---------------------------------------------------------------------------

// Attribute 22 is gimbal Euler + body rates. HamFlyAPI decodes it
// (hamfly_decode_attitude, case 22u in hamfly_pump) but does not export a name
// for the id, so define one locally rather than scattering a bare 22.
#ifndef HAMFLY_ATTR_ATTITUDE
#define HAMFLY_ATTR_ATTITUDE  22u
#endif

// A reply that has not arrived in this long is treated as lost and the slot is
// released. Sized well above a QX round trip at the control cadence but far
// below anything a human would notice: the cost of being wrong is one skipped
// sample, whereas the cost of never timing out is the bug described above.
#define ATTR_REPLY_TIMEOUT_MS  300u

typedef struct {
    uint16_t attr_id;
    uint32_t period_ms;
    uint32_t last_request_ms;
} attr_sched_t;

static attr_sched_t s_attrs[] = {
    //  ATTITUDE first and fast: it is the rate channel the KF propagates on,
    //  and unlike the rest it is a control-relevant signal rather than
    //  housekeeping. 200 ms is 5 Hz -- enough to characterise the channel and
    //  verify its (currently unconfirmed) scaling without crowding the control
    //  stream on the MoVI UART.
    { HAMFLY_ATTR_ATTITUDE, 200u, 0u },  //  ATT: Euler + body rates
    { HAMFLY_ATTR_SYSSTAT, 5000u, 0u },  //  POWER + ENV
    { HAMFLY_ATTR_GPS,     5000u, 0u },  //  GPS
    { HAMFLY_ATTR_BARO,    5000u, 0u },  //  BARO
    { HAMFLY_ATTR_MAG,     5000u, 0u },  //  MAG
};
#define N_ATTRS (sizeof s_attrs / sizeof s_attrs[0])

// Slot ownership, owned by this module only.
static uint8_t  s_attr_inflight  = 0u;   // 1 = WE hold the shared slot
static uint32_t s_attr_sent_ms   = 0u;
static uint16_t s_attr_replies   = 0u;   // replies consumed
static uint16_t s_attr_timeouts  = 0u;   // requests abandoned (no reply)
static uint16_t s_attr_tx_err    = 0u;   // hamfly_request_attr() refusals

uint16_t telemetry_attr_replies(void)  { return s_attr_replies;  }
uint16_t telemetry_attr_timeouts(void) { return s_attr_timeouts; }

void telemetry_pump(app_ctx_t *ctx)
{
    if (!ctx->gimbal || N_ATTRS == 0u) return;
    uint32_t now = g_tick_ms;

    // --- 1. Service a request we already own ------------------------------
    if (s_attr_inflight) {
        if (!hamfly_request_busy(ctx->gimbal)) {
            // Someone else released it underneath us (the fatal/kill abort
            // path does this). Drop our claim and re-arm cleanly.
            s_attr_inflight = 0u;
        } else if (ctx->gimbal->pending_ready) {
            // The reply landed. hamfly_pump() has ALREADY decoded it into
            // hamfly_telemetry_t via the attribute switch -- the payload in the
            // pending slot is only needed by callers that want raw bytes. So
            // there is nothing to copy here; just note it and let the slot go.
            if (ctx->gimbal->pending_response_attr == HAMFLY_ATTR_ATTITUDE)
                s_att_last_ms = now;
            if (s_attr_replies < 0xFFFFu) s_attr_replies++;
            hamfly_request_release(ctx->gimbal);
            s_attr_inflight = 0u;
        } else if ((now - s_attr_sent_ms) >= ATTR_REPLY_TIMEOUT_MS) {
            // No reply. Release anyway: holding the slot for an attribute this
            // gimbal does not answer would starve every other attribute AND
            // every GCU settings transaction.
            if (s_attr_timeouts < 0xFFFFu) s_attr_timeouts++;
            hamfly_request_release(ctx->gimbal);
            s_attr_inflight = 0u;
        }
        return;   // one request in flight at a time, always
    }

    // --- 2. Yield to anyone else holding the slot -------------------------
    if (hamfly_request_busy(ctx->gimbal)) return;   // GCU settings transaction
    // Yield to the control packet: never interleave with the control TX.
    if (now - ctx->last_tx_ms < 5u) return;

    // --- 3. Pick the most overdue attribute -------------------------------
    // Strict > on the tiebreak, not >=. With >=, equal ages resolved to the
    // LAST index, so at boot (all last_request_ms == 0, all ages equal) the
    // sweep started from the end of the table. Deterministic order from index 0
    // is what makes "which attribute got the one request" answerable.
    size_t   chosen = (size_t)-1;
    uint32_t worst_overdue = 0u;
    for (size_t i = 0u; i < N_ATTRS; i++) {
        uint32_t age = now - s_attrs[i].last_request_ms;
        if (age >= s_attrs[i].period_ms && age > worst_overdue) {
            worst_overdue = age;
            chosen = i;
        }
    }
    if (chosen == (size_t)-1) return;

    // --- 4. Issue, and only claim the slot if it actually went out ---------
    // The return value used to be discarded while last_request_ms was updated
    // regardless, so a refused request looked exactly like a served one.
    hamfly_result_t rc = hamfly_request_attr(ctx->gimbal, s_attrs[chosen].attr_id);
    s_attrs[chosen].last_request_ms = now;
    if (rc != HAMFLY_OK) {
        if (s_attr_tx_err < 0xFFFFu) s_attr_tx_err++;
        // hamfly_request_attr() sets pending_attr before it can fail on a UART
        // error, so the slot may be claimed even on the error path. Release it
        // rather than assume; releasing an unclaimed slot is a no-op.
        hamfly_request_release(ctx->gimbal);
        return;
    }
    // The library documents pending_sent_ms as the caller's to stamp. Stamp it:
    // it is what makes the request timeout-able by anyone, including us.
    ctx->gimbal->pending_sent_ms = now;
    s_attr_sent_ms  = now;
    s_attr_inflight = 1u;
}

// %==========================================================================%
// %                        COLD telemetry scheduling                         %
// %==========================================================================%
// One packet per slot, most-overdue-first. See the tier note in telemetry.h.
typedef void (*cold_send_fn)(const app_ctx_t *);

typedef struct {
    cold_send_fn send;
    uint32_t     period_ms;
    uint32_t     last_sent_ms;
} cold_sched_t;

static cold_sched_t s_cold[] = {
    //  ATT is cold by tier (it is not in the control path) but fast by period:
    //  the KF wants the rate channel, and 5 Hz is enough to characterise it.
    { telemetry_send_att_sbc,    200u, 0u },
    { telemetry_send_drop_sbc,  1000u, 0u },
    { telemetry_send_link_sbc,  1000u, 0u },
    { telemetry_send_power_sbc, 5000u, 0u },
    { telemetry_send_env_sbc,   5000u, 0u },
    { telemetry_send_gps_sbc,   5000u, 0u },
    { telemetry_send_baro_sbc,  5000u, 0u },
    { telemetry_send_mag_sbc,   5000u, 0u },
};
#define N_COLD (sizeof s_cold / sizeof s_cold[0])

void telemetry_cold_tick(app_ctx_t *ctx)
{
    static uint32_t last_slot_ms = 0u;
    uint32_t now = g_tick_ms;
    if (now - last_slot_ms < TELEM_COLD_SLOT_MS) return;

    size_t   chosen = (size_t)-1;
    uint32_t worst_overdue = 0u;
    for (size_t i = 0u; i < N_COLD; i++) {
        uint32_t age = now - s_cold[i].last_sent_ms;
        if (age >= s_cold[i].period_ms && age > worst_overdue) {
            worst_overdue = age;
            chosen = i;
        }
    }
    if (chosen == (size_t)-1) return;   // nothing due: do not consume the slot

    last_slot_ms = now;
    s_cold[chosen].last_sent_ms = now;
    s_cold[chosen].send(ctx);
}

/* [] END OF FILE */
