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
 * Struct init for state machine chared context.
*/

#include "app_ctx.h"
#include "psoc_eeprom.h"
#include <string.h>
#include <stddef.h>

void app_ctx_init(app_ctx_t *ctx)
{
    memset(ctx, 0, sizeof *ctx);
    ctx->diag_active   = 1u;
    // State context
    ctx->state         = STBY_DEFER;  // boot to defer
    ctx->prev_leaf     = STBY_DEFER;  // boot to defer
    // Orientation context
    ctx->hold_mode = HAMFLY_RATE;
    ctx->origin_set      = 1u;  // Origin initially 0,0.
    ctx->gps_target_set  = 0u;  // TODO: Refactor shared app_ctx and debloat gps params.
    ctx->gps_new_target  = 0u;
    ctx->gps_settled     = 0u;
    // Manual control context (for rate burst)
    ctx->rate_burst_active   = 0u;
    ctx->rate_burst_pan      = 0.0f;
    ctx->rate_burst_tilt     = 0.0f;
    ctx->rate_burst_start_ms = 0u;
    ctx->rate_burst_dur_ms   = 0u;
    // Tracking context
    ctx->track_kp        = TRACK_KP_DEFAULT;
    ctx->track_ki        = TRACK_KI_DEFAULT;
    ctx->track_kd        = TRACK_KD_DEFAULT;
    ctx->track_rate_max  = TRACK_RATE_MAX_DEFAULT;
    // Runtime-tunable params, seeded from the compile-time defaults.
    ctx->track_i_gate_mrad = TRACK_I_GATE_MRAD;
    ctx->control_period_ms = CONTROL_PERIOD_MS;
    ctx->stale_limit_ms    = STALE_LIMIT_MS;
    ctx->loss_timeout_ms   = TRACKING_LOSS_TIMEOUT_MS;
    ctx->gimbal_k_mrad_s   = 0.0f;   // unmeasured until experiment T1
    ctx->track_i_pan     = 0.0f;
    ctx->track_i_tilt    = 0.0f;
    ctx->track_cx_last   = 0;
    ctx->track_cy_last   = 0;
    ctx->track_pan_cmd   = 0.0f;
    ctx->track_tilt_cmd  = 0.0f;
    ctx->track_de_pan    = 0.0f;
    ctx->track_de_tilt   = 0.0f;
    ctx->track_dt        = 0.0f;
}

// CRC-16-CCITT (poly 0x1021, init 0xFFFF) over the nv_params_t bytes preceding
// the crc16 field. Small and self-contained; not shared with the CRC8 wire table.
static uint16_t nv_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    for (uint16_t i = 0u; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)p[i] << 8);
        for (uint8_t b = 0u; b < 8u; b++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                                  : (uint16_t)(crc << 1);
    }
    return crc;
}

uint8_t app_params_load(app_ctx_t *ctx)
{
    nv_params_t nv;
    if (!psoc_eeprom_read_blob(PSOC_EEPROM_ROW_NV_PARAMS, &nv, sizeof nv)) return 0u;
    if (nv.magic   != NV_PARAMS_MAGIC)             return 0u;  // foreign/blank block
    if (nv.version != NV_PARAMS_VERSION)           return 0u;  // layout changed
    if (nv.len     != (uint16_t)sizeof(nv_params_t)) return 0u;
    if (nv_crc16((const uint8_t *)&nv, (uint16_t)offsetof(nv_params_t, crc16)) != nv.crc16)
        return 0u;  // corrupt

    ctx->track_kp          = nv.track_kp;
    ctx->track_ki          = nv.track_ki;
    ctx->track_kd          = nv.track_kd;
    ctx->track_rate_max    = nv.track_rate_max;
    ctx->track_i_gate_mrad = nv.i_gate_mrad;
    ctx->origin_pan_deg    = nv.origin_pan_deg;
    ctx->origin_tilt_deg   = nv.origin_tilt_deg;
    ctx->origin_set        = nv.origin_set;
    return 1u;
}

uint8_t app_params_save(const app_ctx_t *ctx)
{
    nv_params_t nv;
    memset(&nv, 0, sizeof nv);
    nv.magic          = NV_PARAMS_MAGIC;
    nv.version        = NV_PARAMS_VERSION;
    nv.len            = (uint16_t)sizeof(nv_params_t);
    nv.track_kp       = ctx->track_kp;
    nv.track_ki       = ctx->track_ki;
    nv.track_kd       = ctx->track_kd;
    nv.track_rate_max = ctx->track_rate_max;
    nv.i_gate_mrad    = ctx->track_i_gate_mrad;
    nv.origin_pan_deg  = ctx->origin_pan_deg;
    nv.origin_tilt_deg = ctx->origin_tilt_deg;
    nv.origin_set      = ctx->origin_set;
    nv.crc16 = nv_crc16((const uint8_t *)&nv, (uint16_t)offsetof(nv_params_t, crc16));

    if (!psoc_eeprom_write_blob(PSOC_EEPROM_ROW_NV_PARAMS, PSOC_EEPROM_NV_PARAMS_ROWS,
                                &nv, sizeof nv))
        return 0u;
    // Read back and verify before reporting success.
    nv_params_t rb;
    if (!psoc_eeprom_read_blob(PSOC_EEPROM_ROW_NV_PARAMS, &rb, sizeof rb)) return 0u;
    return (memcmp(&nv, &rb, sizeof nv) == 0) ? 1u : 0u;
}

/* [] END OF FILE */