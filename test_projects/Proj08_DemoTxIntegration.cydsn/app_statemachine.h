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
 * HFSM public contract. main.c only sees these five calls plus the
 * types from app_ctx.h. Everything else (parent_of[], LCA walk,
 * per-leaf entry/exit/key/build tables) is private to the .c file.
*/

#ifndef APP_STATEMACHINE_H
#define APP_STATEMACHINE_H

#include "app_ctx.h"
#include "hamfly_core_control.h"  // hamfly_control_t struct

#define MAX_HFSM_DEPTH 4u  // For LCA walk, we have 2 levels + ROOT.

// State machine functions
void        app_start(app_ctx_t *ctx);
uint8_t     app_dispatch_key(app_ctx_t *ctx, char key);
void        app_control_tick(app_ctx_t *ctx);   // fixed-rate PID; call before app_build_control
void        app_build_control(const app_ctx_t *ctx, hamfly_control_t *out);
void        app_raise_error(app_ctx_t *ctx, err_sev_t sev, const char *msg);
const char *app_state_name(state_t s);
void        app_transition(app_ctx_t *ctx, state_t target);

// State based on tick.
// TEMP: Ticker for manual nudge.
// Caution: These are declared here and in their own header files, must match.
void app_stby_tick(app_ctx_t *ctx);   // For auto transition handling
void app_manual_tick(app_ctx_t *ctx); // For nudge smoothing
void app_auto_tick(app_ctx_t *ctx);   // Per-loop AUTO watcher: loss/hold/settle + throttled diag
void app_telem_tick(app_ctx_t *ctx);  // Handles Hot and Cold telemetry
void app_sbc_tick(app_ctx_t *ctx);    // Handles SBC command and GPS target

// Shared helpers for leaf handlers to use
uint8_t set_origin(app_ctx_t *ctx, uint8_t zero_tilt);  // 1 = OK, 0 = no telemetry
uint8_t app_param_get(app_ctx_t *ctx, uint8_t id, float *out_value);  // 1 = OK, 0 = unknown id
// Safe base control packets.
void build_defer(const app_ctx_t *ctx, hamfly_control_t *out);
void build_hold (const app_ctx_t *ctx, hamfly_control_t *out);
// Get degree alt az of attitude from telemetry.
uint8_t gimbal_pan_tilt_deg(const app_ctx_t *ctx, float *pan_deg, float *tilt_deg);

#endif /* APP_STATEMACHINE_H */
/* [] END OF FILE */