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
 * Parent MANU - For all manual states.
*/

#include "app_state_manu.h"
#include "app_statemachine.h"   // app_transition, app_raise_error
#include "utils.h"              // Euler angles calc and nudge def
#include <project.h>            // For UART
#include <math.h>               // fabsf

extern volatile uint32_t g_tick_ms;

// MANU_JOYSTICK %============================================================%
// Entry Guard: Must be in a stationary hold.
uint8_t guard_manu_joystick(const app_ctx_t *ctx)
{
    return (ctx->state == STBY_HOLD);
}

// On Enter: Enable joystick, print message.
void entry_manu_joystick(app_ctx_t *ctx)
{
    ctx->hold_mode = HAMFLY_RATE;
    UART_DEBUG_PutString("\r\n[MANU] hold: v=vel0 b=abs m=majestic"
                        "  nudge: numpad/ijkl/wasd  e=exit\r\n> ");
}
// On Exit: clear any nudge in progress.
void exit_manu_joystick(app_ctx_t *ctx)
{
    ctx->rate_burst_active = 0u;
    ctx->nudge_hold = 0u;
}

// Build packet from joystick inputs (or nudge absolute target).
void build_manu_joystick(const app_ctx_t *ctx, hamfly_control_t *out)
{
    out->roll_mode = HAMFLY_DEFER;
    out->roll      = 0.0f;
    out->kill      = 0u;

    // Rate boost override. Takes precedence over nudge.
    if (ctx->rate_burst_active) {
        out->pan_mode = out->tilt_mode = HAMFLY_RATE;
        out->pan  = ctx->rate_burst_pan;
        out->tilt = ctx->rate_burst_tilt;
        return;
    }

    if (ctx->nudge_hold) {
        out->pan_mode = out->tilt_mode = HAMFLY_ABSOLUTE;
        out->pan  = DEG_TO_UNIT(ctx->tgt_pan_deg - ctx->nudge_base_pan_deg);
        out->tilt = DEG_TO_UNIT(ctx->tgt_tilt_deg);
    } else {
        out->pan_mode = out->tilt_mode = HAMFLY_RATE;
        out->pan  = 0.0f;
        out->tilt = 0.0f;
    }
}

// helper to set hold mode and capture current position as nudge base if switching to absolute.
static void manu_set_hold(app_ctx_t *ctx, hamfly_control_mode_t mode)
{
    if (mode != HAMFLY_RATE) {
        float p, t;
        if (!gimbal_pan_tilt_deg(ctx, &p, &t)) {
            app_raise_error(ctx, SEV_USER, "no telemetry - hold unchanged");
            return;
        }
        ctx->nudge_base_pan_deg  = p;  ctx->tgt_pan_deg  = p;
        ctx->nudge_base_tilt_deg = t;  ctx->tgt_tilt_deg = t;
    }
    ctx->hold_mode = mode;
    UART_DEBUG_PutString(
        (mode == HAMFLY_RATE)     ? "\r\n[HOLD] vel-zero\r\n" :
        (mode == HAMFLY_ABSOLUTE) ? "\r\n[HOLD] absolute\r\n" :
                                    "\r\n[HOLD] majestic\r\n");
}


uint8_t key_manu_joystick(app_ctx_t *ctx, char k)
{
    if (handle_nudge_key(ctx, k)) return 1;
    switch (k) {
        // Numpad for lowest possible abs increment (one absolute-command LSB)
        case '8': nudge_apply(ctx, 0,    +ABS_CMD_LSB_DEG);  return 1;  // Numpad
        case '2': nudge_apply(ctx, 0,    -ABS_CMD_LSB_DEG);  return 1;  // Numpad
        case '4': nudge_apply(ctx, -ABS_CMD_LSB_DEG,    0);  return 1;  // Numpad
        case '6': nudge_apply(ctx, +ABS_CMD_LSB_DEG,    0);  return 1;  // Numpad
        case 'v': manu_set_hold(ctx, HAMFLY_RATE);     return 1;
        case 'b': manu_set_hold(ctx, HAMFLY_ABSOLUTE); return 1;
        case 'm': manu_set_hold(ctx, HAMFLY_ABSOLUTE_MAJESTIC); return 1;
        case 'e': app_transition(ctx, STBY_HOLD);            return 1;  // Exit
        default:  return 0;
    }
}

// Expires a rate burst, and auto-releases the nudge flag once stationary.
void app_manual_tick(app_ctx_t *ctx)
{
    // Rate-burst expiry FIRST, ahead of both nudge guards below. It has nothing to do
    // with nudge_hold, and STARTING a burst deliberately clears nudge_hold (see
    // app_statemachine.c), so gating this behind nudge_hold made the timeout
    // unreachable by construction: the burst ran until the state was left. Do not move
    // this below the early-returns.
    if (ctx->rate_burst_active) {
        uint32_t burst_ms = g_tick_ms - ctx->rate_burst_start_ms;
        // Expire on the requested duration OR the hard ceiling, whichever comes first.
        // The ceiling also catches dur_ms == 0 and any corrupted/absurd duration.
        if (burst_ms >= ctx->rate_burst_dur_ms || burst_ms >= RATE_BURST_MAX_MS) {
            ctx->rate_burst_active = 0u;
            UART_DEBUG_PutString("[MANU] rate burst complete -> vel=0\r\n");
        }
    }

    if (!ctx->nudge_hold) return;
    uint32_t elapsed = g_tick_ms - ctx->nudge_start_ms;
    if (elapsed < NUDGE_MIN_DWELL_MS) return;  // Wait for the nudge to land

    float p, t;
    uint8_t arrived = 0u;
    if (gimbal_pan_tilt_deg(ctx, &p, &t))
        arrived = (fabsf(p - ctx->tgt_pan_deg)  < NUDGE_SETTLE_DEG) &&
                  (fabsf(t - ctx->tgt_tilt_deg) < NUDGE_SETTLE_DEG);
    if (arrived || elapsed >= NUDGE_TIMEOUT_MS)
        ctx->nudge_hold = 0u;  // Hold from here
}

/* [] END OF FILE */
