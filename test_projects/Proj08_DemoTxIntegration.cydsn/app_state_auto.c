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
 * Parent AUTO - For all tracking states.
*/

#include "app_state_auto.h"
#include "app_statemachine.h"  // app_transitions and app_raise_error
#include "hamfly.h"            // telemetry helpers and gimbal mode enums
#include "sbc_comms.h"         // centroid stream getters + counters
#include "utils.h"             // Euler angles calc
#include <project.h>           // UART_DEBUG_PutString
#include <math.h>              // sinf cosf atan2f sqrtf fabsf
#include <stdio.h>             // snprintf

extern volatile uint32_t g_tick_ms;

// GPS Pointing Math %========================================================%
// Forward declare here, defined below.
static float gps_bearing_deg (float lat1, float lon1, float lat2, float lon2);
static float gps_elev_deg    (float lat1, float lon1, float alt1_m,
                              float lat2, float lon2, float alt2_m);
static void  gps_start_slew     (app_ctx_t *ctx);
static void  gps_update_pointing(app_ctx_t *ctx);
static void  gps_check_settle   (app_ctx_t *ctx);
static void  tracking_pid_step  (app_ctx_t *ctx);

// State On-Entry Guards %====================================================%
uint8_t guard_auto_parent(const app_ctx_t *ctx)
{
    // All AUTO states require live telemetry.
    float p, t;
    return gimbal_pan_tilt_deg(ctx, &p, &t);
}

uint8_t guard_auto_home(const app_ctx_t *ctx)
{
    // A home origin must be set.
    return ctx->origin_set;
}

uint8_t guard_auto_acq_gps(const app_ctx_t *ctx)
{
    // A target GPS coordinate must be set.
    return ctx->gps_target_set;
}

// %==========================================================================%
// %                          AUTO Tick Handling                              %
// %==========================================================================%
// Handles the multi-tick actions of sub-modes such as:
//  - HOME: Reached within tolerance and steady.
//  - ACQ_GPS: Recheck for new coordinate at 1Hz, settle.
//  - TRACKING: watch for loss and emit throttled diag; PID runs in app_control_tick().

void app_auto_tick(app_ctx_t *ctx)
{
    // AUTO_HOME. Gated on home_active, NOT nudge_hold: AUTO_HOME borrows the nudge
    // overlay to produce motion, but nudge_hold is owned by nudge/rate-burst and
    // clearing it must not be able to strand this state (see app_ctx.h).
    if (ctx->state == AUTO_HOME && ctx->home_active) {
        uint32_t elapsed = g_tick_ms - ctx->nudge_start_ms;
        if (elapsed >= NUDGE_MIN_DWELL_MS) {
            float p, t;
            uint8_t arrived = 0u;
            if (gimbal_pan_tilt_deg(ctx, &p, &t))
                arrived = (fabsf(p - ctx->tgt_pan_deg)  < NUDGE_SETTLE_DEG) &&
                          (fabsf(t - ctx->tgt_tilt_deg) < NUDGE_SETTLE_DEG);
            if (arrived || elapsed >= NUDGE_TIMEOUT_MS) {
                UART_DEBUG_PutString("[AUTO_HOME] arrived\r\n");
                state_t dest = ctx->home_return_stby ? STBY_HOLD : AUTO_HOLD;
                app_transition(ctx, dest);  // -> STBY_HOLD or AUTO_HOLD
            }
        }
        return;
    }
    
    // AUTO_HOLD: watch for centroids and wait for timeout to spiral search
    if (ctx->state == AUTO_HOLD) {
        payload_centroid_t c;
        if (sbc_get_centroid(STREAM_COARSE, &c)) {
            ctx->track_cx_last = c.cx;
            ctx->track_cy_last = c.cy;
            UART_DEBUG_PutString("[AUTO_HOLD] centroid -> AUTO_TRACKING\r\n");
            app_transition(ctx, AUTO_TRACKING);
            return;
        }
        if (ctx->auto_flow &&
            (g_tick_ms - ctx->auto_hold_entry_ms) >= AUTO_HOLD_TO_SPIRAL_MS) {
            UART_DEBUG_PutString("[AUTO_HOLD] timeout -> AUTO_ACQ_SPIRAL\r\n");
            app_transition(ctx, AUTO_ACQ_SPIRAL);
        }
        return;
    }
    
    // AUTO_ACQ_GPS
    // TODO: GPS should go to the set coordinate and settle and stay there,
    // waiting for centroid packets to arrive for N seconds (0 means wait forever).
    // If no lock in N seconds, spiral, if lock go to tracking.
    if (ctx->state == AUTO_ACQ_GPS) {
        static uint32_t last_pt_ms = 0u;
        if (g_tick_ms - last_pt_ms >= DIAG_PERIOD_MS) {
            last_pt_ms = g_tick_ms;
            if (ctx->gps_target_set) gps_update_pointing(ctx);
        }
        gps_check_settle(ctx);   // self-throttled to GPS_SETTLE_PERIOD_MS
        return;
    }

    // AUTO_TRACKING
    // The controller now runs in app_control_tick() at the fixed CONTROL_PERIOD_MS
    // rate (peek + age gate). This tick no longer consumes centroids or computes
    // dt/de; it only watches for loss and emits a throttled diagnostic. The old
    // per-centroid 128-byte snprintf/PutString (~11 ms blocking at 115200) is
    // deleted: it was the largest contributor to superloop latency in the control
    // path (report section 5.1, commit-4 rules A3).
    if (ctx->state == AUTO_TRACKING) {
        // Loss check: no coarse centroid for TRACKING_LOSS_TIMEOUT_MS -> AUTO_LOSS
        uint32_t last_c = sbc_last_rx_ms(STREAM_COARSE);
        if (last_c != 0u &&                  // == No packets ever
            last_c > ctx->state_entry_ms &&  // == At least one centroid then loss.
            (g_tick_ms - last_c) >= ctx->loss_timeout_ms) {
            UART_DEBUG_PutString("[AUTO_TRACKING] centroid lost -> AUTO_LOSS\r\n");
            app_transition(ctx, AUTO_LOSS);
            return;
        }

        // Throttled tracking summary. schema=2 marks that field meanings changed
        // this commit: dt is now the constant tick period, de is per-tick, and
        // sample age is an explicit logged observable.
        static uint32_t last_trk_diag_ms = 0u;
        if (g_tick_ms - last_trk_diag_ms >= DIAG_PERIOD_MS) {
            last_trk_diag_ms = g_tick_ms;
            uint32_t age = (last_c != 0u) ? (g_tick_ms - last_c) : 0xFFFFFFFFu;
            char b[96];
            snprintf(b, sizeof b,
                     "[TRK schema=2] cx=%d cy=%d age=%lums stale=%u crcErr=%u uartErr=%u\r\n",
                     ctx->track_cx_last, ctx->track_cy_last,
                     (unsigned long)age, ctx->track_stale_ticks,
                     sbc_crc_errors(), sbc_uart_errors());
            UART_DEBUG_PutString(b);
        }
        return;
    }
    
    // AUTO_LOSS: hold and watch for centroids returning
    if (ctx->state == AUTO_LOSS) {
        payload_centroid_t c;
        if (sbc_get_centroid(STREAM_COARSE, &c)) {
            ctx->track_cx_last = c.cx;
            ctx->track_cy_last = c.cy;
            UART_DEBUG_PutString("[AUTO_LOSS] centroid returned -> AUTO_TRACKING\r\n");
            app_transition(ctx, AUTO_TRACKING);
        }
        return;
    }
    
    // AUTO_NO_LOCK: auto flow re-slews; manual flow waits for user.
    // TODO: What if no GPS set? We should go to AUTO_HOLD rather than GPS maybe
    if (ctx->state == AUTO_NO_LOCK) {
        if (ctx->auto_flow && ctx->gps_target_set) {
            UART_DEBUG_PutString("[AUTO_NO_LOCK] auto -> AUTO_ACQ_GPS\r\n");
            app_transition(ctx, AUTO_ACQ_GPS);
        }
        return;
    }
    
}


// %==========================================================================%
// %                              AUTO_HOME                                   %
// %==========================================================================%
void entry_auto_home(app_ctx_t *ctx)
{
    UART_DEBUG_PutString("\r\n[AUTO_HOME] slewing to origin  e=exit\r\n> ");
    // TODO: Cross verify if this is handled by entry validator.
    // Error check: Do we have a software origin set?
    if (!ctx->origin_set) {
        app_raise_error(ctx, SEV_USER, "no origin set (press '[' first)");
        app_transition(ctx, STBY_HOLD);
        return;
    }
    // Error check: Do we have attitude telemetry from gimbal?
    float pan, tilt;
    if (!gimbal_pan_tilt_deg(ctx, &pan, &tilt)) {
        app_raise_error(ctx, SEV_USER, "no telemetry (home aborted)");
        app_transition(ctx, STBY_HOLD);
        return;
    }
    ctx->nudge_base_pan_deg  = pan;  // Init nudge reference
    ctx->nudge_base_tilt_deg = tilt;
    ctx->tgt_pan_deg         = ctx->origin_pan_deg;  // TODO: Do we actually use these??
    ctx->tgt_tilt_deg        = ctx->origin_tilt_deg;
    // AUTO_HOME produces motion by borrowing the nudge overlay: nudge_hold makes
    // app_build_control emit build_manu_joystick, which streams the absolute target.
    // home_active is what actually gates this state's arrival/timeout logic.
    ctx->nudge_hold          = 1u;
    ctx->home_active         = 1u;
    ctx->nudge_start_ms      = g_tick_ms;
}

void exit_auto_home(app_ctx_t *ctx)
{
    // Clear any nudge hold and this state's own liveness flag
    ctx->nudge_hold  = 0u;
    ctx->home_active = 0u;
    // Flush centroid after slew.
    sbc_discard_centroid(STREAM_COARSE);
    // Reset return stby flag to default
    ctx->home_return_stby = 0u;
}

uint8_t key_auto_home(app_ctx_t *ctx, char k)
{
    // Exit home with e
    switch (k) {
        case 'e': app_transition(ctx, STBY_HOLD); return 1;
        default:  return 0;
    }
}

void build_auto_home(const app_ctx_t *ctx, hamfly_control_t *out)
{
    // Use absolute mode to point to software origin.
    // Software origin defaults to gimbal origin.
    out->kill      = 0u;
    out->roll_mode = HAMFLY_DEFER;
    out->roll      = 0.0f;
    out->pan_mode  = out->tilt_mode = HAMFLY_ABSOLUTE;
    out->pan  = DEG_TO_UNIT(ctx->tgt_pan_deg - ctx->nudge_base_pan_deg);
    out->tilt = DEG_TO_UNIT(ctx->tgt_tilt_deg);
}

// %==========================================================================%
// %                              AUTO_HOLD                                   %
// %==========================================================================%
void entry_auto_hold(app_ctx_t *ctx)
{
    // Start timer for how long we are in hold
    ctx->auto_hold_entry_ms = g_tick_ms;
    // Re-arm the coarse edge token. Tracking peeks without consuming, so the
    // fresh bit may still be set from a pre-hold frame; without this discard,
    // AUTO_HOLD would instantly "see" a stale centroid and jump to AUTO_TRACKING.
    sbc_discard_centroid(STREAM_COARSE);
    UART_DEBUG_PutString("\r\n[AUTO_HOLD] holding, watching for centroids\r\n> ");
}

uint8_t key_auto_hold(app_ctx_t *ctx, char k)
{
    // Check if we are handling a nudge first
    if (handle_nudge_key(ctx, k)) return 1;
    // Serial debug can exit
    switch (k) {
        default:  return 0;
    }
}

// %==========================================================================%
// %                        AUTO_ACQ_GPS + GPS math                           %
// %==========================================================================%
// Note: Keep in mind PSoC 5 LP has no FPU! This means we should avoid
// floating-point arithmetic as much as possible. But this is not a speed
// concern yet so we will keep simulated floating point.

// TODO: The GPS math stub doesn't need to live here. HamflyAPI should introduce
// a point at coordinate like function which takes in a target coordinate, and
// uses its gps reading (if available) to point at another coordinate in user
// selectable abs or majestic mode. This would offload the bulk here to the API
// at the expense of being blind to FP or integer math.

// TODO: Currently we use bearing/elevation geometry, but we should move to
// ECEF Vector math, however we first need to validate IMU data from the gimbal
// or get an external IMU.
static float gps_bearing_deg(float lat1, float lon1, float lat2, float lon2)
{
    // Calculates bearing between two points in degrees.
    float la1 = lat1 * DEG_TO_RAD, la2 = lat2 * DEG_TO_RAD;
    float dlo = (lon2 - lon1) * DEG_TO_RAD;
    float x   = sinf(dlo) * cosf(la2);
    float y   = cosf(la1) * sinf(la2) - sinf(la1) * cosf(la2) * cosf(dlo);
    float b   = atan2f(x, y) * RAD_TO_DEG;
    if (b < 0.0f) b += 360.0f;
    return b;  // 0 = North, clockwise
}
static float gps_elev_deg(float lat1, float lon1, float alt1_m,
                          float lat2, float lon2, float alt2_m)
{
    // Computes elevation angle between two points in degrees.
    float la1 = lat1 * DEG_TO_RAD, la2 = lat2 * DEG_TO_RAD;
    float dlo = (lon2 - lon1) * DEG_TO_RAD;
    float dla = la2 - la1;
    float a   = sinf(dla * 0.5f) * sinf(dla * 0.5f)
              + cosf(la1) * cosf(la2) * sinf(dlo * 0.5f) * sinf(dlo * 0.5f);
    float dist_m = 2.0f * GPS_EARTH_R_M * atan2f(sqrtf(a), sqrtf(1.0f - a));
    if (dist_m < 1.0f) dist_m = 1.0f;  // guard div/0 at zero range
    return atan2f(alt2_m - alt1_m, dist_m) * RAD_TO_DEG;
}

// Copy the active target into the working copy and reset the slew.
static void gps_start_slew(app_ctx_t *ctx)
{
    ctx->gps_work_lat_raw = ctx->gps_target_lat_raw;
    ctx->gps_work_lon_raw = ctx->gps_target_lon_raw;
    ctx->gps_work_alt_mm  = ctx->gps_target_alt_mm;
    // Clear flags to say: We are not settled and we have a new target.
    ctx->gps_settled      = 0u;
    ctx->gps_new_target   = 0u;
}

// Recompute abs_pan/tilt setpoints from the working copy + live gimbal GPS.
// Overkill for now, but handles the gimbal moving, this updates the target in
// case previous computed absolute move is out of date. Important to have now
// in case GPS quality degrades or improves during slew.
static void gps_update_pointing(app_ctx_t *ctx)
{
    // TODO: Only give update if moved by 1 degree or more
    // Get attitude and position
    hamfly_telemetry_t st;
    hamfly_get_telemetry(ctx->gimbal, &st);
    if (!st.gps_valid) return;
    // Load working target
    float tlat = (float)ctx->gps_work_lat_raw * 1e-7f;
    float tlon = (float)ctx->gps_work_lon_raw * 1e-7f;
    float talt = (float)ctx->gps_work_alt_mm  * 0.001f;
    // Update target
    ctx->abs_pan_target  = DEG_TO_UNIT(
        gps_bearing_deg(  st.gps_lat_deg, st.gps_lon_deg, tlat, tlon)
                        - st.gps_heading_deg);
    ctx->abs_tilt_target = DEG_TO_UNIT(
        gps_elev_deg(st.gps_lat_deg, st.gps_lon_deg, st.gps_alt_m, 
                     tlat, tlon, talt));
}

// Take finite difference of attitude to tell when arrived at destination.
// Checks for new target GPS coordinate while in progress, which triggers a 
// restart of AUTO_ACQ_GPS.
static void gps_check_settle(app_ctx_t *ctx)
{
    // Too fast? Dont judge.
    uint32_t now = g_tick_ms;
    if (now - ctx->gps_last_sample_ms < GPS_SETTLE_PERIOD_MS) return;

    // no telemetry -> can't judge
    float pan, tilt;
    if (!gimbal_pan_tilt_deg(ctx, &pan, &tilt))
    {
        return;
    }
    float speed_dps = 1.0e9f;   // assume moving until we have a valid dt
    if (ctx->gps_last_sample_ms != 0u) {
        float dt = (float)(now - ctx->gps_last_sample_ms) * 0.001f;
        if (dt > 0.0f)
            speed_dps = (fabsf(pan  - ctx->gps_last_pan_deg) +
                         fabsf(tilt - ctx->gps_last_tilt_deg)) / dt;
    }
    ctx->gps_last_pan_deg   = pan;
    ctx->gps_last_tilt_deg  = tilt;
    ctx->gps_last_sample_ms = now;

    /* Frame assumption: measured euler pan/tilt share the gimbal's ABSOLUTE
       command reference. Validate on hardware; if frames differ, the low-speed
       gate still gives a usable settle proxy. */
    float cmd_pan_deg  = UNIT_TO_DEG(ctx->abs_pan_target);
    float cmd_tilt_deg = UNIT_TO_DEG(ctx->abs_tilt_target);
    uint8_t arrived = (fabsf(pan  - cmd_pan_deg)  < GPS_POINT_SETTLE_DEG) &&
                      (fabsf(tilt - cmd_tilt_deg) < GPS_POINT_SETTLE_DEG);
    uint8_t slow    = (speed_dps < GPS_RATE_SETTLE_DPS);
    
    // Catch new target flag
    if (ctx->gps_new_target && (ctx->gps_settled || (arrived && slow))) {
        UART_DEBUG_PutString("[AUTO_ACQ_GPS] new target -> re-slew\r\n");
        gps_start_slew(ctx);  // copies target->work, clears flag + settled
        gps_update_pointing(ctx);
        return;
    }
    // Exit condition for valid finishing of GPS slew.
    if (!ctx->gps_settled && arrived && slow) {
        ctx->gps_settled = 1u;
        UART_DEBUG_PutString("[AUTO_ACQ_GPS] settled -> AUTO_HOLD\r\n");
        app_transition(ctx, AUTO_HOLD);
    }
}

void entry_auto_acq_gps(app_ctx_t *ctx)
{
    // Check for GPS target. TODO: Is this handled separately now?
    if (!ctx->gps_target_set) {
        UART_DEBUG_PutString("\r\n[AUTO_ACQ_GPS] no GPS target -> STBY_HOLD\r\n");
        app_transition(ctx, STBY_HOLD);
        return;
    }
    UART_DEBUG_PutString("\r\n[AUTO_ACQ_GPS] open-loop GPS pointing  e=exit\r\n> ");
    // Set start flag.
    ctx->gps_last_sample_ms = 0u;
    // Trigger flags that we are starting slew.
    gps_start_slew(ctx);        // snap target -> work, start fresh
    // Get and use bearing for pointing math.
    gps_update_pointing(ctx);   // initial bearing
}

void exit_auto_acq_gps(app_ctx_t *ctx)
{
    // Flush centroid stream to avoid bounce on exit
    sbc_discard_centroid(STREAM_COARSE);
    
    // Set pointing direction as the new origin
    if (ctx->gps_settled) set_origin(ctx, 1u);
    
    // Reset target variables
    ctx->abs_pan_target = ctx->abs_tilt_target = 0.0f;
}

uint8_t key_auto_acq_gps(app_ctx_t *ctx, char k)
{
    switch (k) {
        case 'e': app_transition(ctx, STBY_HOLD); return 1;
        default:  return 0;
    }
}

void build_auto_acq_gps(const app_ctx_t *ctx, hamfly_control_t *out)
{
    out->kill      = 0u;
    out->roll_mode = HAMFLY_DEFER;
    out->roll      = 0.0f;
    out->pan_mode  = out->tilt_mode = HAMFLY_ABSOLUTE;  // TODO: Majestic? Needs testing of pointing stability.
    out->pan  = CLAMP(ctx->abs_pan_target,  -1.0f, 1.0f);
    out->tilt = CLAMP(ctx->abs_tilt_target, -1.0f, 1.0f);
}


// %==========================================================================%
// %                           AUTO_ACQ_SPIRAL                                %
// %==========================================================================%
void entry_auto_acq_spiral(app_ctx_t *ctx)
{
    // Not implemented.
    (void)ctx;
    UART_DEBUG_PutString("\r\n[AUTO_ACQ_SPIRAL] placeholder (NI).\r\n> ");
}

// %==========================================================================%
// %                            AUTO_TRACKING                                 %
// %==========================================================================%
void entry_auto_tracking(app_ctx_t *ctx)
{
    // Clear any old values for clean handover.
    ctx->track_cx_last = 0;  // Clear last centroid value
    ctx->track_cy_last = 0;
    // Preserve the integrator across a SHORT AUTO_LOSS: it holds a disturbance-bias
    // estimate whose correlation time (~32 s) far exceeds a brief dropout, so
    // re-applying it shortens settle. Otherwise start clean. Zeroing dominates
    // today because Ki = 0, so this branch is runtime-untestable until Ki > 0.
    if (!(ctx->prev_leaf == AUTO_LOSS &&
          (g_tick_ms - ctx->loss_entry_ms) < TRACK_I_KEEP_MS)) {
        ctx->track_i_pan    = 0.0f;  // Reset integrator
        ctx->track_i_tilt   = 0.0f;
    }
    ctx->track_pan_cmd  = 0.0f;
    ctx->track_tilt_cmd = 0.0f;
    ctx->track_de_pan   = 0.0f;
    ctx->track_de_tilt  = 0.0f;
    ctx->track_dt       = (float)ctx->control_period_ms * 1e-3f;  // constant tick dt (P and I)
    ctx->track_d_valid  = 0u;            // first tick contributes no derivative

    // Episode-scoped statistics. Reset here so every AUTO_TRACKING entry starts
    // a clean measurement window: a dropout count that accumulated across an
    // AUTO_LOSS excursion and back would conflate two different link conditions
    // and is useless as a pre/post-coast benchmark.
    sbc_dropout_reset(STREAM_COARSE);
    ctx->coasting         = 0u;
    ctx->coast_start_ms   = 0u;
    ctx->coast_events     = 0u;
    ctx->coast_total_ms   = 0u;
    ctx->coast_longest_ms = 0u;
    ctx->kf_rejects       = 0u;

    char b[72];
    snprintf(b, sizeof b, "\r\n[AUTO_TRACKING] closed-loop  coast=%s  e=exit\r\n> ",
             ctx->coast_enable ? "ON" : "OFF");
    UART_DEBUG_PutString(b);
}

uint8_t key_auto_tracking(app_ctx_t *ctx, char k)
{
    // TEMP: Debug exit to hold with e over serial.
    switch (k) {
        case 'e': app_transition(ctx, STBY_HOLD); return 1;
        default:  return 0;
    }
}

// Shared tracking code for both axes.
// Error e in mrad
// Error rate de in mrad/s
// Pointer to this axis integrator state, dt
// dt, gains.
// Returns normalized rate command clamped to rmax.
static float track_axis(float e, float de, float *i,
                        float dt, float rmax, float kp, float ki, float kd,
                        float i_gate)
{
    // TODO: For long range we should clamp error so a large error will not fling the gimbal
    // and lose beacon (deffered until we can test). e = CLAMP(e, -E_MAX, E_MAX)

    // Raw command before anti-windup test. Before updating integrator.
    float omega_raw = kp * e + ki * (*i) + kd * de;

    // Only wind up integrator when:
    // A) We are not commanding max rate,
    // B) We are within the acquisition gate where we want to fight steady state error.
    if (fabsf(omega_raw) < rmax && fabsf(e) < i_gate)
        *i += e * dt;

    // Bound integrator so it cannot saturate output alone.
    if (ki > 1e-9f) {
        float i_max = rmax / ki;
        *i = CLAMP(*i, -i_max, i_max);
    }

    // Final command pre clamp.
    float omega = kp * e + ki * (*i) + kd * de;
    return CLAMP(omega, -rmax, rmax);
}

// Time domain aware PID controller.
static void tracking_pid_step(app_ctx_t *ctx)
{
    float dt   = ctx->track_dt;
    float rmax = ctx->track_rate_max;
    float kp   = ctx->track_kp;
    float ki   = ctx->track_ki;
    float kd   = ctx->track_kd;
    float igate = ctx->track_i_gate_mrad;

    // Coarse centroid wire LSB is 0.01 mrad (CENTROID_C_LSB_MRAD). The tracking
    // loop consumes the coarse stream; the fine stream (CENTROID_F_LSB_MRAD)
    // would use its own LSB when it drives the loop.
    float e_pan  = (float)ctx->track_cx_last * CENTROID_C_LSB_MRAD;
    float e_tilt = (float)ctx->track_cy_last * CENTROID_C_LSB_MRAD;

    // Image convention from the SBC: +cx = right, +cy = DOWN.
    // The asymmetric sign pair below is DELIBERATE, not a typo: tilt is negated here
    // to reconcile the image's downward +cy with the gimbal's upward +tilt. Do NOT
    // "tidy" this into a matching pair -- tilt then becomes positive feedback and the
    // gimbal runs away.
    ctx->track_pan_cmd  =  track_axis(e_pan,  ctx->track_de_pan,
                                      &ctx->track_i_pan,  dt, rmax, kp, ki, kd, igate);
    ctx->track_tilt_cmd = -track_axis(e_tilt, ctx->track_de_tilt,
                                      &ctx->track_i_tilt, dt, rmax, kp, ki, kd, igate);
}

// Recompute the age gate and the dropout threshold from the OBSERVED stream
// period. Called once per control tick, before the gate is applied.
//
// This exists because the centroid stream is moving from 8.6 Hz to 50-71 Hz.
// STALE_LIMIT_MS = 290 ms was chosen as 2.5 frames at 8.6 Hz; at 71 Hz it is
// twenty frames, which would let the loop drive on a sample old enough to be
// meaningless while still calling it "fresh". A constant cannot be right for
// both rates, so derive it and let PARAM_STALE_LIMIT pin it when needed.
static void tracking_update_gates(app_ctx_t *ctx)
{
    if (ctx->stale_limit_ms != 0u) {
        ctx->stale_effective_ms = ctx->stale_limit_ms;   // manual pin
    } else {
        uint16_t dt = sbc_centroid_dt_ewma_ms(STREAM_COARSE);
        if (dt == 0u) {
            // No measured period yet (fewer than two frames). Hold the legacy
            // constant: too loose for the fast stream, but erring loose only
            // costs freshness, whereas erring tight stalls the loop outright.
            ctx->stale_effective_ms = STALE_LIMIT_MS;
        } else {
            uint32_t s = (uint32_t)dt * STALE_AUTO_MULT;
            if (s < STALE_AUTO_MIN_MS) s = STALE_AUTO_MIN_MS;
            if (s > STALE_AUTO_MAX_MS) s = STALE_AUTO_MAX_MS;
            ctx->stale_effective_ms = s;
        }
    }
    // Keep the dropout detector on the same measured period. Separate multiplier
    // from the gate: "the loop may not use this sample" and "the link dropped a
    // frame" are different questions with different sensitivities.
    uint16_t dt = sbc_centroid_dt_ewma_ms(STREAM_COARSE);
    if (dt != 0u) {
        uint32_t t = (uint32_t)dt * DROP_AUTO_MULT;
        if (t < STALE_AUTO_MIN_MS) t = STALE_AUTO_MIN_MS;
        if (t > 0xFFFFu)           t = 0xFFFFu;
        sbc_set_dropout_thresh(STREAM_COARSE, (uint16_t)t);
    }
}

// Coast bookkeeping. A coast episode starts on the first tick with no usable
// measurement and ends on the first tick with one. Counted here rather than in
// the dropout stats because they measure different things: a dropout is a gap
// in the SENSOR stream, a coast is the CONTROLLER bridging one. With
// coast_enable=0 the gaps still happen and are still counted, but no coast
// does -- which is exactly the baseline the A/B needs.
static void coast_begin(app_ctx_t *ctx)
{
    if (ctx->coasting) return;
    ctx->coasting       = 1u;
    ctx->coast_start_ms = g_tick_ms;
    if (ctx->coast_events < 0xFFFFu) ctx->coast_events++;
}

static void coast_end(app_ctx_t *ctx)
{
    if (!ctx->coasting) return;
    uint32_t dur = g_tick_ms - ctx->coast_start_ms;
    ctx->coast_total_ms += dur;
    if (dur > (uint32_t)ctx->coast_longest_ms)
        ctx->coast_longest_ms = (dur > 0xFFFFu) ? 0xFFFFu : (uint16_t)dur;
    ctx->coasting = 0u;
}

// Fixed-rate control tick. Called once per CONTROL_PERIOD_MS from main's TX gate,
// immediately before app_build_control(). Only AUTO_TRACKING closes the loop; all
// other states publish through their own build_* and need no controller work here.
//
// Non-destructive peek + three-zone age gate (commit-4 rules A1/A2, report 5.2).
// The gate boundary is now stale_effective_ms -- derived per tick from the
// measured stream period unless PARAM_STALE_LIMIT pins it -- not the fixed
// STALE_LIMIT_MS constant:
//   age <= stale_effective_ms : fresh -> run PID, integrate, update D
//   stale < age               : no usable measurement -> the coast decision
//                               (hold vs. zero) is made by coast_enable, and
//                               bounded by coast_max_ms and HOLD_ZERO_MS
// P and I use the CONSTANT tick dt (CONTROL_DT_S). D is a per-sample quantity in
// the sensor clock: recomputed only when a genuinely new sample arrives (rx_ms
// changes), held across duplicate samples, and zeroed across any gap.
void app_control_tick(app_ctx_t *ctx)
{
    if (ctx->state != AUTO_TRACKING) return;
    ctx->track_seq++;   // one per tracking control tick; seq gaps == dropped ticks

    tracking_update_gates(ctx);

    payload_centroid_t c;
    uint32_t rx_ms = 0u;
    if (!sbc_peek_centroid(STREAM_COARSE, &c, &rx_ms)) {
        ctx->track_d_valid = 0u;   // no sample ever: emit no derivative
        ctx->track_flags = 0u;
        ctx->track_sample_age_ms = 0xFFFFu;
        return;                    // hold command (0 from entry); do not integrate
    }

    uint32_t age = g_tick_ms - rx_ms;   // computed outside the critical section
    ctx->track_sample_age_ms = (age > 0xFFFFu) ? 0xFFFFu : (uint16_t)age;

    // --- stale / safe zones: freeze integrator, invalidate D ---
    if (age > ctx->stale_effective_ms) {
        ctx->track_stale_ticks++;
        ctx->track_d_valid = 0u;
        ctx->track_de_pan  = 0.0f;
        ctx->track_de_tilt = 0.0f;
        ctx->track_flags = CTRL_FLAG_STALE_HOLD;

        // Coasting decision. Today "coast" means hold the last command through
        // the gap; from the day-2 commit it means keep driving from the filter
        // estimate. The switch is here in both cases so the A/B is controlled.
        if (!ctx->coast_enable) {
            // Baseline arm: stop driving the instant the sample goes stale.
            ctx->track_pan_cmd  = 0.0f;
            ctx->track_tilt_cmd = 0.0f;
            coast_end(ctx);       // no coast is in progress by definition
            return;
        }

        coast_begin(ctx);
        ctx->track_flags |= CTRL_FLAG_COASTING;

        // Two independent ceilings, both of which must stop the coast:
        //   coast_max_ms  -- how long the ESTIMATE stays trustworthy
        //   HOLD_ZERO_MS  -- how long the GIMBAL keeps honouring a rate command
        //                    before the QX link drops it to DEFER anyway
        // Whichever is shorter wins; past it we command zero rather than slew
        // open-loop with nothing watching.
        uint32_t coasted = g_tick_ms - ctx->coast_start_ms;
        if (coasted > ctx->coast_max_ms) ctx->track_flags |= CTRL_FLAG_COAST_CAP;
        if (age > HOLD_ZERO_MS || coasted > ctx->coast_max_ms) {
            ctx->track_pan_cmd  = 0.0f;   // stop commanding open-loop motion
            ctx->track_tilt_cmd = 0.0f;
        }
        // else: leave track_*_cmd unchanged -> hold last command
        return;
    }

    // --- fresh zone: latch centroid, compute D in the sensor clock ---
    coast_end(ctx);
    ctx->track_cx_last = c.cx;
    ctx->track_cy_last = c.cy;

    float e_pan  = (float)c.cx * CENTROID_C_LSB_MRAD;
    float e_tilt = (float)c.cy * CENTROID_C_LSB_MRAD;

    if (!ctx->track_d_valid) {
        // First fresh tick after entry or a gap: seed history, D contributes 0.
        ctx->track_de_pan  = 0.0f;
        ctx->track_de_tilt = 0.0f;
        ctx->track_e_prev_pan  = e_pan;
        ctx->track_e_prev_tilt = e_tilt;
        ctx->track_rx_ms_prev  = rx_ms;
        ctx->track_d_valid     = 1u;
    } else if (rx_ms != ctx->track_rx_ms_prev) {
        // Genuinely new sample: differentiate the error in the sensor clock.
        // NOT derivative-on-measurement: the usual -dy/dt negation is a conversion
        // from measurement back to error, and e is ALREADY defined as +y above
        // ("centroid IS the error"). That sign is folded into e, so P, I and D must
        // all see the same quantity: de = +de/dt. Negating here applies the flip
        // twice and makes D fight P (worse with larger Kd).
        float dt_d = (float)(rx_ms - ctx->track_rx_ms_prev) * 1e-3f;
        if (dt_d > 0.0f) {
            ctx->track_de_pan  = (e_pan  - ctx->track_e_prev_pan)  / dt_d;
            ctx->track_de_tilt = (e_tilt - ctx->track_e_prev_tilt) / dt_d;
        }
        ctx->track_e_prev_pan  = e_pan;
        ctx->track_e_prev_tilt = e_tilt;
        ctx->track_rx_ms_prev  = rx_ms;
    }
    // else duplicate sample (rx_ms unchanged): HOLD previous track_de_* (no new info).

    ctx->track_dt = (float)ctx->control_period_ms * 1e-3f;  // constant tick dt for P and I
    tracking_pid_step(ctx);

    // Snapshot telemetry flags for PKT_TELEM_CTRL (fresh tick).
    uint8_t f = 0u;
    float rmax = ctx->track_rate_max;
    if (fabsf(ctx->track_pan_cmd)  >= rmax * 0.999f) f |= CTRL_FLAG_SAT_PAN;
    if (fabsf(ctx->track_tilt_cmd) >= rmax * 0.999f) f |= CTRL_FLAG_SAT_TILT;
    if (fabsf(e_pan) >= ctx->track_i_gate_mrad || fabsf(e_tilt) >= ctx->track_i_gate_mrad)
        f |= CTRL_FLAG_I_GATED;
    ctx->track_flags = f;   // CTRL_FLAG_FINE_USED stays 0: loop is coarse-only today
}

void build_auto_tracking(const app_ctx_t *ctx, hamfly_control_t *out)
{
    // PID is computed inside app_control_tick() on the fixed-rate tick; publish only.
    out->kill      = 0u;
    out->roll_mode = HAMFLY_DEFER;
    out->roll      = 0.0f;
    out->pan_mode  = out->tilt_mode = HAMFLY_RATE;
    out->pan       = ctx->track_pan_cmd;
    out->tilt      = ctx->track_tilt_cmd;
}

// %==========================================================================%
// %                              AUTO_LOSS                                   %
// %==========================================================================%
void entry_auto_loss(app_ctx_t *ctx)
{
    // TODO: Loss should hold and wait. If packets re-commence go back to tracking,
    // TODO: Let user trigger spiral search, GPS re-acq, or exit to STBY later.
    ctx->loss_entry_ms = g_tick_ms;   // for the TRACK_I_KEEP_MS dwell test on return
    // Discard the stale pre-loss centroid: tracking now peeks (never consumes),
    // so the fresh bit is still set from the last frame before the outage. Without
    // this, AUTO_LOSS's first sbc_get_centroid() would return that stale sample and
    // bounce straight back to AUTO_TRACKING. The consumer re-arms its own token.
    sbc_discard_centroid(STREAM_COARSE);
    UART_DEBUG_PutString("\r\n[AUTO_LOSS] centroid lost, holding. "
                         "Waiting for centroid return or user input.\r\n> ");
}

uint8_t key_auto_loss(app_ctx_t *ctx, char k)
{
    if (handle_nudge_key(ctx, k)) return 1;
    switch (k) {  // Keep stationary, spiral search if requested.
        case '3': app_transition(ctx, AUTO_ACQ_SPIRAL); return 1;
        default:  return 0;
    }
}

// %==========================================================================%
// %                             AUTO_NO_LOCK                                 %
// %==========================================================================%
void entry_auto_no_lock(app_ctx_t *ctx)
{
    (void)ctx;
    UART_DEBUG_PutString("\r\n[AUTO_NO_LOCK] acquisition failed  1=hold  3=retry\r\n> ");
}

uint8_t key_auto_no_lock(app_ctx_t *ctx, char k)
{
    if (handle_nudge_key(ctx, k)) return 1;
    switch (k) {
        case '3': app_transition(ctx, AUTO_ACQ_SPIRAL); return 1;
        default:  return 0;
    }
}

/* [] END OF FILE */
