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
 * HFSM engine: parent table, LCA walk, transition driver, error raiser.
 *
 *   ROOT
 *   ├─ STBY ── STBY_DEFER (boot)
 *   ├       ── STBY_HOLD (must be here to set GCU settings)
 *   ├─ MANU ── MANU_JOYSTICK
 *   ├─ AUTO ── AUTO_HOME*
 *   ├       ── AUTO_HOLD
 *   ├       ── AUTO_ACQ_GPS*
 *   ├       ── AUTO_ACQ_SPIRAL*
 *   ├       ── AUTO_TRACKING
 *   ├       ── AUTO_LOSS
 *   ├       ── AUTO_NO_LOCK
 *   └─ ERROR ─ ERROR_ACTIVE
 * 
 *      * = declared, not yet implemented
 *
 * KEYMAP (keep in sync with the key_* handlers in section 5):
 *   GLOBAL (any non-FATAL leaf):
 *     k       soft kill -> STBY_HOLD
 *     [       capture origin from telemetry
 *     ?       help
 *     Ctrl+R  clear FATAL latch -> STBY_HOLD
 *   NAV (suppressed where leaf_traps_nav()==1):
 *     1/2/3   STBY_HOLD / MANU_JOYSTICK / AUTO
 *   MANU_JOYSTICK leaf:
 *     r/a     RATE / ABSOLUTE      e  exit -> STBY_HOLD
 *     ]       -> AUTO_HOME
 *
 * DISPATCH PRECEDENCE (app_dispatch_key):
 *     FATAL-lockout  >  global  >  leaf  >  nav
*/

#include "hamfly.h"
#include "sbc_comms.h"
#include "telemetry.h"
#include "gcu_settings.h"  // gcu_settings_busy/_abort/_start_*
#include "utils.h"    // nudge_apply
#include <project.h>  // For UART
#include <string.h>
#include <stdio.h>

// Substates
#include "app_statemachine.h"
#include "app_state_stby.h"
#include "app_state_manu.h"
#include "app_state_auto.h"
#include "app_state_error.h"

// For timing, PSoC incremented with looptimer ISR.
extern volatile uint32_t g_tick_ms;

// Hierarchy %================================================================%
// Hierarchy allows shared entry/exit behaviour.
// ROOT is the base of the walk.
static const state_t parent_of[STATE_COUNT] = {
    [ROOT]            = ROOT,  // Book keeping
    [STBY]            = ROOT,  // Parent states
    [MANU]            = ROOT,
    [AUTO]            = ROOT,
    [ERROR]           = ROOT,

    [STBY_DEFER]      = STBY,  // Two types of standby
    [STBY_HOLD]       = STBY,  // Hold and wait

    [MANU_JOYSTICK]   = MANU,

    [AUTO_HOME]       = AUTO,  // Go to 0, 0
    [AUTO_HOLD]       = AUTO,  // Hold but accept centroids
    [AUTO_ACQ_GPS]    = AUTO,  // Go to GPS vector pointing
    [AUTO_ACQ_SPIRAL] = AUTO,  // Spiral search for lock
    [AUTO_TRACKING]   = AUTO,  // Closed loop tracking
    [AUTO_LOSS]       = AUTO,  // Loss of centroiding packets
    [AUTO_NO_LOCK]    = AUTO,  // No lock after ACQ attempts

    [ERROR_ACTIVE]    = ERROR,  // Error state. TODO: Severity levels.
    [ERROR_KILL]      = ERROR,  // Sends kill to gimbal.
};

// Hook table type forward declaration
typedef void    (*state_fn_t)(app_ctx_t *);         // Entry and Exit handlers
typedef uint8_t (*key_fn_t)  (app_ctx_t *, char);   // Input handlers
typedef void    (*build_fn_t)(const app_ctx_t *, hamfly_control_t *); //Packet
typedef uint8_t (*guard_fn_t)(const app_ctx_t *);   // 1=valid, 0=refuse

// %==========================================================================%
// %                          Dispatch tables                                 %
// %==========================================================================%
// All handler symbols are declared in their respective app_state_*.h headers.

// Table of entry guards.
static const guard_fn_t can_enter[STATE_COUNT] = {
    [MANU_JOYSTICK] = guard_manu_joystick,
    [AUTO]         = guard_auto_parent,   // need gimbal telemetry to enter
    [AUTO_HOME]    = guard_auto_home,     // needs origin set + live telemetry
    [AUTO_ACQ_GPS] = guard_auto_acq_gps,  // needs a GPS target
};

// Table of on-entry functions.
static void entry_auto(app_ctx_t *ctx);   // AUTO subtree entry: emits the param block

static const state_fn_t on_entry[STATE_COUNT] = {
    [STBY]            = NULL,   // parent: shared STBY entry, if ever needed
    [MANU]            = NULL,   // parent
    [AUTO]            = entry_auto,  // emits param block on AUTO entry (report 10.2)
    [ERROR]           = NULL,   // parent
    [STBY_DEFER]      = entry_stby_defer,
    [STBY_HOLD]       = entry_stby_hold,
    [MANU_JOYSTICK]   = entry_manu_joystick,
    [AUTO_HOME]       = entry_auto_home,
    [AUTO_HOLD]       = entry_auto_hold,
    [AUTO_ACQ_GPS]    = entry_auto_acq_gps,
    [AUTO_ACQ_SPIRAL] = entry_auto_acq_spiral,
    [AUTO_TRACKING]   = entry_auto_tracking,
    [AUTO_LOSS]       = entry_auto_loss,
    [AUTO_NO_LOCK]    = entry_auto_no_lock,
    [ERROR_ACTIVE]    = entry_error_active,
    [ERROR_KILL]      = entry_error_kill,
};

static const state_fn_t on_exit[STATE_COUNT] = {
    [STBY]            = NULL,   // parent
    [MANU]            = NULL,   // parent
    [AUTO]            = NULL,   // parent
    [ERROR]           = NULL,   // parent
    [STBY_DEFER]      = NULL,
    [STBY_HOLD]       = NULL,
    [MANU_JOYSTICK]   = exit_manu_joystick,
    [AUTO_HOME]       = exit_auto_home,
    [AUTO_HOLD]       = NULL,
    [AUTO_ACQ_GPS]    = exit_auto_acq_gps,
    [AUTO_ACQ_SPIRAL] = NULL,   // TODO
    [AUTO_TRACKING]   = NULL,   // TODO
    [AUTO_LOSS]       = NULL,   // TODO
    [AUTO_NO_LOCK]    = NULL,   // TODO
    [ERROR_ACTIVE]    = NULL,   // TODO
    [ERROR_KILL]      = NULL,
};

// For key handling over serial
// Will be superceded by auto flow conditions and SBC commands.
static const key_fn_t on_key[STATE_COUNT] = {
    [STBY_DEFER]      = NULL,  // TODO
    [STBY_HOLD]       = key_stby_hold ,  // TODO
    [MANU_JOYSTICK]   = key_manu_joystick,
    [AUTO_HOME]       = key_auto_home,
    [AUTO_HOLD]       = key_auto_hold,
    [AUTO_ACQ_GPS]    = key_auto_acq_gps,
    [AUTO_ACQ_SPIRAL] = NULL,  // TODO
    [AUTO_TRACKING]   = key_auto_tracking,
    [AUTO_LOSS]       = key_auto_loss,
    [AUTO_NO_LOCK]    = key_auto_no_lock,
    [ERROR_ACTIVE]    = key_error_active,
    [ERROR_KILL]      = key_error_kill,
};

static const build_fn_t on_build[STATE_COUNT] = {
    [STBY_DEFER]      = build_defer,
    [STBY_HOLD]       = build_hold,
    [MANU_JOYSTICK]   = build_manu_joystick,  // NOTE: Nudge folded into joystick leaf.
    [AUTO_HOME]       = build_auto_home,
    [AUTO_HOLD]       = build_hold,
    [AUTO_ACQ_GPS]    = build_auto_acq_gps,
    [AUTO_ACQ_SPIRAL] = build_hold,          // placeholder: zero rates, hold
    [AUTO_TRACKING]   = build_auto_tracking,
    [AUTO_LOSS]       = build_hold,          // placeholder: hold position
    [AUTO_NO_LOCK]    = build_hold,          // placeholder: hold position
    [ERROR_ACTIVE]    = build_error,
    [ERROR_KILL]      = build_error,
};

// %==========================================================================%
// %                              LCA walk                                    %
// %==========================================================================%
// Lowest Common Ancestor (LCA) allows for the relevant exit and entry action
// cascade occurs as needed to get between hierarchical leaves. For a given
// state, walk up its parents to ROOT, then walk down to incoming state.
// Allows for hierarchical and shared entry/exit behaviour.

static uint8_t depth_of(state_t s)
{
    uint8_t d = 0;
    while (s != ROOT) { s = parent_of[s]; d++; }
    return d;
}

static state_t lca(state_t a, state_t b)
{
    uint8_t da = depth_of(a), db = depth_of(b);
    while (da > db) { a = parent_of[a]; da--; }
    while (db > da) { b = parent_of[b]; db--; }
    while (a != b)  { a = parent_of[a]; b = parent_of[b]; }
    return a;
}

// Transition driver %========================================================%
// Walk src up to LCA (running on_exit), then LCA down to target (running
// on_entry). Self-transitions are a no-op. ROOT is the absorbing root, so
// any pair has an LCA.

void app_transition(app_ctx_t *ctx, state_t target)
{
    // A GCU settings transaction owns the gimbal's single outstanding-request
    // slot, and the settings engines only release it when they reach their own
    // terminal state. Leaving the state mid-transaction abandons the poll, and
    // an abandoned transaction leaks the slot: every later request, telemetry
    // included, then fails with ERR_BUSY for the rest of the session.
    //
    // So the guard lives HERE, not just in the SBC handler -- keyboard,
    // SBC and internal transitions all funnel through this function, and a
    // guard on only one of them would leave the other two able to strand a
    // transaction. Transactions are short and only run in STBY_HOLD, so the
    // cost of waiting is a few hundred ms at worst.
    //
    // ERROR is the exception and must ALWAYS win: a stop request cannot be
    // made to wait on a settings read. Abort explicitly on the way through,
    // which releases the slot and tells the SBC the job died.
    if (gcu_settings_busy()) {
        if (target == ERROR_ACTIVE || target == ERROR_KILL) {
            gcu_settings_abort(ctx);
        } else {
            UART_DEBUG_PutString("[FSM] transition refused: GCU settings busy\r\n");
            return;
        }
    }

    // Check auto state flow pin
    ctx->auto_flow = (Pin_SwitchAuto_Read() == 1u) ? 1u : 0u;
    UART_DEBUG_PutString(ctx->auto_flow ? "[DBG] auto_flow=1\r\n" : "[DBG] auto_flow=0\r\n");
    // Check entry guard
    if (can_enter[target] && !can_enter[target](ctx)) {
        UART_DEBUG_PutString("[FSM] entry guard failed -> STBY_HOLD\r\n");
        target = STBY_HOLD;
    }
    
    // Self transition handle.
    state_t src = ctx->state;
    if (target == src) return;
    
    // LCA walk.
    state_t common = lca(src, target);

    // Shared parents require no duplicate on_exit calls.
    // Walk up path, running on_exit.
    for (state_t s = src; s != common; s = parent_of[s]) {
        if (on_exit[s]) on_exit[s](ctx);
    }
    
    ctx->prev_leaf = src;  // Return to last state book-keeping.

    // Walk down the path, running on_entry.
    state_t path[MAX_HFSM_DEPTH];
    uint8_t n = 0;
    for (state_t s = target; s != common; s = parent_of[s]) {
        path[n++] = s;
    }
    while (n--) {
        if (on_entry[path[n]]) on_entry[path[n]](ctx);
    }
    
    // Store new state.
    ctx->state          = target;
    ctx->state_entry_ms = g_tick_ms;
}

// On boot.
void app_start(app_ctx_t *ctx)
{
    // Walk entry conditions from ROOT to the init state,
    state_t target = ctx->state;
    ctx->state = ROOT;
    app_transition(ctx, target);
}

// On error: Handles severity.
void app_raise_error(app_ctx_t *ctx, err_sev_t sev, const char *msg)
{
    // User error: Invalid request, do not change and notify user.
    if (sev == SEV_USER) {
        UART_DEBUG_PutString("[USER] ");
        UART_DEBUG_PutString(msg);
        UART_DEBUG_PutString("\r\n");
        return;
    }
    
    // Fatal error flag.
    if (ctx->fatal_latched && sev != SEV_FATAL) return;
    
    ctx->err_sev = sev;
    ctx->err_msg = msg;
    if (sev == SEV_FATAL) ctx->fatal_latched = 1u;
    
    app_transition(ctx, ERROR_ACTIVE);  // Go to error state.
}

// %==========================================================================%
// %                            State names                                   %
// %==========================================================================%
static const char *const state_names[STATE_COUNT] = {
    [ROOT] = "ROOT",
    [STBY] = "STBY", [MANU] = "MANU", [AUTO] = "AUTO", [ERROR] = "ERROR",
    [STBY_DEFER]      = "STBY_DEFER",
    [STBY_HOLD]       = "STBY_HOLD",
    [MANU_JOYSTICK]   = "MANU_JOYSTICK",
    [AUTO_HOME]       = "AUTO_HOME",
    [AUTO_ACQ_GPS]    = "AUTO_ACQ_GPS",
    [AUTO_ACQ_SPIRAL] = "AUTO_ACQ_SPIRAL",
    [AUTO_TRACKING]   = "AUTO_TRACKING",
    [AUTO_LOSS]       = "AUTO_LOSS",
    [AUTO_NO_LOCK]    = "AUTO_NO_LOCK",
    [ERROR_ACTIVE]    = "ERROR_ACTIVE",
};

// Helper for serial monitor.
const char *app_state_name(state_t s) { return state_names[s]; }


// %==========================================================================%
// %                              Telemetry                                   %
// %==========================================================================%
void app_telem_tick(app_ctx_t *ctx)
{
    // Do the telemetry grabs if gimbal connected
    if (!ctx->gimbal) return;
    // Poll Movi comms freshness
    telemetry_observe_movi(ctx);
    
    // HOT tier: control-relevant state, fixed high rate, never displaced.
    // (PKT_TELEM_CTRL is the other hot packet; main emits it from the control
    //  tick so it is timestamp-aligned with the command it describes.)
    // The old comment here claimed 10 Hz -- CONTROL_PERIOD_MS is 50 ms, so this
    // has always been 20 Hz. Named constant now, and the name says the rate.
    static uint32_t last_hot_ms = 0u;
    if (g_tick_ms - last_hot_ms >= TELEM_HOT_PERIOD_MS) {
        last_hot_ms = g_tick_ms;
        telemetry_send_hot_sbc(ctx);
    }

    // COLD tier: rolling, at most one packet per slot, most-overdue-first.
    // Replaces the old "emit all six back-to-back every DIAG_PERIOD_MS" burst
    // (which the comment also mis-stated as 1 Hz; DIAG_PERIOD_MS is 5000 ms, so
    // it was 0.2 Hz). Same average bandwidth, bounded per-pass cost.
    telemetry_cold_tick(ctx);
}

// %==========================================================================%
// %                        Gimbal control packets                            %
// %==========================================================================%
void build_defer(const app_ctx_t *ctx, hamfly_control_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof *out);          /* DEFER == 0, so this releases */
    out->pan_mode = HAMFLY_DEFER;
    out->tilt_mode = HAMFLY_DEFER;
    out->roll_mode = HAMFLY_DEFER;
}
// Active hold at vel=0.
void build_hold(const app_ctx_t *ctx, hamfly_control_t *out)
{
    (void)ctx;
    memset(out, 0, sizeof *out);
    out->pan_mode  = HAMFLY_RATE;          /* RATE with value 0 == "stay put" */
    out->tilt_mode = HAMFLY_RATE;
    out->roll_mode = HAMFLY_DEFER;         /* roll has always been deferred here */
}

// Do build. For states without a build function returns zeroed packet.
void app_build_control(const app_ctx_t *ctx, hamfly_control_t *out)
{
    // Nudge overlay: Allow user triggered nudges to supress state building
    if (ctx->nudge_hold) {
        build_manu_joystick(ctx, out);  // Borrow from MANU
        // TODO: Ensure we return to the correct state.
        // TODO: Move to utils? Or a less biased name.
    } else {
        // No nudge, build from state
        build_fn_t f = on_build[ctx->state];
        if (f) f(ctx, out);
        else build_defer(ctx, out);  // Safe default.
    }
    // hamfly_send_control() returns HAMFLY_ERR_BAD_STATE unless this is set:
    out->enable = 1u;  // Is 0 by default on device initialization
}


// %==========================================================================%
// %                        Serial Key dispatch                               %
// %==========================================================================%
#define KEY_CTRL_R 0x12  // Reset ASCII code.


// Capture current attitude and save as origin
// zero_tilt is a bool which forces the tilt origin to be level
uint8_t set_origin(app_ctx_t *ctx, uint8_t zero_tilt)
{
    if (!ctx->gimbal) {
        app_raise_error(ctx, SEV_USER, "no gimbal handle");
        return 0u;
    }
    float pan, tilt;
    if (!gimbal_pan_tilt_deg(ctx, &pan, &tilt)) {
        app_raise_error(ctx, SEV_USER, "no telemetry (origin not set)");
        return 0u;
    }
    ctx->origin_pan_deg  = pan;
    ctx->origin_tilt_deg = zero_tilt ? 0.0f : tilt;
    ctx->origin_set = 1u;
    UART_DEBUG_PutString("\r\n[ORIGIN] captured.\r\n");
    return 1u;
}

// Serial key menu, for debugging but superceded soon by SBC comms.
static void print_help(const app_ctx_t *ctx)
{
    (void)ctx;
    UART_DEBUG_PutString(
        "\r\n--- keys ---\r\n"
        " 1 hold   2 manual       3 auto\r\n"
        " x kill   [ set-origin   ? help\r\n"
        " e exit   ] home\r\n"
        " (in MANU) numpad/ijkl/wasd nudge\r\n");
}

// Handle global keys in any state.
static uint8_t handle_global_key(app_ctx_t *ctx, char k)
{
    switch (k) {
        case KEY_CTRL_R:  // Clear FATAL error
            if (ctx->fatal_latched) {
                ctx->fatal_latched = 0u;
                ctx->err_sev = SEV_USER;
                ctx->err_msg = NULL;
                UART_DEBUG_PutString("\r\nFATAL cleared.\r\n");
                app_transition(ctx, STBY_HOLD);
            } else {
                app_transition(ctx, STBY_DEFER);
            }
            return 1;
        case 'x':
            // Return to HOLD as a safe state
            // Kill the gimbal if it's active
            if (ctx->gimbal) {
                if (hamfly_kill(ctx->gimbal) != HAMFLY_OK) {
                    app_raise_error(ctx, SEV_FATAL, "kill TX failed: gimbal may still be live");
                }
            }
            app_transition(ctx, STBY_HOLD);
            return 1;
        case '[':
            (void)set_origin(ctx, 0u);
            return 1;
        case '?':
            print_help(ctx); 
            return 1;
        default:  return 0;
    }
}

static uint8_t leaf_traps_nav(state_t s)
{
    // Tee following states need to be exited (e) before numerals change state.
    return (s == MANU_JOYSTICK   ||
            s == AUTO_HOME       ||
            s == AUTO_ACQ_GPS    ||
            s == AUTO_ACQ_SPIRAL ||
            s == AUTO_TRACKING);
}
static uint8_t handle_nav_key(app_ctx_t *ctx, char k)
{
    // TODO: Add remaining states
    switch (k) {
        case '1': app_transition(ctx, STBY_HOLD);     return 1;
        case '2': app_transition(ctx, MANU_JOYSTICK); return 1;
        case '3': app_transition(ctx, AUTO_TRACKING); return 1;
        default:  return 0;
    }
}


// % Public key handling entry point %----------------------------------------%
uint8_t app_dispatch_key(app_ctx_t *ctx, char key)
{
    if (ctx->state >= STATE_COUNT) return 0;  // Guard on real states

    // Locked out if in FATAL error. Say WHY rather than silently swallowing the key:
    // a dead console with no explanation is indistinguishable from a hung MCU.
    if (ctx->fatal_latched) {
        if (key == KEY_CTRL_R) return handle_global_key(ctx, key);
        char b[128];
        snprintf(b, sizeof b,
                 "\r\n[FATAL] input locked: %s\r\n"
                     "        press Ctrl+R to clear the latch\r\n> ",
                 ctx->err_msg ? ctx->err_msg : "(no reason recorded)");
        UART_DEBUG_PutString(b);
        return 0;
    }

    if (handle_global_key(ctx, key)) return 1;  // Handle global keys first

    // Handle per leaf key
    key_fn_t f = on_key[ctx->state];
    if (f && f(ctx, key)) return 1;
    
    // Handle state change numerals unless locked
    if (!leaf_traps_nav(ctx->state))
        return handle_nav_key(ctx, key);

    return 0;
}


// %==========================================================================%
// %                        SBC Commands and Control                          %
// %==========================================================================%
// Helper - Validate state change request
static uint8_t sbc_state_is_requestable(uint8_t s)
{
    // Not implemented. Should be a state-to-state look up table I think.
    switch ((state_t)s) {
        case STBY_HOLD:
        case MANU_JOYSTICK:
        case AUTO_HOME:
        case AUTO_HOLD:
        case AUTO_ACQ_GPS:
        case AUTO_ACQ_SPIRAL:
        case AUTO_TRACKING:
            return 1u;
        case ERROR_KILL:  // Serial only for now
        default:
            return 0u;
    }
}

// gate which states are allowed to receive manual nudges from SBC
static uint8_t nudge_allowed_in(state_t s)
{
    switch (s) {
        case STBY_HOLD:
        case MANU_JOYSTICK:
        case AUTO_HOLD:
        case AUTO_LOSS:
        case AUTO_NO_LOCK:
            return 1u;
        default:
            return 0u;
    }
}

// Lookup parameter by id.
// Return 1 = found and got it.
// Return 0 = unknown id.
uint8_t app_param_get(app_ctx_t *ctx, uint8_t id, float *out_value)
{
    switch (id) {
        case PARAM_TRACK_KP:       *out_value = ctx->track_kp;                   return 1u;
        case PARAM_TRACK_KI:       *out_value = ctx->track_ki;                   return 1u;
        case PARAM_TRACK_KD:       *out_value = ctx->track_kd;                   return 1u;
        case PARAM_TRACK_RATE_MAX: *out_value = ctx->track_rate_max;             return 1u;
        case PARAM_TRACK_I_GATE:   *out_value = ctx->track_i_gate_mrad;          return 1u;
        case PARAM_CONTROL_PERIOD: *out_value = (float)ctx->control_period_ms;   return 1u;
        case PARAM_STALE_LIMIT:    *out_value = (float)ctx->stale_limit_ms;      return 1u;
        case PARAM_LOSS_TIMEOUT:   *out_value = (float)ctx->loss_timeout_ms;     return 1u;
        case PARAM_GIMBAL_K:       *out_value = ctx->gimbal_k_mrad_s;            return 1u;
        case PARAM_COAST_ENABLE:   *out_value = (float)ctx->coast_enable;        return 1u;
        case PARAM_COAST_MAX_MS:   *out_value = (float)ctx->coast_max_ms;        return 1u;
        case PARAM_KF_SIGMA_A:     *out_value = ctx->kf_sigma_a;                 return 1u;
        case PARAM_KF_TAU_C:       *out_value = ctx->kf_tau_c;                   return 1u;
        case PARAM_KF_GATE_NSIG:   *out_value = ctx->kf_gate_nsig;               return 1u;
        case PARAM_KF_SIGMA_TRIP:  *out_value = ctx->kf_sigma_trip_mrad;         return 1u;
        default:                   return 0u;
    }
}

// Finite check without pulling in math.h isfinite: rejects NaN (v != v) and inf.
static uint8_t param_is_finite(float v)
{
    return (v == v) && (v <= 3.0e38f) && (v >= -3.0e38f);
}

// Validate and apply one PARAM_SET. Returns ACK_OK on success (value applied),
// ACK_INVALID on non-finite, out-of-range, or unknown id (nothing applied).
// There was previously no validation at all -- a NaN reached track_kp unchecked.
static uint8_t param_apply(app_ctx_t *ctx, uint8_t id, float v)
{
    if (!param_is_finite(v)) return ACK_INVALID;
    switch (id) {
        case PARAM_TRACK_KP:
            if (v < 0.0f || v > 10.0f) return ACK_INVALID;
            ctx->track_kp = v; break;
        case PARAM_TRACK_KI:
            if (v < 0.0f || v > 10.0f) return ACK_INVALID;
            ctx->track_ki = v;
            ctx->track_i_pan = ctx->track_i_tilt = 0.0f;  // clean integrator on any Ki write
            break;
        case PARAM_TRACK_KD:
            if (v < 0.0f || v > 10.0f) return ACK_INVALID;
            ctx->track_kd = v; break;
        case PARAM_TRACK_RATE_MAX:
            if (v <= 0.0f || v > 1.0f) return ACK_INVALID;
            ctx->track_rate_max = v; break;
        case PARAM_TRACK_I_GATE:
            if (v < 0.0f || v > 1000.0f) return ACK_INVALID;
            ctx->track_i_gate_mrad = v; break;
        case PARAM_CONTROL_PERIOD:
            if (v < 10.0f || v > 1000.0f) return ACK_INVALID;
            ctx->control_period_ms = (uint32_t)(v + 0.5f); break;
        case PARAM_STALE_LIMIT:
            // 0 is legal and means AUTO: derive the gate from the measured
            // centroid period (see tracking_update_gates). Any non-zero value
            // pins it manually.
            if (v < 0.0f || v > 60000.0f) return ACK_INVALID;
            if (v > 0.0f && v < 10.0f)    return ACK_INVALID;
            ctx->stale_limit_ms = (uint32_t)(v + 0.5f); break;
        case PARAM_LOSS_TIMEOUT:
            if (v < 100.0f || v > 600000.0f) return ACK_INVALID;
            ctx->loss_timeout_ms = (uint32_t)(v + 0.5f); break;
        case PARAM_GIMBAL_K:
            // Lower bound is no longer 0: the day-2 control law divides by this,
            // and a stored zero would be a divide-by-zero in the loop rather
            // than merely a bad note. Reject it at the door.
            if (v < 1.0f || v > 1.0e6f) return ACK_INVALID;
            ctx->gimbal_k_mrad_s = v; break;
        case PARAM_COAST_ENABLE:
            if (v < 0.0f || v > 1.0f) return ACK_INVALID;
            ctx->coast_enable = (v >= 0.5f) ? 1u : 0u; break;
        case PARAM_COAST_MAX_MS:
            if (v < 0.0f || v > 60000.0f) return ACK_INVALID;
            ctx->coast_max_ms = (uint32_t)(v + 0.5f); break;
        case PARAM_KF_SIGMA_A:
            if (v < 0.0f || v > 1.0e4f) return ACK_INVALID;
            ctx->kf_sigma_a = v; break;
        case PARAM_KF_TAU_C:
            // Guard the low end: tau_c appears as exp(-T/tau) in the filter's
            // state transition, so a near-zero value is a division by ~0.
            if (v < 0.01f || v > 1.0e4f) return ACK_INVALID;
            ctx->kf_tau_c = v; break;
        case PARAM_KF_GATE_NSIG:
            if (v < 0.0f || v > 100.0f) return ACK_INVALID;  // 0 = gate off
            ctx->kf_gate_nsig = v; break;
        case PARAM_KF_SIGMA_TRIP:
            if (v <= 0.0f || v > 1.0e4f) return ACK_INVALID;
            ctx->kf_sigma_trip_mrad = v; break;
        default:
            return ACK_INVALID;
    }
    return ACK_OK;
}

// Emit the full param block as a burst of PKT_PARAM_VALUE. Called once on AUTO
// entry so every log carries the gains it was recorded under (report 10.2).
static void emit_param_block(app_ctx_t *ctx)
{
    static const uint8_t ids[] = {
        PARAM_TRACK_KP, PARAM_TRACK_KI, PARAM_TRACK_KD, PARAM_TRACK_RATE_MAX,
        PARAM_TRACK_I_GATE, PARAM_CONTROL_PERIOD, PARAM_STALE_LIMIT,
        PARAM_LOSS_TIMEOUT, PARAM_GIMBAL_K,
        PARAM_COAST_ENABLE, PARAM_COAST_MAX_MS,
        PARAM_KF_SIGMA_A, PARAM_KF_TAU_C, PARAM_KF_GATE_NSIG, PARAM_KF_SIGMA_TRIP
    };
    for (uint8_t i = 0u; i < sizeof ids; i++) {
        float v = 0.0f;
        if (app_param_get(ctx, ids[i], &v)) sbc_send_param_value(ids[i], v);
    }
}

// AUTO subtree entry: publish the param block. Registered as on_entry[AUTO].
static void entry_auto(app_ctx_t *ctx)
{
    emit_param_block(ctx);
}

void app_sbc_tick(app_ctx_t *ctx)
{
    // TODO: Is this the right flow? The ctx should have a target coord,
    // when the ISR for the SBC comms triggers it should load a new target 
    // into the ctx.

    // 1 -> Check for GPS target
    payload_gps_target_t tgt;
    if (sbc_get_gps_target(&tgt))
    {
        ctx->gps_target_lat_raw = tgt.lat_raw;
        ctx->gps_target_lon_raw = tgt.lon_raw;
        ctx->gps_target_alt_mm  = tgt.alt_mm;
        ctx->gps_target_set     = 1u;
        ctx->gps_new_target     = 1u;   // ACQ_GPS picks this up on next settle
        sbc_send_ack(PKT_GPS_TARGET, ACK_OK, 0u);
    }

    // 2 -> Check for nudge (clamped to soft limits of the origin inside nudge_apply)
    payload_nudge_t nz;
    if (sbc_get_nudge(&nz)) {
        if (nudge_allowed_in(ctx->state)) {
            nudge_apply(ctx,
                        (float)nz.dpan_e4deg  * NUDGE_WIRE_LSB_DEG,
                        (float)nz.dtilt_e4deg * NUDGE_WIRE_LSB_DEG);
            sbc_send_ack(PKT_NUDGE, ACK_OK, 0u);
        } else {
            UART_DEBUG_PutString("[SBC] nudge ignored (not in MANU)\r\n");
            sbc_send_ack(PKT_NUDGE, ACK_REJECTED, 0u);
        }
    }

    // 2.2 -> Rate burst consumer
    payload_rate_burst_t rt;
    if (sbc_get_rate_burst(&rt)) {
        if (ctx->state == MANU_JOYSTICK) {
            ctx->rate_burst_pan      = CLAMP(rt.pan,  -1.0f, 1.0f);
            ctx->rate_burst_tilt     = CLAMP(rt.tilt, -1.0f, 1.0f);
            ctx->rate_burst_start_ms = g_tick_ms;
            ctx->rate_burst_dur_ms   = rt.duration_ms;
            ctx->rate_burst_active   = 1u;
            ctx->nudge_hold         = 0u;   // cancel any pending nudge target
            char b[96];
            snprintf(b, sizeof b,
                     "[SBC] rate burst pan=%.4f tilt=%.4f dur=%u ms\r\n",
                     (double)ctx->rate_burst_pan,
                     (double)ctx->rate_burst_tilt,
                     (unsigned)rt.duration_ms);
            UART_DEBUG_PutString(b);
            sbc_send_ack(PKT_RATE_BURST, ACK_OK, 0u);
        } else {
            UART_DEBUG_PutString("[SBC] rate burst ignored (not in MANU)\r\n");
            sbc_send_ack(PKT_RATE_BURST, ACK_REJECTED, 0u);
        }
    }

    // 3 -> Parameter tuning (validated; NaN/out-of-range rejected with ACK_INVALID)
    payload_param_t pp;
    if (sbc_get_param(&pp)) {
        uint8_t result = param_apply(ctx, pp.id, pp.value);
        char b[80];
        if (result == ACK_OK)
            snprintf(b, sizeof b, "[SBC] param 0x%02X = %.6f\r\n",
                     (unsigned)pp.id, (double)pp.value);
        else
            snprintf(b, sizeof b, "[SBC] param 0x%02X rejected (id/range/NaN)\r\n",
                     (unsigned)pp.id);
        UART_DEBUG_PutString(b);
        sbc_send_ack(PKT_PARAM_SET, result, pp.id);  // detail = param id
    }

    // 4 -> Capture software origin from current telemetry
    if (sbc_get_set_origin()) {
        uint8_t ok = set_origin(ctx, 0u);  // same path as the '[' key
        sbc_send_ack(PKT_SET_ORIGIN, ok ? ACK_OK : ACK_NO_TELEM, 0u);
    }
    
    // 5 -> Clear FATAL latch
    if (sbc_get_fatal_clear()) {
        // Mirrors the Ctrl+R path in app_dispatch_key.
        if (ctx->fatal_latched) {
            ctx->fatal_latched = 0u;
            ctx->err_sev = SEV_USER;
            ctx->err_msg = NULL;
            UART_DEBUG_PutString("\r\n[SBC] FATAL cleared.\r\n");
            app_transition(ctx, STBY_HOLD);
        }
        sbc_send_ack(PKT_FATAL_CLEAR, ACK_OK, 0u);
    }

    // 5.5 -> Persist params to EEPROM (explicit save only; never on PARAM_SET,
    // to protect EEPROM endurance). Write is read-back-verified before ACK_OK.
    if (sbc_get_param_save()) {
        uint8_t ok = app_params_save(ctx);
        UART_DEBUG_PutString(ok ? "[SBC] params saved to EEPROM\r\n"
                                : "[SBC] param save FAILED\r\n");
        sbc_send_ack(PKT_PARAM_SAVE, ok ? ACK_OK : ACK_REJECTED, 0u);
    }

    // 6 -> Parameter GET
    payload_param_get_t pg;
    if (sbc_get_param_request(&pg)) {  // Load parameter request into struct
        float v = 0.0f;
        if (app_param_get(ctx, pg.id, &v)) {  // Try to get and send param back
            sbc_send_param_value(pg.id, v);
        } else {
            char b[64];  // Failed to GET
            snprintf(b, sizeof b, "[SBC] GET unknown param id=%u\r\n",
                     (unsigned)pg.id);
            UART_DEBUG_PutString(b);
            sbc_send_ack(PKT_PARAM_GET, ACK_INVALID, pg.id);  // detail = requested id
        }
    }
    
    // 6.5 -> GCU settings write. Submitted as a JOB: the ACK below only means
    // "accepted"; the outcome arrives later as PKT_GCU_RESULT from
    // gcu_settings_poll(). See gcu_settings.h.
    payload_gcu_set_t gs;
    if (sbc_get_gcu_set(&gs)) {
        char name[SBC_GCU_FIELD_LEN + 1u];      // wire field is NUL-PADDED, not
        memcpy(name, gs.field, SBC_GCU_FIELD_LEN);  // NUL-guaranteed: terminate it
        name[SBC_GCU_FIELD_LEN] = '\0';             // ourselves before use.
        uint8_t rc = gcu_settings_start_write(ctx, gs.attr, name, gs.value, gs.verify);
        sbc_send_ack(PKT_GCU_SET, rc, 0u);
    }

    // 6.6 -> GCU settings read
    payload_gcu_get_t gg;
    if (sbc_get_gcu_get(&gg)) {
        char name[SBC_GCU_FIELD_LEN + 1u];
        memcpy(name, gg.field, SBC_GCU_FIELD_LEN);
        name[SBC_GCU_FIELD_LEN] = '\0';
        uint8_t rc = gcu_settings_start_read(ctx, gg.attr, name);
        sbc_send_ack(PKT_GCU_GET, rc, 0u);
    }

    // 7 -> State change request
    payload_state_req_t req;
    if (!sbc_get_state_req(&req)) return;

    // Lock out if in FATAL error until ctrl-R.
    // TODO: SBC needs a way to get out of error state too.
    if (ctx->fatal_latched)
    {
        sbc_send_ack(PKT_STATE_REQ, ACK_REJECTED, (uint8_t)ctx->state);  // detail = actual state
        return;
    }

    // Refuse a state change while a settings transaction is in flight, rather
    // than transitioning and abandoning it. The gimbal has ONE outstanding-
    // request slot and the engines only release it on their own terminal
    // states, so an abandoned transaction leaks the slot and every later
    // request -- telemetry included -- fails with ERR_BUSY for the rest of the
    // session. Refusing here means there is no abandonment path, so there is
    // nothing to leak. Transactions are short and only run in STBY_HOLD, so the
    // operator waits a few hundred ms at worst. The fatal/kill paths still win
    // unconditionally: they call gcu_settings_abort(), which releases the slot.
    if (gcu_settings_busy())
    {
        UART_DEBUG_PutString("[SBC] state change refused: GCU settings busy\r\n");
        sbc_send_ack(PKT_STATE_REQ, ACK_BUSY, (uint8_t)ctx->state);
        return;
    }
    // Validate state change request.
    if (!sbc_state_is_requestable(req.requested_state))
    {
        sbc_send_ack(PKT_STATE_REQ, ACK_INVALID, (uint8_t)ctx->state);  // detail = actual state
        char b[64];
        snprintf(b, sizeof b, "[SBC] invalid state req=%u\r\n",
                 (unsigned)req.requested_state);
        UART_DEBUG_PutString(b);
        return;
    }

    state_t target = (state_t)req.requested_state;
    // Debug serial monitor print.
    char b[64];
    snprintf(b, sizeof b, "[SBC] state req -> %s\r\n", app_state_name(target));
    UART_DEBUG_PutString(b);
    // Trigger state change
    app_transition(ctx, target);
    // Acknowledge on success.
    sbc_send_ack(PKT_STATE_REQ, ACK_OK, (uint8_t)ctx->state);  // detail = actual state
}
/* [] END OF FILE */