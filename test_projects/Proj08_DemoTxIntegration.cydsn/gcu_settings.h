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
 * GCU settings access for the SBC: read and write MoVI gimbal settings
 * (attr 82/83/93/..., 63 writable fields) from the Pi's UI.
 *
 * THE ONE IDEA THIS MODULE TURNS ON
 * --------------------------------------------------------------------------
 * A settings access is not a set/get -- it is a JOB. Every other SBC packet is
 * either fire-and-forget (PKT_NUDGE) or answered in the same superloop pass
 * (PKT_PARAM_GET). A GCU access is neither: HamFlyAPI runs a read-modify-write
 * transaction (read the struct, patch one field, write it back, optionally read
 * back to verify) with retries on each leg. Hundreds of milliseconds, many UART
 * round trips.
 *
 * So the shape is: submit -> (MCU runs the transaction over many ticks) ->
 * report. The SBC gets an immediate PKT_ACK meaning "I took the job", then a
 * later PKT_GCU_RESULT saying what happened. Modelling this as a synchronous
 * get/set is the main way it goes wrong.
 *
 * WHY NOT A PASSTHROUGH PACKET (SBC emits raw QX bytes, MCU forwards them)
 * --------------------------------------------------------------------------
 * 1. A dumb pipe cannot enforce the safety rule. Settings traffic shares the
 *    UART with the control stream, and ~500 ms of control silence drops the
 *    gimbal to DEFER mid-track. Only the MCU knows its own state and cadence.
 * 2. It would duplicate the RMW engine on the Pi -- sibling-zeroing on
 *    multi-field structs, length-matching writes to the observed reply, read
 *    retries. HamFlyAPI already gets all of that right.
 * 3. Passthrough has no way to express "accepted, result to follow in 400 ms".
 *
 * THREE RULES THAT KEEP THIS SMALL AND SAFE
 * --------------------------------------------------------------------------
 * 1. ONE transaction in flight, ever. A second request while busy is refused
 *    with ACK_BUSY. No queue, no reentrancy, no dynamic allocation.
 * 2. STATE-GATED to STBY_HOLD, and a state change is REFUSED while a
 *    transaction is in flight (see app_sbc_tick). Refusing the state change
 *    rather than tearing down the transaction is what keeps the shared request
 *    slot from leaking -- see the note on hamfly_request_release() below.
 * 3. The field is passed BY NAME, not by offset. HamFlyAPI already takes
 *    "Max Control Rate"; passing the string keeps the attribute layout table in
 *    exactly one place. The SBC never needs offset/type tables, and adding a
 *    field later touches neither side.
 *
 * THE SHARED REQUEST SLOT -- WHY telemetry_pump() HAS A BUSY CHECK
 * --------------------------------------------------------------------------
 * hamfly_gimbal_t has exactly ONE outstanding-request slot, matched by
 * attribute id alone, shared by hamfly_request_attr() (telemetry) and both
 * settings engines. Two requests in flight collide and one reply is silently
 * discarded. telemetry_pump() therefore yields on hamfly_request_busy().
 *
 * The engines release the slot themselves on their terminal states. But a
 * caller that STOPS POLLING before the engine terminates leaks the slot, and
 * every later request then fails with ERR_BUSY forever. That is why rule 2
 * refuses the state change instead of abandoning the transaction: there is no
 * abandonment path, so there is nothing to leak. gcu_settings_abort() exists
 * for the one case that must always win -- a fatal/kill transition.
*/

#ifndef GCU_SETTINGS_H
#define GCU_SETTINGS_H

#include <stdint.h>
#include "app_ctx.h"

// Call once at boot, after hamfly_init().
void gcu_settings_init(void);

// 1 while a transaction is in flight. Used to refuse a second request, and to
// refuse a state change that would strand one.
uint8_t gcu_settings_busy(void);

// Submit a job. Both return an ACK_* code for the caller to hand straight to
// sbc_send_ack(): ACK_OK (accepted, result to follow), ACK_BUSY (one already in
// flight), ACK_REJECTED (wrong state), ACK_INVALID (unknown attr/field, or the
// field is not writable). On anything other than ACK_OK, nothing was sent to
// the gimbal and no PKT_GCU_RESULT will follow.
uint8_t gcu_settings_start_write(app_ctx_t *ctx, uint16_t attr,
                                 const char *field, float value, uint8_t verify);
uint8_t gcu_settings_start_read (app_ctx_t *ctx, uint16_t attr, const char *field);

// Advance the in-flight transaction by one tick. Call once per superloop pass,
// AFTER hamfly_pump() -- poll consumes what pump delivered. Emits
// PKT_GCU_RESULT and clears busy on a terminal state. No-op when idle.
void gcu_settings_poll(app_ctx_t *ctx);

// Force-release an in-flight transaction. ONLY for paths that must always win
// (fatal/kill). Releases the shared request slot so the gimbal link stays
// usable, and reports GCU_ERR_ABORTED to the SBC so a waiting UI is not left
// hanging. A write already handed to the UART cannot be un-sent: the field's
// value on the gimbal is INDETERMINATE after this, and only a fresh read
// settles it.
void gcu_settings_abort(app_ctx_t *ctx);

#endif /* GCU_SETTINGS_H */
/* [] END OF FILE */
