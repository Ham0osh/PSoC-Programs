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
 * See gcu_settings.h for the design rationale. This file is the state holder:
 * one transaction, one poll, one result packet.
*/

#include "gcu_settings.h"
#include "sbc_comms.h"

#include <string.h>
#include <stdio.h>
#include <project.h>              // UART_DEBUG

#include "hamfly_core_gimbal.h"   // hamfly_request_release
#include "hamfly_settings.h"      // hamfly_settings_find_field
#include "hamfly_settings_txn.h"  // read + RMW engines

// Which engine owns the current transaction. Read and write are separate
// library engines with separate state enums, so we remember which one to poll.
typedef enum { TXN_IDLE = 0, TXN_READ, TXN_WRITE } txn_kind_t;

static struct {
    txn_kind_t kind;
    uint16_t   attr;
    // +1 over the wire length so the name is ALWAYS NUL-terminated, even if the
    // SBC fills all 24 bytes. The library takes a C string; an unterminated one
    // would run off the end of this struct.
    char       field[SBC_GCU_FIELD_LEN + 1u];
    hamfly_settings_read_t rd;
    hamfly_settings_rmw_t  wr;
} s;

// ---------------------------------------------------------------------------
// Status mapping: two library enums -> one wire byte.
//
// Deliberately NOT folded into a coarse ok/fail. Every distinct refusal keeps
// its own code, because "the feature didn't work" with no reason is the failure
// mode this codebase has been bitten by repeatedly. ERR_TX especially: it is
// the only status where the gimbal's actual value is INDETERMINATE, and the
// operator has to know that rather than assume the write simply failed.
// ---------------------------------------------------------------------------
static uint8_t map_write_status(hamfly_settings_rmw_state_t st)
{
    switch (st) {
        case HAMFLY_SETTINGS_RMW_OK:                return GCU_OK;
        case HAMFLY_SETTINGS_RMW_ERR_ARG:           return GCU_ERR_ARG;
        case HAMFLY_SETTINGS_RMW_ERR_UNKNOWN_FIELD: return GCU_ERR_UNKNOWN_FIELD;
        case HAMFLY_SETTINGS_RMW_ERR_NOT_WRITABLE:  return GCU_ERR_NOT_WRITABLE;
        case HAMFLY_SETTINGS_RMW_ERR_RANGE:         return GCU_ERR_RANGE;
        case HAMFLY_SETTINGS_RMW_ERR_BUSY:          return GCU_ERR_BUSY;
        case HAMFLY_SETTINGS_RMW_ERR_NO_READ:       return GCU_ERR_NO_READ;
        case HAMFLY_SETTINGS_RMW_ERR_TOO_SHORT:     return GCU_ERR_TOO_SHORT;
        case HAMFLY_SETTINGS_RMW_ERR_TX:            return GCU_ERR_TX;
        case HAMFLY_SETTINGS_RMW_ERR_UNVERIFIED:    return GCU_ERR_UNVERIFIED;
        default:                                    return GCU_ERR_INTERNAL;
    }
}

static uint8_t map_read_status(hamfly_settings_read_state_t st)
{
    switch (st) {
        case HAMFLY_SETTINGS_READ_OK:            return GCU_OK;
        case HAMFLY_SETTINGS_READ_ERR_ARG:       return GCU_ERR_ARG;
        case HAMFLY_SETTINGS_READ_ERR_BUSY:      return GCU_ERR_BUSY;
        case HAMFLY_SETTINGS_READ_ERR_NO_READ:   return GCU_ERR_NO_READ;
        case HAMFLY_SETTINGS_READ_ERR_TOO_SHORT: return GCU_ERR_TOO_SHORT;
        case HAMFLY_SETTINGS_READ_ERR_TX:        return GCU_ERR_TX;
        default:                                 return GCU_ERR_INTERNAL;
    }
}

// Emit the outcome and go idle. Every terminal path funnels through here, so
// there is exactly one place that can forget to clear s.kind.
static void finish(uint8_t status, float value, uint8_t was_clamped)
{
    sbc_send_gcu_result(s.attr, s.field, value, status, was_clamped);

    char b[112];
    snprintf(b, sizeof b, "[GCU] %s attr=%u \"%s\" -> status=0x%02X value=%.4f%s\r\n",
             (s.kind == TXN_WRITE) ? "SET" : "GET",
             (unsigned)s.attr, s.field, (unsigned)status, (double)value,
             was_clamped ? " (CLAMPED)" : "");
    UART_DEBUG_PutString(b);

    s.kind = TXN_IDLE;
}

// ---------------------------------------------------------------------------
// Public surface
// ---------------------------------------------------------------------------
void gcu_settings_init(void)
{
    memset(&s, 0, sizeof s);
    s.kind = TXN_IDLE;
    // Install the QB/QX settings parser hook. Every sender self-installs, but
    // calling once here removes any first-call ordering ambiguity.
    hamfly_settings_wire_ensure_installed();
}

uint8_t gcu_settings_busy(void)
{
    return (s.kind != TXN_IDLE) ? 1u : 0u;
}

// Shared front-half of both start_* calls: everything that can be refused
// WITHOUT touching the UART. Mirrors the library's own start() discipline --
// validate I/O-free first, so a rejection costs nothing and changes nothing.
// Returns ACK_OK if the job may proceed.
static uint8_t precheck(app_ctx_t *ctx, uint16_t attr, const char *field,
                        uint8_t need_writable)
{
    if (!ctx || !ctx->gimbal)          return ACK_INVALID;
    if (s.kind != TXN_IDLE)            return ACK_BUSY;

    // State gate. Settings traffic is hundreds of ms of UART round trips on the
    // same link as the control stream; ~500 ms of control silence drops the
    // gimbal to DEFER. STBY_HOLD is the one state where nothing is being
    // pointed, so nothing can be disturbed.
    if (ctx->state != STBY_HOLD)       return ACK_REJECTED;

    // The slot may be claimed by a telemetry request that has not yet been
    // consumed. Refuse now rather than letting the engine fail with ERR_BUSY
    // after we have already told the SBC "accepted".
    if (hamfly_request_busy(ctx->gimbal)) return ACK_BUSY;

    const hamfly_attr_field_t *f = hamfly_settings_find_field(attr, field);
    if (!f)                            return ACK_INVALID;
    if (need_writable && !f->writable) return ACK_INVALID;

    return ACK_OK;
}

uint8_t gcu_settings_start_write(app_ctx_t *ctx, uint16_t attr,
                                 const char *field, float value, uint8_t verify)
{
    uint8_t rc = precheck(ctx, attr, field, 1u);
    if (rc != ACK_OK) return rc;

    s.attr = attr;
    strncpy(s.field, field, SBC_GCU_FIELD_LEN);
    s.field[SBC_GCU_FIELD_LEN] = '\0';

    // write_start() clamps `value` to the field's declared range itself and
    // reports what it did via was_clamped/target_physical -- do not pre-clamp
    // here, or the report would describe our clamp instead of the library's.
    hamfly_settings_rmw_state_t st =
        hamfly_settings_write_start(&s.wr, ctx->gimbal, attr, s.field,
                                    value, verify ? true : false);

    if (st != HAMFLY_SETTINGS_RMW_READING) {
        // Refused before any I/O. Nothing was sent, so report immediately
        // rather than promising a result that will never come.
        s.kind = TXN_WRITE;                       // so finish() labels it "SET"
        finish(map_write_status(st), value, 0u);
        return ACK_INVALID;
    }

    s.kind = TXN_WRITE;
    return ACK_OK;
}

uint8_t gcu_settings_start_read(app_ctx_t *ctx, uint16_t attr, const char *field)
{
    // A read does not need the field to be writable -- read-only telemetry rows
    // are legitimate GET targets.
    uint8_t rc = precheck(ctx, attr, field, 0u);
    if (rc != ACK_OK) return rc;

    s.attr = attr;
    strncpy(s.field, field, SBC_GCU_FIELD_LEN);
    s.field[SBC_GCU_FIELD_LEN] = '\0';

    // read_start() takes the attribute only: it fetches the whole struct, and
    // the field is decoded out of the completed payload in poll(). It also
    // picks QB or QX framing internally -- do not second-guess that. A QX read
    // of an attribute whose lowest field offset is >= 1 silently misaligns by
    // one byte and decodes plausible garbage (attr 83 Max Control Rate reads 25
    // over QB and 6400 over QX).
    hamfly_settings_read_state_t st =
        hamfly_settings_read_start(&s.rd, ctx->gimbal, attr);

    if (st != HAMFLY_SETTINGS_READ_READING) {
        s.kind = TXN_READ;                        // so finish() labels it "GET"
        finish(map_read_status(st), 0.0f, 0u);
        return ACK_INVALID;
    }

    s.kind = TXN_READ;
    return ACK_OK;
}

void gcu_settings_poll(app_ctx_t *ctx)
{
    (void)ctx;
    if (s.kind == TXN_IDLE) return;

    if (s.kind == TXN_READ) {
        hamfly_settings_read_state_t st = hamfly_settings_read_poll(&s.rd);
        if (!hamfly_settings_read_done(&s.rd)) return;   // still in flight

        float v = 0.0f;
        uint8_t status = map_read_status(st);
        if (status == GCU_OK) {
            // The struct arrived; now decode the one field the SBC asked for.
            // This can still fail if the observed payload is too short for that
            // field's offset -- the library's guard against a stale table row.
            if (!hamfly_settings_read_get(&s.rd, s.field, &v))
                status = GCU_ERR_TOO_SHORT;
        }
        finish(status, v, 0u);
        return;
    }

    // TXN_WRITE
    hamfly_settings_rmw_state_t st = hamfly_settings_write_poll(&s.wr);
    if (!hamfly_settings_write_done(&s.wr)) return;      // still in flight

    // Report the CLAMPED target, not what the SBC asked for: that is the value
    // the gimbal was actually told to take.
    finish(map_write_status(st), s.wr.target_physical,
           s.wr.was_clamped ? 1u : 0u);
}

void gcu_settings_abort(app_ctx_t *ctx)
{
    if (s.kind == TXN_IDLE) return;

    // We are abandoning mid-transaction, so the engine will never reach a
    // terminal state and will never release the shared request slot itself.
    // Release it here or every later request -- telemetry included -- fails
    // with ERR_BUSY for the rest of the session.
    if (ctx && ctx->gimbal) hamfly_request_release(ctx->gimbal);

    UART_DEBUG_PutString("\r\n[GCU] transaction ABORTED (fatal/kill path)\r\n");
    if (s.kind == TXN_WRITE) {
        // A frame already handed to the UART cannot be un-sent.
        UART_DEBUG_PutString("[GCU] a write was in flight: gimbal value is "
                             "INDETERMINATE until re-read\r\n");
    }
    finish(GCU_ERR_ABORTED, 0.0f, 0u);
}

/* [] END OF FILE */
