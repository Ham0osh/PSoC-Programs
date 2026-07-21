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
 * Pin definitions and macros for digital pin toggling.
 * This is used for scope debugging.
 *
 * SCHEMATIC REQUIREMENTS (all six pins, PSoC Creator GUI):
 *   Digital Output = checked, Digital Input = UNCHECKED,
 *   HW connection  = UNCHECKED,  Drive mode = Strong Drive,
 *   Initial state  = 0.
 * HW connection must be off: these pins are driven purely from software via the
 * port Data Register. With HW connection on, the routing fabric owns the pin and
 * Pin_*_Write() has no effect. Delete any attached wire BEFORE unchecking it.
 *
 * WHY ReadDataReg() AND NOT Read():
 *   Pin_*_Read() returns the PIN STATUS register (the pad). With Digital Input
 *   unchecked the input buffer is disabled, so Read() returns 0 forever and
 *   "Write(Read() ^ 1)" degenerates to Write(1) -- the pin latches high and never
 *   toggles, silently. Pin_*_ReadDataReg() returns the OUTPUT data register, which
 *   is what we actually drove, and is independent of the input buffer.
 *
 * Macro -> component -> intended scope channel / meaning
 * ---------------------------------------------------------------------------
 * DPIN_LOOP_TOGGLE  Pin_Debug_SuperLoop      Toggles once per superloop pass.
 *                                            50/50 square wave at HALF the loop
 *                                            frequency; edge spacing = one loop.
 * DPIN_CTRL_HIGH /  Pin_Debug_ControlTick    Level pin held HIGH for the whole
 * DPIN_CTRL_LOW                              build+send of the control packet
 *                                            (app_build_control +
 *                                            hamfly_send_control). Pulse WIDTH =
 *                                            control compute+TX cost; rising-edge
 *                                            spacing = control-tick period.
 * DPIN_CENTROID     Pin_Debug_CoarseCentroid Toggles on ARRIVAL of a decoded
 *                                            coarse (STREAM_COARSE) centroid
 *                                            frame, inside decode_centroid().
 *                                            Arrival, not consume: the fixed-rate
 *                                            tick PEEKS and never consumes while
 *                                            tracking. Sample age is therefore
 *                                            scope-measurable as DPIN_CENTROID
 *                                            edge -> next DPIN_CTRL_HIGH edge.
 *                                            This is the pairing that matters most
 *                                            -- keep these two on adjacent probes.
 * DPIN_SBC_RX       Pin_Debug_SBCRx          Toggles in the SBC RX ISR when a
 *                                            CRC-VALID packet completes (so it
 *                                            shows good frames only, unlike
 *                                            probing the Rx_SBC line directly).
 * DPIN_MOVI_FRAME   Pin_Debug_MoviRx         Toggles on a COMPLETE Movi telemetry
 *                                            frame (via hamfly_on_frame_complete,
 *                                            called from hamfly_pump). Replaces
 *                                            an old per-byte toggle that fired
 *                                            ~11.5 kHz at 115200 baud.
 * DPIN_DRIVE_ACTIVE Pin_Debug_GimbalDrive    Level pin: HIGH iff the post-
 *                                            controller command is non-zero (the
 *                                            gimbal is being actively driven),
 *                                            LOW when the command is zero. Duty
 *                                            cycle = how much you are driving.
*/

#ifndef DEBUG_PINS_H
#define DEBUG_PINS_H

#include <project.h>

// Superloop heartbeat: 50/50 square wave at half the loop frequency.
#define DPIN_LOOP_TOGGLE() \
    Pin_Debug_SuperLoop_Write(Pin_Debug_SuperLoop_ReadDataReg() ^ 1u)

// Bracket the control build+send. HIGH on entry, LOW on exit; pulse width is the
// control compute+TX cost, rising-edge spacing is the control-tick period.
#define DPIN_CTRL_HIGH() \
    Pin_Debug_ControlTick_Write(1u)
#define DPIN_CTRL_LOW() \
    Pin_Debug_ControlTick_Write(0u)

// Toggle on ARRIVAL of a decoded coarse centroid frame (see header note above).
#define DPIN_CENTROID() \
    Pin_Debug_CoarseCentroid_Write(Pin_Debug_CoarseCentroid_ReadDataReg() ^ 1u)

// Toggle in the SBC RX ISR on a CRC-valid packet completion.
#define DPIN_SBC_RX() \
    Pin_Debug_SBCRx_Write(Pin_Debug_SBCRx_ReadDataReg() ^ 1u)

// Toggle on a complete Movi telemetry frame (once per checksum-valid QX frame).
#define DPIN_MOVI_FRAME() \
    Pin_Debug_MoviRx_Write(Pin_Debug_MoviRx_ReadDataReg() ^ 1u)

// Level indicator: HIGH iff the post-controller command is non-zero.
// Usage: DPIN_DRIVE_ACTIVE(cond)  where cond != 0 means "actively driving".
#define DPIN_DRIVE_ACTIVE(on) \
    Pin_Debug_GimbalDrive_Write((on) ? 1u : 0u)

#endif /* DEBUG_PINS_H */
/* [] END OF FILE */
