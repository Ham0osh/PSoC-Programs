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
 * Macro -> component -> intended scope channel / meaning
 * ---------------------------------------------------------------------------
 * DPIN_LOOP_TOGGLE  Pin_Debug_SuperLoop      Toggles once per superloop pass.
 *                                            50/50 square wave at half the loop
 *                                            frequency; edge spacing = one loop.
 * DPIN_CTRL_HIGH /  Pin_Debug_Tick           Level pin held HIGH for the whole
 * DPIN_CTRL_LOW     (see note)               build+send of the control packet
 *                                            (app_build_control +
 *                                            hamfly_send_control). Pulse WIDTH =
 *                                            control compute+TX cost; rising-edge
 *                                            spacing = control-tick period.
 *                                            NOTE: the spec mapped this to
 *                                            Pin_Debug_GimbalControl, but that
 *                                            component is NOT instantiated in the
 *                                            current TopDesign (only a stale
 *                                            generated header survives), so it
 *                                            fails to link. Pin_Debug_Tick is the
 *                                            spec-designated spare pin (its old
 *                                            role is inferable from
 *                                            DPIN_LOOP_TOGGLE), so CTRL is mapped
 *                                            there. If you add a dedicated
 *                                            Pin_Debug_GimbalControl pin in the
 *                                            PSoC Creator GUI, repoint these two
 *                                            macros to it.
 * DPIN_CENTROID     Pin_Debug_CoarseCentroid Toggles on ARRIVAL of a decoded
 *                                            coarse (STREAM_COARSE) centroid
 *                                            frame. NOTE: this used to fire on
 *                                            centroid CONSUME inside
 *                                            sbc_get_centroid(); the fixed-rate
 *                                            tick now PEEKS (never consumes) in
 *                                            tracking, so the pin was relocated
 *                                            into decode_centroid() to mark
 *                                            arrival. Sample age is now scope-
 *                                            measurable: DPIN_CENTROID edge ->
 *                                            next DPIN_CTRL_HIGH edge.
 * DPIN_SBC_RX       Pin_Debug_SBCComms       Toggles in the SBC RX ISR when a
 *                                            CRC-valid packet completes.
 * DPIN_MOVI_FRAME   Pin_Debug_MOVI_RX        Toggles on a COMPLETE Movi telemetry
 *                                            frame (via hamfly_on_frame_complete,
 *                                            called from hamfly_pump). Replaces
 *                                            the old per-byte toggle that fired
 *                                            ~11.5 kHz at 115200 baud.
 * DPIN_DRIVE_ACTIVE Pin_Debug_GimbalComms    Level pin: HIGH iff the post-
 *                                            controller command is non-zero (the
 *                                            gimbal is being actively driven),
 *                                            LOW when the command is zero.
 *
 * GUI RENAME (user, PSoC Creator only): Pin_Debug_GimbalComms is now used as the
 * DRIVE_ACTIVE indicator; consider renaming the component to Pin_Debug_DriveActive
 * in the schematic. Component names cannot be changed from source — only via the
 * PSoC Creator GUI (.cysch / TopDesign). The macro name already reflects intent.
 *
 * (Pin_Debug_Tick's original "tick" role is redundant with DPIN_LOOP_TOGGLE; it
 * is reused above as the control-bracket pin because the spec's intended
 * Pin_Debug_GimbalControl component is not present in the built project.)
*/

#ifndef DEBUG_PINS_H
#define DEBUG_PINS_H

#include <project.h>

// Superloop heartbeat: 50/50 square wave at half the loop frequency.
#define DPIN_LOOP_TOGGLE() \
    Pin_Debug_SuperLoop_Write(Pin_Debug_SuperLoop_Read() ^ 1u)

// Bracket the control build+send. HIGH on entry, LOW on exit; pulse width is the
// control compute+TX cost, rising-edge spacing is the control-tick period.
// Mapped to Pin_Debug_Tick because Pin_Debug_GimbalControl is not built (see
// header note). Repoint to Pin_Debug_GimbalControl if you add that pin in the GUI.
#define DPIN_CTRL_HIGH() \
    Pin_Debug_Tick_Write(1u)
#define DPIN_CTRL_LOW() \
    Pin_Debug_Tick_Write(0u)

// Toggle on ARRIVAL of a decoded coarse centroid frame (see header note above).
#define DPIN_CENTROID() \
    Pin_Debug_CoarseCentroid_Write(Pin_Debug_CoarseCentroid_Read() ^ 1u)

// Toggle in the SBC RX ISR on a CRC-valid packet completion.
#define DPIN_SBC_RX() \
    Pin_Debug_SBCComms_Write(Pin_Debug_SBCComms_Read() ^ 1u)

// Toggle on a complete Movi telemetry frame (once per checksum-valid QX frame).
#define DPIN_MOVI_FRAME() \
    Pin_Debug_MOVI_RX_Write(Pin_Debug_MOVI_RX_Read() ^ 1u)

// Level indicator: HIGH iff the post-controller command is non-zero.
// Usage: DPIN_DRIVE_ACTIVE(cond)  where cond != 0 means "actively driving".
#define DPIN_DRIVE_ACTIVE(on) \
    Pin_Debug_GimbalComms_Write((on) ? 1u : 0u)

#endif /* DEBUG_PINS_H */
/* [] END OF FILE */
