/*******************************************************************************
* File Name: Pin_Debug_GimbalDrive.h  
* Version 2.20
*
* Description:
*  This file contains Pin function prototypes and register defines
*
* Note:
*
********************************************************************************
* Copyright 2008-2015, Cypress Semiconductor Corporation.  All rights reserved.
* You may use this file only in accordance with the license, terms, conditions, 
* disclaimers, and limitations in the end user license agreement accompanying 
* the software package with which this file was provided.
*******************************************************************************/

#if !defined(CY_PINS_Pin_Debug_GimbalDrive_H) /* Pins Pin_Debug_GimbalDrive_H */
#define CY_PINS_Pin_Debug_GimbalDrive_H

#include "cytypes.h"
#include "cyfitter.h"
#include "cypins.h"
#include "Pin_Debug_GimbalDrive_aliases.h"

/* APIs are not generated for P15[7:6] */
#if !(CY_PSOC5A &&\
	 Pin_Debug_GimbalDrive__PORT == 15 && ((Pin_Debug_GimbalDrive__MASK & 0xC0) != 0))


/***************************************
*        Function Prototypes             
***************************************/    

/**
* \addtogroup group_general
* @{
*/
void    Pin_Debug_GimbalDrive_Write(uint8 value);
void    Pin_Debug_GimbalDrive_SetDriveMode(uint8 mode);
uint8   Pin_Debug_GimbalDrive_ReadDataReg(void);
uint8   Pin_Debug_GimbalDrive_Read(void);
void    Pin_Debug_GimbalDrive_SetInterruptMode(uint16 position, uint16 mode);
uint8   Pin_Debug_GimbalDrive_ClearInterrupt(void);
/** @} general */

/***************************************
*           API Constants        
***************************************/
/**
* \addtogroup group_constants
* @{
*/
    /** \addtogroup driveMode Drive mode constants
     * \brief Constants to be passed as "mode" parameter in the Pin_Debug_GimbalDrive_SetDriveMode() function.
     *  @{
     */
        #define Pin_Debug_GimbalDrive_DM_ALG_HIZ         PIN_DM_ALG_HIZ
        #define Pin_Debug_GimbalDrive_DM_DIG_HIZ         PIN_DM_DIG_HIZ
        #define Pin_Debug_GimbalDrive_DM_RES_UP          PIN_DM_RES_UP
        #define Pin_Debug_GimbalDrive_DM_RES_DWN         PIN_DM_RES_DWN
        #define Pin_Debug_GimbalDrive_DM_OD_LO           PIN_DM_OD_LO
        #define Pin_Debug_GimbalDrive_DM_OD_HI           PIN_DM_OD_HI
        #define Pin_Debug_GimbalDrive_DM_STRONG          PIN_DM_STRONG
        #define Pin_Debug_GimbalDrive_DM_RES_UPDWN       PIN_DM_RES_UPDWN
    /** @} driveMode */
/** @} group_constants */
    
/* Digital Port Constants */
#define Pin_Debug_GimbalDrive_MASK               Pin_Debug_GimbalDrive__MASK
#define Pin_Debug_GimbalDrive_SHIFT              Pin_Debug_GimbalDrive__SHIFT
#define Pin_Debug_GimbalDrive_WIDTH              1u

/* Interrupt constants */
#if defined(Pin_Debug_GimbalDrive__INTSTAT)
/**
* \addtogroup group_constants
* @{
*/
    /** \addtogroup intrMode Interrupt constants
     * \brief Constants to be passed as "mode" parameter in Pin_Debug_GimbalDrive_SetInterruptMode() function.
     *  @{
     */
        #define Pin_Debug_GimbalDrive_INTR_NONE      (uint16)(0x0000u)
        #define Pin_Debug_GimbalDrive_INTR_RISING    (uint16)(0x0001u)
        #define Pin_Debug_GimbalDrive_INTR_FALLING   (uint16)(0x0002u)
        #define Pin_Debug_GimbalDrive_INTR_BOTH      (uint16)(0x0003u) 
    /** @} intrMode */
/** @} group_constants */

    #define Pin_Debug_GimbalDrive_INTR_MASK      (0x01u) 
#endif /* (Pin_Debug_GimbalDrive__INTSTAT) */


/***************************************
*             Registers        
***************************************/

/* Main Port Registers */
/* Pin State */
#define Pin_Debug_GimbalDrive_PS                     (* (reg8 *) Pin_Debug_GimbalDrive__PS)
/* Data Register */
#define Pin_Debug_GimbalDrive_DR                     (* (reg8 *) Pin_Debug_GimbalDrive__DR)
/* Port Number */
#define Pin_Debug_GimbalDrive_PRT_NUM                (* (reg8 *) Pin_Debug_GimbalDrive__PRT) 
/* Connect to Analog Globals */                                                  
#define Pin_Debug_GimbalDrive_AG                     (* (reg8 *) Pin_Debug_GimbalDrive__AG)                       
/* Analog MUX bux enable */
#define Pin_Debug_GimbalDrive_AMUX                   (* (reg8 *) Pin_Debug_GimbalDrive__AMUX) 
/* Bidirectional Enable */                                                        
#define Pin_Debug_GimbalDrive_BIE                    (* (reg8 *) Pin_Debug_GimbalDrive__BIE)
/* Bit-mask for Aliased Register Access */
#define Pin_Debug_GimbalDrive_BIT_MASK               (* (reg8 *) Pin_Debug_GimbalDrive__BIT_MASK)
/* Bypass Enable */
#define Pin_Debug_GimbalDrive_BYP                    (* (reg8 *) Pin_Debug_GimbalDrive__BYP)
/* Port wide control signals */                                                   
#define Pin_Debug_GimbalDrive_CTL                    (* (reg8 *) Pin_Debug_GimbalDrive__CTL)
/* Drive Modes */
#define Pin_Debug_GimbalDrive_DM0                    (* (reg8 *) Pin_Debug_GimbalDrive__DM0) 
#define Pin_Debug_GimbalDrive_DM1                    (* (reg8 *) Pin_Debug_GimbalDrive__DM1)
#define Pin_Debug_GimbalDrive_DM2                    (* (reg8 *) Pin_Debug_GimbalDrive__DM2) 
/* Input Buffer Disable Override */
#define Pin_Debug_GimbalDrive_INP_DIS                (* (reg8 *) Pin_Debug_GimbalDrive__INP_DIS)
/* LCD Common or Segment Drive */
#define Pin_Debug_GimbalDrive_LCD_COM_SEG            (* (reg8 *) Pin_Debug_GimbalDrive__LCD_COM_SEG)
/* Enable Segment LCD */
#define Pin_Debug_GimbalDrive_LCD_EN                 (* (reg8 *) Pin_Debug_GimbalDrive__LCD_EN)
/* Slew Rate Control */
#define Pin_Debug_GimbalDrive_SLW                    (* (reg8 *) Pin_Debug_GimbalDrive__SLW)

/* DSI Port Registers */
/* Global DSI Select Register */
#define Pin_Debug_GimbalDrive_PRTDSI__CAPS_SEL       (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__CAPS_SEL) 
/* Double Sync Enable */
#define Pin_Debug_GimbalDrive_PRTDSI__DBL_SYNC_IN    (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__DBL_SYNC_IN) 
/* Output Enable Select Drive Strength */
#define Pin_Debug_GimbalDrive_PRTDSI__OE_SEL0        (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__OE_SEL0) 
#define Pin_Debug_GimbalDrive_PRTDSI__OE_SEL1        (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__OE_SEL1) 
/* Port Pin Output Select Registers */
#define Pin_Debug_GimbalDrive_PRTDSI__OUT_SEL0       (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__OUT_SEL0) 
#define Pin_Debug_GimbalDrive_PRTDSI__OUT_SEL1       (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__OUT_SEL1) 
/* Sync Output Enable Registers */
#define Pin_Debug_GimbalDrive_PRTDSI__SYNC_OUT       (* (reg8 *) Pin_Debug_GimbalDrive__PRTDSI__SYNC_OUT) 

/* SIO registers */
#if defined(Pin_Debug_GimbalDrive__SIO_CFG)
    #define Pin_Debug_GimbalDrive_SIO_HYST_EN        (* (reg8 *) Pin_Debug_GimbalDrive__SIO_HYST_EN)
    #define Pin_Debug_GimbalDrive_SIO_REG_HIFREQ     (* (reg8 *) Pin_Debug_GimbalDrive__SIO_REG_HIFREQ)
    #define Pin_Debug_GimbalDrive_SIO_CFG            (* (reg8 *) Pin_Debug_GimbalDrive__SIO_CFG)
    #define Pin_Debug_GimbalDrive_SIO_DIFF           (* (reg8 *) Pin_Debug_GimbalDrive__SIO_DIFF)
#endif /* (Pin_Debug_GimbalDrive__SIO_CFG) */

/* Interrupt Registers */
#if defined(Pin_Debug_GimbalDrive__INTSTAT)
    #define Pin_Debug_GimbalDrive_INTSTAT            (* (reg8 *) Pin_Debug_GimbalDrive__INTSTAT)
    #define Pin_Debug_GimbalDrive_SNAP               (* (reg8 *) Pin_Debug_GimbalDrive__SNAP)
    
	#define Pin_Debug_GimbalDrive_0_INTTYPE_REG 		(* (reg8 *) Pin_Debug_GimbalDrive__0__INTTYPE)
#endif /* (Pin_Debug_GimbalDrive__INTSTAT) */

#endif /* CY_PSOC5A... */

#endif /*  CY_PINS_Pin_Debug_GimbalDrive_H */


/* [] END OF FILE */
