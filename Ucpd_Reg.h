/**
 * \author Mr.Nobody
 * \file Ucpd_Reg.h
 * \ingroup Ucpd
 * \brief Ucpd module Reg component header file.
 *
 * This component contains functionality for register operations. It is private
 * to the module (the register access is not shared with other modules).
 *
 */

#ifndef UCPD_UCPD_REG_H
#define UCPD_UCPD_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Ucpd_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */

/** \brief List of UCPD registers used by the module */
typedef enum
{
    UCPD_REG_CFG1   = 0u, /**< UCPD configuration register 1 (writable with UCPDEN = 0 only, holds UCPDEN) */
    UCPD_REG_CFG2       , /**< UCPD configuration register 2 (writable with UCPDEN = 0 only)               */
    UCPD_REG_CR         , /**< UCPD control register                                                       */
    UCPD_REG_IMR        , /**< UCPD interrupt mask register                                                */
    UCPD_REG_SR         , /**< UCPD status register (read only)                                            */
    UCPD_REG_ICR        , /**< UCPD interrupt flag clear register (write only)                             */
    UCPD_REG_TX_ORDSET  , /**< UCPD Tx ordered set type register                                           */
    UCPD_REG_TX_PAYSZ   , /**< UCPD Tx payload size register                                               */
    UCPD_REG_TXDR       , /**< UCPD Tx data register (write only)                                          */
    UCPD_REG_RX_ORDSET  , /**< UCPD Rx ordered set type register (read only)                               */
    UCPD_REG_RX_PAYSZ   , /**< UCPD Rx payload size register (read only)                                   */
    UCPD_REG_RXDR       , /**< UCPD Rx data register (read only, a read clears RXNE)                       */
    UCPD_REG_CNT          /**< Count of available UCPD registers                                           */
}   ucpd_RegId_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */
/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                        Ucpd_Set_RegBit             ( ucpd_RegId_t regId, uint32_t bitMask );
void                        Ucpd_Reset_RegBit           ( ucpd_RegId_t regId, uint32_t bitMask );
uint32_t                    Ucpd_Get_RegBit             ( ucpd_RegId_t regId, uint32_t bitMask );

void                        Ucpd_Set_RegVal             ( ucpd_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Ucpd_Get_RegVal             ( ucpd_RegId_t regId, uint32_t regMask );

void                        Ucpd_Set_RegWrite           ( ucpd_RegId_t regId, uint32_t regValue );

uint32_t                    Ucpd_Reg_Get_TxDataRegAddr  ( void );
uint32_t                    Ucpd_Reg_Get_RxDataRegAddr  ( void );

/* ----------------------------- Register protocol -------------------------- */

ucpd_RequestState_t         Ucpd_Reg_Set_Enable         ( void );
ucpd_RequestState_t         Ucpd_Reg_Set_Disable        ( void );
ucpd_FunctionState_t        Ucpd_Reg_Get_EnableState    ( void );

#ifdef __cplusplus
}
#endif

#endif /* UCPD_UCPD_REG_H */
