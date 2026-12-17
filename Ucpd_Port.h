/**
 * \author Mr.Nobody
 * \file Ucpd_Port.h
 * \ingroup Ucpd
 * \brief Ucpd module public interface header file
 *
 * This file contains the public interface of the module, identical for all
 * supported families. Include this file to use the module from an application
 * or from another module. Every function is documented at its definition in
 * Ucpd.c (on STM32H503, which has no UCPD peripheral, every function only
 * returns UCPD_REQUEST_ERROR).
 *
 */

#ifndef UCPD_UCPD_PORT_H
#define UCPD_UCPD_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Ucpd_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */
/* ========================= SYMBOLIC CONSTANTS ============================= */
/* ========================= EXPORTED MACROS ================================ */
/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

/* --------------------------- Module management ----------------------------- */

ucpd_ModuleVersion_t    Ucpd_Get_ModuleVersion     ( void );

ucpd_RequestState_t     Ucpd_Init                  ( const ucpd_Config_t * const ucpdConfig );
ucpd_RequestState_t     Ucpd_Deinit                ( void );
void                    Ucpd_Task                  ( void );

ucpd_RequestState_t     Ucpd_Get_DefaultConfig     ( ucpd_Config_t * const ucpdConfig );

/* -------------------------------- CC lines ---------------------------------- */

ucpd_RequestState_t     Ucpd_Set_Role              ( ucpd_Role_t role );
ucpd_RequestState_t     Ucpd_Get_Role              ( ucpd_Role_t * const role );
ucpd_RequestState_t     Ucpd_Set_RpValue           ( ucpd_RpValue_t rpValue );
ucpd_RequestState_t     Ucpd_Get_RpValue           ( ucpd_RpValue_t * const rpValue );
ucpd_RequestState_t     Ucpd_Get_CcState           ( ucpd_CcState_t * const cc1State, ucpd_CcState_t * const cc2State );
ucpd_RequestState_t     Ucpd_Get_Orientation       ( ucpd_Orientation_t * const orientation );
ucpd_RequestState_t     Ucpd_Set_DeadBatteryInactive ( void );

/* ---------------------------- Power Delivery -------------------------------- */

ucpd_RequestState_t     Ucpd_Set_PdRxStart         ( ucpd_Data_t * const buffer, ucpd_DataCnt_t bufferSize );
ucpd_RequestState_t     Ucpd_Set_PdRxStop          ( void );
ucpd_RequestState_t     Ucpd_Set_PdTxStart         ( const ucpd_PdMessage_t * const message );
ucpd_RequestState_t     Ucpd_Get_PdTxState         ( ucpd_TxState_t * const txState );
ucpd_RequestState_t     Ucpd_Set_RxOrderedSetMask  ( ucpd_RxMask_t rxMask );
ucpd_RequestState_t     Ucpd_Set_HardReset         ( void );
ucpd_RequestState_t     Ucpd_Set_CableReset        ( void );

/* ----------------------------- Fast role swap ------------------------------- */

ucpd_RequestState_t     Ucpd_Set_FrsActive         ( void );
ucpd_RequestState_t     Ucpd_Set_FrsInactive       ( void );
ucpd_RequestState_t     Ucpd_Set_FrsSignal         ( void );

/* -------------------------------- Interrupts -------------------------------- */

ucpd_RequestState_t     Ucpd_Set_IrqPriority       ( ucpd_IrqPrio_t irqPriority );
ucpd_RequestState_t     Ucpd_Get_IrqPriority       ( ucpd_IrqPrio_t * const irqPriority );

/* ------------------------------------ Pins ----------------------------------- */

ucpd_RequestState_t     Ucpd_InitFrsTxGpio         ( ucpd_FrsTxPin_t frsTxPin );

#ifdef __cplusplus
}
#endif

#endif /* UCPD_UCPD_PORT_H */
