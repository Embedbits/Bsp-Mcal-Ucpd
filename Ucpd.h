/**
 * \author Mr.Nobody
 * \file Ucpd.h
 * \ingroup Ucpd
 * \brief Ucpd module private declarations
 *
 * Internal state and helpers of the module, not part of the public interface
 * (Ucpd_Port.h). Shared between Ucpd.c and the unit tests.
 *
 */

#ifndef UCPD_UCPD_H
#define UCPD_UCPD_H
/* ============================== INCLUDES ================================== */
#include "Ucpd_Port.h"                       /* Own port file include          */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Smallest payload of a PD message in bytes (the header of a control message) */
#define UCPD_PAYLOAD_SIZE_MIN                   ( 2u )

/* ============================== TYPEDEFS ================================== */

/** Run-time state of the UCPD instance */
typedef struct
{
    ucpd_FunctionState_t Initialized;   /**< Instance configured by Ucpd_Init                                    */
    ucpd_Config_t        Config;        /**< Copy of the configuration passed to Ucpd_Init                       */
    uint32_t             Cfg1Clock;     /**< Clock fields of UCPD_CFG1 derived from the kernel clock             */
    ucpd_Role_t          ActiveRole;    /**< Role of the CC lines now (UCPD_ROLE_SINK or UCPD_ROLE_SOURCE)       */
    ucpd_Orientation_t   Orientation;   /**< Attached orientation as the last Type-C event evaluated it          */
    ucpd_CcState_t       CommCcState;   /**< State of the communication CC line as the last event evaluated it   */
    ucpd_DrpTicks_t      DrpTickCnt;    /**< Ucpd_Task calls since the last DRP toggle                           */
    ucpd_FunctionState_t FrsActive;     /**< FRS detection enabled                                               */
    ucpd_FunctionState_t RxActive;      /**< Receiver armed by Ucpd_Set_PdRxStart                                */
    ucpd_FunctionState_t RxInProgress;  /**< A message is being received (between ordered set and message end)  */
    ucpd_Data_t *        RxBuffer;      /**< Receive buffer                                                      */
    ucpd_DataCnt_t       RxBufferSize;  /**< Size of the receive buffer                                          */
    ucpd_DataCnt_t       RxIdx;         /**< Count of the bytes received in the interrupt mode                   */
    ucpd_OrderedSet_t    RxOrderedSet;  /**< Ordered set of the message being received                           */
    ucpd_TxState_t       TxState;       /**< State of the transmitter                                            */
    ucpd_FunctionState_t TxHardReset;   /**< The running transmission is a hard reset                            */
    const ucpd_Data_t *  TxData;        /**< Data of the message being transmitted                               */
    ucpd_DataCnt_t       TxLength;      /**< Count of the bytes of the message being transmitted                 */
    ucpd_DataCnt_t       TxIdx;         /**< Count of the bytes written in the interrupt mode                    */
}   ucpd_InstanceData_t;

/* ========================= EXPORTED VARIABLES ============================= */
/* ======================== EXPORTED FUNCTIONS ============================== */

ucpd_RequestState_t    UcpdPriv_Get_Instance          ( ucpd_InstanceData_t ** const instance );

#endif /* UCPD_UCPD_H */
