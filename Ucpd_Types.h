/**
 * \author Mr.Nobody
 * \defgroup Ucpd Ucpd
 * \brief Ucpd module
 */

/**
 * \author Mr.Nobody
 * \file Ucpd_Types.h
 * \ingroup Ucpd
 * \brief Ucpd module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through the Port file. STM32H5 has one UCPD
 * instance (UCPD1) on every line except STM32H503 (see the module README
 * availability table); on STM32H503 every public function of the module only
 * returns UCPD_REQUEST_ERROR.
 *
 */

#ifndef UCPD_UCPD_TYPES_H
#define UCPD_UCPD_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
#include "Nvic_Port.h"                      /* NVIC Port module definitions   */
#include "Gpdma_Port.h"                     /* GPDMA Port module definitions  */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define UCPD_NULL_PTR                           ( ( void* ) 0u )

/** Largest payload (header and data objects, without CRC) of one PD message in bytes (extended message) */
#define UCPD_PAYLOAD_SIZE_MAX                   ( 262u )

/** Port identification bit offset in an encoded pin value */
#define UCPD_BIT_MASK_PORT_BIT_OFFSET           ( 10u )

/** Pin identification bit offset in an encoded pin value */
#define UCPD_BIT_MASK_PIN_BIT_OFFSET            ( 5u )

/** Alternate function identification bit offset in an encoded pin value */
#define UCPD_BIT_MASK_AF_BIT_OFFSET             ( 0u )

/** Mask of one identification field of an encoded pin value */
#define UCPD_BIT_MASK_FIELD                     ( 0x1Fu )

/* ========================== EXPORTED MACROS ================================ */

/** Encode a pin configuration into a single bit-mask */
#define UCPD_PIN_BIT_MASK_ENCODE( PORT_ID, PIN_ID, AF_ID ) \
            ( ( (uint32_t)(PORT_ID) << UCPD_BIT_MASK_PORT_BIT_OFFSET ) | \
              ( (uint32_t)(PIN_ID)  << UCPD_BIT_MASK_PIN_BIT_OFFSET  ) | \
              ( (uint32_t)(AF_ID)   << UCPD_BIT_MASK_AF_BIT_OFFSET   )   )

/** Extract the port identification from an encoded pin value */
#define UCPD_BIT_MASK_DECODE_PORT( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> UCPD_BIT_MASK_PORT_BIT_OFFSET ) & UCPD_BIT_MASK_FIELD )

/** Extract the pin identification from an encoded pin value */
#define UCPD_BIT_MASK_DECODE_PIN( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> UCPD_BIT_MASK_PIN_BIT_OFFSET ) & UCPD_BIT_MASK_FIELD )

/** Extract the alternate function identification from an encoded pin value */
#define UCPD_BIT_MASK_DECODE_AF( CODED_VAL ) \
            ( ( (uint32_t)(CODED_VAL) >> UCPD_BIT_MASK_AF_BIT_OFFSET ) & UCPD_BIT_MASK_FIELD )

/* ============================== TYPEDEFS ================================== */

/** Type signaling major version of SW module */
typedef uint8_t ucpd_MajorVersion_t;

/** Type signaling minor version of SW module */
typedef uint8_t ucpd_MinorVersion_t;

/** Type signaling patch version of SW module */
typedef uint8_t ucpd_PatchVersion_t;

/** Module version */
typedef struct
{
    ucpd_MajorVersion_t Major; /**< Major version number */
    ucpd_MinorVersion_t Minor; /**< Minor version number */
    ucpd_PatchVersion_t Patch; /**< Patch version number */
}   ucpd_ModuleVersion_t;

/** Result of a module request */
typedef enum
{
    UCPD_REQUEST_OK    = 0u,                /**< The request succeeded */
    UCPD_REQUEST_ERROR                      /**< The request failed (bad parameter, bad state, hardware timeout) */
}   ucpd_RequestState_t;

/** Generic active / inactive function state of the module */
typedef enum
{
    UCPD_FUNCTION_INACTIVE = 0u,            /**< The function is inactive */
    UCPD_FUNCTION_ACTIVE                    /**< The function is active */
}   ucpd_FunctionState_t;

/** Generic active / inactive flag state of the module */
typedef enum
{
    UCPD_FLAG_INACTIVE = 0u,                /**< The flag is not set */
    UCPD_FLAG_ACTIVE                        /**< The flag is set */
}   ucpd_FlagState_t;

/* ========================= PIN ENUMERATIONS, EARLY ========================= */
/* Ucpd_Pins.h uses the bit-mask encode macro defined just above and its item
 * (ucpd_FrsTxPin_t) is used by ucpd_Config_t below. */
#include "Ucpd_Pins.h"                       /* Generated pin enumerations     */

/** Power role of the port */
typedef enum
{
    UCPD_ROLE_SINK = 0u,                    /**< Rd on both CC lines, takes the power */
    UCPD_ROLE_SOURCE,                       /**< Rp on both CC lines, offers the power */
    UCPD_ROLE_DRP,                          /**< Toggles Rp and Rd with the configured periods while not attached */
    UCPD_ROLE_CNT                           /**< Number of role items */
}   ucpd_Role_t;

/** Current advertised by a source with the Rp pull-up */
typedef enum
{
    UCPD_RP_DEFAULT = 0u,                   /**< Default USB current */
    UCPD_RP_1_5A,                           /**< 1.5 A at 5 V */
    UCPD_RP_3_0A,                           /**< 3.0 A at 5 V */
    UCPD_RP_CNT                             /**< Number of Rp value items */
}   ucpd_RpValue_t;

/** State of a CC line as the partner presents it (debounced by the hardware) */
typedef enum
{
    UCPD_CC_STATE_OPEN = 0u,                /**< Nothing is connected */
    UCPD_CC_STATE_RA,                       /**< The partner presents Ra (VCONN powered cable), seen by a source only */
    UCPD_CC_STATE_RD,                       /**< The partner presents Rd (a sink), seen by a source only */
    UCPD_CC_STATE_RP_DEFAULT,               /**< The partner presents Rp of the default USB current (sink only) */
    UCPD_CC_STATE_RP_1_5A,                  /**< The partner presents Rp of 1.5 A, seen by a sink only */
    UCPD_CC_STATE_RP_3_0A,                  /**< The partner presents Rp of 3.0 A, seen by a sink only */
    UCPD_CC_STATE_CNT                       /**< Number of CC state items */
}   ucpd_CcState_t;

/** CC line which carries the communication, the other one is VCONN */
typedef enum
{
    UCPD_ORIENTATION_NONE = 0u,             /**< No partner attached */
    UCPD_ORIENTATION_CC1,                   /**< The communication runs on CC1 */
    UCPD_ORIENTATION_CC2,                   /**< The communication runs on CC2 */
    UCPD_ORIENTATION_CNT                    /**< Number of orientation items */
}   ucpd_Orientation_t;

/** Transfer mode of the PD data */
typedef enum
{
    UCPD_XFER_MODE_ISR = 0u,                /**< The byte level interrupts move the data */
    UCPD_XFER_MODE_DMA,                     /**< The Gpdma channels move the data */
    UCPD_XFER_MODE_CNT                      /**< Number of transfer mode items */
}   ucpd_XferMode_t;

/** Ordered set of a PD message (the hard reset has its own request, the debug sets are not supported) */
typedef enum
{
    UCPD_ORDSET_SOP = 0u,                   /**< SOP, the message to the port partner */
    UCPD_ORDSET_SOP_P,                      /**< SOP', the message to the cable plug */
    UCPD_ORDSET_SOP_PP,                     /**< SOP'', the message to the second cable plug */
    UCPD_ORDSET_CABLE_RESET,                /**< Cable reset (received only, it is sent by Ucpd_Set_CableReset) */
    UCPD_ORDSET_CNT                         /**< Number of ordered set items */
}   ucpd_OrderedSet_t;

/** Result of the CRC check of a received message */
typedef enum
{
    UCPD_CRC_STATUS_OK = 0u,                /**< The CRC is correct */
    UCPD_CRC_STATUS_ERROR,                  /**< The CRC is wrong or the message is truncated, discard the data */
    UCPD_CRC_STATUS_CNT                     /**< Number of CRC status items */
}   ucpd_CrcStatus_t;

/** Result reported by the transmit callback */
typedef enum
{
    UCPD_TX_RESULT_SENT = 0u,               /**< The message is sent */
    UCPD_TX_RESULT_DISCARDED,               /**< The message is discarded (reception or noise), send it again */
    UCPD_TX_RESULT_ABORTED,                 /**< The message is aborted by a hard reset */
    UCPD_TX_RESULT_HARD_RESET_SENT,         /**< The hard reset is sent */
    UCPD_TX_RESULT_HARD_RESET_DISCARDED,    /**< The hard reset is discarded, request it again */
    UCPD_TX_RESULT_CNT                      /**< Number of transmit result items */
}   ucpd_TxResult_t;

/** State of the transmitter */
typedef enum
{
    UCPD_TX_STATE_IDLE = 0u,                /**< No transmission is running */
    UCPD_TX_STATE_BUSY,                     /**< A message, a reset or a transfer is running */
    UCPD_TX_STATE_CNT                       /**< Number of transmitter state items */
}   ucpd_TxState_t;

/** Bit mask of the ordered sets the receiver detects */
typedef uint16_t ucpd_RxMask_t;

/** Receiver detects SOP */
#define UCPD_RX_MASK_SOP                        ( 0x0001u )

/** Receiver detects SOP' */
#define UCPD_RX_MASK_SOP_P                      ( 0x0002u )

/** Receiver detects SOP'' */
#define UCPD_RX_MASK_SOP_PP                     ( 0x0004u )

/** Receiver detects the hard reset */
#define UCPD_RX_MASK_HARD_RESET                 ( 0x0008u )

/** Receiver detects the cable reset */
#define UCPD_RX_MASK_CABLE_RESET                ( 0x0010u )

/** Receiver detects all supported ordered sets */
#define UCPD_RX_MASK_ALL                        ( UCPD_RX_MASK_SOP        | \
                                                  UCPD_RX_MASK_SOP_P      | \
                                                  UCPD_RX_MASK_SOP_PP     | \
                                                  UCPD_RX_MASK_HARD_RESET | \
                                                  UCPD_RX_MASK_CABLE_RESET  )

/** Error bit mask type reported to \ref ucpd_ErrorCallback_t */
typedef uint32_t ucpd_ErrorMask_t;

/** Receive overrun: the data were not read in time */
#define UCPD_ERROR_RX_OVERRUN                   ( 0x00000001u )

/** Transmit underrun: the data were not written in time, the message is sent with a wrong CRC */
#define UCPD_ERROR_TX_UNDERRUN                  ( 0x00000002u )

/** The received message is longer than the receive buffer, the rest is lost */
#define UCPD_ERROR_RX_BUFFER                    ( 0x00000004u )

/** Gpdma transfer error */
#define UCPD_ERROR_DMA                          ( 0x00000008u )

/** One byte of a message */
typedef uint8_t ucpd_Data_t;

/** Count of the bytes of a message */
typedef uint16_t ucpd_DataCnt_t;

/** Count of Ucpd_Task calls, the time unit of the DRP periods */
typedef uint16_t ucpd_DrpTicks_t;

/** Interrupt priority type of the instance (forwarded to Nvic) */
typedef nvic_IrqPrio_t ucpd_IrqPrio_t;

/** DMA peripheral identification type (forwarded to Gpdma) */
typedef gpdma_PeriphId_t ucpd_DmaPeriphId_t;

/** DMA channel identification type (forwarded to Gpdma) */
typedef gpdma_ChannelId_t ucpd_DmaChannelId_t;

/** DMA channel priority type (forwarded to Gpdma) */
typedef gpdma_Priority_t ucpd_DmaPriority_t;

/** PD message: the payload is the header (2 bytes) and the data objects (4 bytes each), without the CRC */
typedef struct
{
    ucpd_OrderedSet_t    OrderedSet; /**< Ordered set (start of the packet)                       */
    const ucpd_Data_t *  Data;       /**< Header and data objects as bytes, least significant first */
    ucpd_DataCnt_t       Length;     /**< Count of the bytes of Data (2 for a control message)    */
}   ucpd_PdMessage_t;

/** Callback reporting an attach or a detach: the state of the CC line which carries the communication
 *  and the orientation (UCPD_CC_STATE_OPEN and UCPD_ORIENTATION_NONE on a detach) */
typedef void ( *ucpd_ConnectionCallback_t )( ucpd_CcState_t ccState, ucpd_Orientation_t orientation );

/** Callback delivering a received message, the data are valid during the call only (the buffer is reused) */
typedef void ( *ucpd_PdRxCallback_t )( const ucpd_PdMessage_t * const message, ucpd_CrcStatus_t crcStatus );

/** Callback reporting the end of a transmission */
typedef void ( *ucpd_PdTxCallback_t )( ucpd_TxResult_t result );

/** Callback reporting a received hard reset */
typedef void ( *ucpd_HardResetCallback_t )( void );

/** Callback reporting a fast role swap signal received from the partner */
typedef void ( *ucpd_FrsCallback_t )( void );

/** Callback reporting an error, see UCPD_ERROR_* for errorMask */
typedef void ( *ucpd_ErrorCallback_t )( ucpd_ErrorMask_t errorMask );

/** Configuration structure of the UCPD instance, see Ucpd_Init / Ucpd_Get_DefaultConfig */
typedef struct
{
    ucpd_Role_t                Role;             /**< Power role                                                 */
    ucpd_RpValue_t             RpValue;          /**< Current advertised while the port is a source               */
    ucpd_DrpTicks_t            DrpSourceTicks;   /**< DRP: time of Rp while not attached (Ucpd_Task calls)        */
    ucpd_DrpTicks_t            DrpSinkTicks;     /**< DRP: time of Rd while not attached (Ucpd_Task calls)        */
    ucpd_RxMask_t              RxMask;           /**< Ordered sets detected by the receiver (UCPD_RX_MASK_*)      */
    ucpd_XferMode_t            XferMode;         /**< Interrupt or DMA transfer of the PD data                    */
    ucpd_IrqPrio_t             IrqPriority;      /**< NVIC priority of the interrupt                              */
    ucpd_DmaPeriphId_t         DmaPeriphId;      /**< Gpdma peripheral of the transfers (DMA mode only)           */
    ucpd_DmaChannelId_t        DmaTxChannelId;   /**< Gpdma channel of the transmit data (DMA mode only)          */
    ucpd_DmaChannelId_t        DmaRxChannelId;   /**< Gpdma channel of the receive data (DMA mode only)           */
    ucpd_DmaPriority_t         DmaPriority;      /**< Gpdma channel priority (DMA mode only)                      */
    ucpd_FrsTxPin_t            FrsTxPin;         /**< UCPD1_FRSTX pin, UCPD_FRSTX_PIN_UNUSED when FRS is not used */
    ucpd_ConnectionCallback_t  ConnectionCallback; /**< May be UCPD_NULL_PTR                                      */
    ucpd_PdRxCallback_t        PdRxCallback;     /**< May be UCPD_NULL_PTR                                        */
    ucpd_PdTxCallback_t        PdTxCallback;     /**< May be UCPD_NULL_PTR                                        */
    ucpd_HardResetCallback_t   HardResetCallback;/**< May be UCPD_NULL_PTR                                        */
    ucpd_FrsCallback_t         FrsCallback;      /**< May be UCPD_NULL_PTR                                        */
    ucpd_ErrorCallback_t       ErrorCallback;    /**< May be UCPD_NULL_PTR                                        */
}   ucpd_Config_t;

#endif /* UCPD_UCPD_TYPES_H */
