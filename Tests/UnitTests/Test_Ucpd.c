/**
 * \author Mr.Nobody
 * \file Test_Ucpd.c
 * \ingroup Ucpd
 * \brief Unit tests of the Ucpd module (STM32H5).
 *
 * Ucpd.c and Ucpd_Reg.c are compiled unchanged with the real CMSIS registers emulated by
 * RegMem (plain host memory); Rcc, Nvic, Gpio, Gpdma and Cache are mocked by CMock. On the line
 * without a UCPD peripheral (H503) every public function checks the CMSIS definition UCPD1 and only
 * returns UCPD_REQUEST_ERROR - the tests of this file compile and run on all lines, the test of the
 * missing peripheral is ignored where UCPD1 exists and every UCPD specific test is ignored on H503.
 *
 * The interrupt handler is registered through the mocked Nvic module; the tests take it from the
 * registration (UtUcpd_NvicSetHandlerStub) and call it after presetting UCPD_SR.
 *
 * \note  Emulated registers are plain RAM: UCPD_SR (hardware set, read only), the write-only UCPD_ICR
 *        (set-to-clear) and the self-clearing control bits (TXSEND, TXHRST, FRSTX) are not modeled with
 *        their hardware behavior. A test that needs a status flag presets UCPD1->SR directly, a test of
 *        a sent command reads the control bit that stays set in the emulated register. UCPD_RXDR keeps
 *        the preset value, so every received byte of a test is the value preset before the interrupt.
 *        UCPD_CFG1 / the other registers are writable at any time, the rule "writable only while
 *        UCPDEN = 0 / 1" is not checked by the emulation.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Ucpd_Port.h"                      /* Module under test (public)     */
#include "Ucpd.h"                           /* Module under test (private)    */
#include "Ucpd_Reg.h"                       /* Register access (private)      */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock              */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
#include "MockCache_Port.h"                 /* Cache module mock              */
#include "Stm32.h"                          /* UCPD registers definition      */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(UCPD1)

static nvic_RequestState_t  UtUcpd_NvicSetHandlerStub   ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static gpdma_RequestState_t UtUcpd_GpdmaInitStub        ( gpdma_ConfigStruct_t * const configStruct,
                                                          int callCnt );
static void                 UtUcpd_ConnectionCallback   ( ucpd_CcState_t ccState,
                                                          ucpd_Orientation_t orientation );
static void                 UtUcpd_PdRxCallback         ( const ucpd_PdMessage_t * const message,
                                                          ucpd_CrcStatus_t crcStatus );
static void                 UtUcpd_PdTxCallback         ( ucpd_TxResult_t result );
static void                 UtUcpd_HardResetCallback    ( void );
static void                 UtUcpd_FrsCallback          ( void );
static void                 UtUcpd_ErrorCallback        ( ucpd_ErrorMask_t errorMask );

static ucpd_Config_t        UtUcpd_Get_Config           ( ucpd_Role_t role,
                                                          ucpd_XferMode_t xferMode );
static void                 UtUcpd_Expect_Init          ( const ucpd_Config_t * const config,
                                                          rcc_OscDiv_t hsiDiv );
static void                 UtUcpd_Do_Init              ( ucpd_Role_t role,
                                                          ucpd_XferMode_t xferMode );
static void                 UtUcpd_Set_Attached         ( ucpd_Orientation_t orientation );
static void                 UtUcpd_Run_Isr              ( uint32_t srValue );
static uint32_t             UtUcpd_Get_VState           ( uint32_t cc1VState,
                                                          uint32_t cc2VState );
static uint32_t             UtUcpd_Get_Cfg1             ( uint32_t pscValue,
                                                          uint32_t rxMask );
static void                 UtUcpd_Expect_RxArm         ( void );
static void                 UtUcpd_Expect_TxStart       ( void );
static void                 UtUcpd_Start_Rx             ( void );
static void                 UtUcpd_Receive_Message      ( uint32_t ordSetCode,
                                                          uint32_t payloadSize,
                                                          uint32_t errorFlag );

#endif /* UCPD1 */

/* ========================== SYMBOLIC CONSTANTS ============================= */

/** NVIC priority used by the tests */
#define UT_UCPD_IRQ_PRIO                    ( 5u )

/** HSI divider of the reset state (kernel clock 32 MHz) */
#define UT_UCPD_HSI_DIV_2                   ( 2u )

/** HSI divider 1 (kernel clock 64 MHz) */
#define UT_UCPD_HSI_DIV_1                   ( 1u )

/** HSI divider 8 (kernel clock 8 MHz) */
#define UT_UCPD_HSI_DIV_8                   ( 8u )

/** HSI divider 64 (kernel clock 1 MHz, too slow for the PD clock) */
#define UT_UCPD_HSI_DIV_64                  ( 64u )

/** Prescaler field value that brings 32 MHz to 8 MHz */
#define UT_UCPD_PSC_32MHZ                   ( 2u )

/** Prescaler field value that brings 64 MHz to 8 MHz */
#define UT_UCPD_PSC_64MHZ                   ( 3u )

/** Prescaler field value of the 8 MHz kernel clock (bypass) */
#define UT_UCPD_PSC_8MHZ                    ( 0u )

/** Half bit divider field of the 8 MHz PD clock (ratio 13) */
#define UT_UCPD_HBITCLKDIV_8MHZ             ( 12u )

/** Transition window field written by the module */
#define UT_UCPD_TRANSWIN                    ( 9u )

/** Inter-frame gap field written by the module */
#define UT_UCPD_IFRGAP                      ( 14u )

/** Size of the receive buffer of the tests */
#define UT_UCPD_BUFFER_SIZE                 ( 16u )

/** Size of the receive buffer that is smaller than the received message */
#define UT_UCPD_BUFFER_SIZE_SMALL           ( 2u )

/** Length of the transmitted message of the tests (header and one data object) */
#define UT_UCPD_MESSAGE_LENGTH              ( 6u )

/** Length of the received message of the tests (header only) */
#define UT_UCPD_RX_LENGTH                   ( 2u )

/** Length that exceeds the largest payload */
#define UT_UCPD_MESSAGE_LENGTH_TOO_LONG     ( UCPD_PAYLOAD_SIZE_MAX + 1u )

/** Length that is below the smallest payload */
#define UT_UCPD_MESSAGE_LENGTH_TOO_SHORT    ( 1u )

/** Value of the Type-C voltage state: lowest */
#define UT_UCPD_VSTATE_0                    ( 0u )

/** Value of the Type-C voltage state: low */
#define UT_UCPD_VSTATE_1                    ( 1u )

/** Value of the Type-C voltage state: high */
#define UT_UCPD_VSTATE_2                    ( 2u )

/** Value of the Type-C voltage state: highest */
#define UT_UCPD_VSTATE_3                    ( 3u )

/** Byte received by the interrupt mode tests */
#define UT_UCPD_RX_BYTE                     ( 0xA5u )

/** Ordered set code of the received SOP */
#define UT_UCPD_RX_ORDSET_SOP               ( 0u )

/** Ordered set code of the received SOP' */
#define UT_UCPD_RX_ORDSET_SOP_P             ( 1u )

/** Ordered set code of the received SOP'' */
#define UT_UCPD_RX_ORDSET_SOP_PP            ( 2u )

/** Ordered set code of the received cable reset */
#define UT_UCPD_RX_ORDSET_CABLE_RESET       ( 5u )

/** Ordered set code the hardware reports for a reserved value */
#define UT_UCPD_RX_ORDSET_RESERVED          ( 7u )

/** Period (calls of Ucpd_Task) of the DRP test */
#define UT_UCPD_DRP_PERIOD                  ( 3u )

/** Ordered set SOP as the module writes it (K-codes Sync-1 x3, Sync-2) */
#define UT_UCPD_TX_ORDSET_SOP               ( 0x0008E318u )

/** Ordered set SOP' as the module writes it (K-codes Sync-1 x2, Sync-3 x2) */
#define UT_UCPD_TX_ORDSET_SOP_P             ( 0x00031B18u )

/** Ordered set SOP'' as the module writes it (K-codes Sync-1, Sync-3, Sync-1, Sync-3) */
#define UT_UCPD_TX_ORDSET_SOP_PP            ( 0x000360D8u )

/** Rx mask used by the mask test (SOP and hard reset only) */
#define UT_UCPD_RX_MASK_TEST                ( UCPD_RX_MASK_SOP | UCPD_RX_MASK_HARD_RESET )

/** Mask that has a bit of an unsupported ordered set */
#define UT_UCPD_RX_MASK_INVALID             ( 0x0100u )

/** Value of a sentinel that proves an output parameter stays unchanged */
#define UT_UCPD_UNTOUCHED_VALUE             ( 77u )

/** Count of the callback calls of the tests that expect two */
#define UT_UCPD_CALL_CNT_2                  ( 2u )

/** Count of the callback calls of the tests that expect three */
#define UT_UCPD_CALL_CNT_3                  ( 3u )

/** Index of the second byte of a message */
#define UT_UCPD_SECOND_BYTE                 ( 1u )

/** Count of the interrupts that run after the last byte of the message is written */
#define UT_UCPD_TXIS_EXTRA_CNT              ( 3u )

/** Transmit data of the tests: the header and one data object */
static const ucpd_Data_t utUcpd_TxData[ UT_UCPD_MESSAGE_LENGTH ] = { 0x41u, 0x12u, 0x01u, 0x02u, 0x03u, 0x04u };

/* ========================== LOCAL VARIABLES =============================== */

#if defined(UCPD1)

/** Interrupt handler registered by the module */
static nvic_IsrCallback_t     utUcpd_Isr;

/** Error handler of the transfer channel registered by the module */
static gpdma_IsrErrCallback_t * utUcpd_DmaErrorIsr;

/** Receive buffer of the tests */
static ucpd_Data_t            utUcpd_RxBuffer[ UT_UCPD_BUFFER_SIZE ];

/** Copy of the data of the last received message */
static ucpd_Data_t            utUcpd_RxCopy[ UT_UCPD_BUFFER_SIZE ];

/** Count of the connection callback calls */
static uint32_t               utUcpd_ConnectionCnt;

/** CC state of the last connection callback */
static ucpd_CcState_t         utUcpd_ConnectionCcState;

/** Orientation of the last connection callback */
static ucpd_Orientation_t     utUcpd_ConnectionOrientation;

/** Count of the receive callback calls */
static uint32_t               utUcpd_RxCnt;

/** Ordered set of the last received message */
static ucpd_OrderedSet_t      utUcpd_RxOrderedSet;

/** Length of the last received message */
static ucpd_DataCnt_t         utUcpd_RxLength;

/** CRC status of the last received message */
static ucpd_CrcStatus_t       utUcpd_RxCrcStatus;

/** Count of the transmit callback calls */
static uint32_t               utUcpd_TxCnt;

/** Result of the last transmit callback */
static ucpd_TxResult_t        utUcpd_TxResult;

/** Count of the hard reset callback calls */
static uint32_t               utUcpd_HardResetCnt;

/** Count of the FRS callback calls */
static uint32_t               utUcpd_FrsCnt;

/** Count of the error callback calls */
static uint32_t               utUcpd_ErrorCnt;

/** Error mask of the last error callback */
static ucpd_ErrorMask_t       utUcpd_ErrorMask;

/** Kernel clock divider the Rcc mock returns */
static rcc_OscDiv_t           utUcpd_HsiDiv;

/** Priority the Nvic mock returns */
static nvic_IrqPrio_t         utUcpd_NvicPrio;

#endif /* UCPD1 */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

#if defined(UCPD1)
    utUcpd_Isr                   = UCPD_NULL_PTR;
    utUcpd_DmaErrorIsr           = UCPD_NULL_PTR;
    utUcpd_ConnectionCnt         = 0u;
    utUcpd_ConnectionCcState     = UCPD_CC_STATE_CNT;
    utUcpd_ConnectionOrientation = UCPD_ORIENTATION_CNT;
    utUcpd_RxCnt                 = 0u;
    utUcpd_RxOrderedSet          = UCPD_ORDSET_CNT;
    utUcpd_RxLength              = 0u;
    utUcpd_RxCrcStatus           = UCPD_CRC_STATUS_CNT;
    utUcpd_TxCnt                 = 0u;
    utUcpd_TxResult              = UCPD_TX_RESULT_CNT;
    utUcpd_HardResetCnt          = 0u;
    utUcpd_FrsCnt                = 0u;
    utUcpd_ErrorCnt              = 0u;
    utUcpd_ErrorMask             = 0u;
    utUcpd_HsiDiv                = UT_UCPD_HSI_DIV_2;
    utUcpd_NvicPrio              = 0u;

    Nvic_Set_PeriphIrq_Handler_Stub( UtUcpd_NvicSetHandlerStub );
    Gpdma_Init_Stub( UtUcpd_GpdmaInitStub );
#endif /* UCPD1 */
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Ucpd_Get_ModuleVersion() returns the version of the module.
 *
 * \par Expected results
 * - Version is 0.1.0.
 */
void Ut_Ucpd_Get_ModuleVersion_Call_ReturnsVersion( void )
{
    const ucpd_ModuleVersion_t version = Ucpd_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 0u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 1u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ======================== PERIPHERAL MISSING ============================== */

/**
 * \brief   Every function of the module returns the error on a line without the UCPD peripheral.
 *
 * \par Expected results
 * - Every request returns UCPD_REQUEST_ERROR, the output parameters stay unchanged, Ucpd_Task() returns.
 * - On a line with the peripheral the test is ignored.
 */
void Ut_Ucpd_AllFunctions_NoPeripheral_ReturnError( void )
{
#if !defined(UCPD1)
    ucpd_Config_t      config;
    ucpd_Role_t        role        = (ucpd_Role_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_RpValue_t     rpValue     = (ucpd_RpValue_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_CcState_t     cc1State    = (ucpd_CcState_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_CcState_t     cc2State    = (ucpd_CcState_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_Orientation_t orientation = (ucpd_Orientation_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_TxState_t     txState     = (ucpd_TxState_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_IrqPrio_t     irqPriority = UT_UCPD_UNTOUCHED_VALUE;
    ucpd_Data_t        buffer[ UT_UCPD_BUFFER_SIZE ];
    ucpd_PdMessage_t   message     = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Deinit() );
    Ucpd_Task();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_SINK ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RpValue( UCPD_RP_DEFAULT ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_RpValue( &rpValue ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_DeadBatteryInactive() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( buffer, UT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStop() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RxOrderedSetMask( UCPD_RX_MASK_ALL ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_HardReset() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_CableReset() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsActive() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsInactive() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsSignal() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_IrqPriority( UT_UCPD_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_InitFrsTxGpio( UCPD_FRSTX_PIN_UNUSED ) );

    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, role );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, rpValue );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, cc1State );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, cc2State );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, orientation );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, txState );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, irqPriority );
#else
    TEST_IGNORE_MESSAGE( "The line has the UCPD peripheral" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_DeadBatteryInactive() returns the error: the Pwr module has no function for the bit.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR on every line and no register of another module is touched.
 */
void Ut_Ucpd_Set_DeadBatteryInactive_NoPwrFunction_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_DeadBatteryInactive() );
}

/* ========================= DEFAULT CONFIGURATION =========================== */

/**
 * \brief   Ucpd_Get_DefaultConfig() rejects a null pointer.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Get_DefaultConfig_NullPointer_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_DefaultConfig( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_DefaultConfig() fills the safe defaults.
 *
 * \par Expected results
 * - Sink, default Rp, all ordered sets, interrupt mode, no pin and no callback.
 */
void Ut_Ucpd_Get_DefaultConfig_Valid_FillsDefaults( void )
{
#if defined(UCPD1)
    ucpd_Config_t config;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( UCPD_ROLE_SINK, config.Role );
    TEST_ASSERT_EQUAL( UCPD_RP_DEFAULT, config.RpValue );
    TEST_ASSERT_EQUAL_UINT16( UCPD_RX_MASK_ALL, config.RxMask );
    TEST_ASSERT_EQUAL( UCPD_XFER_MODE_ISR, config.XferMode );
    TEST_ASSERT_EQUAL( UCPD_FRSTX_PIN_UNUSED, config.FrsTxPin );
    TEST_ASSERT_NULL( config.ConnectionCallback );
    TEST_ASSERT_NULL( config.PdRxCallback );
    TEST_ASSERT_NULL( config.PdTxCallback );
    TEST_ASSERT_NULL( config.HardResetCallback );
    TEST_ASSERT_NULL( config.FrsCallback );
    TEST_ASSERT_NULL( config.ErrorCallback );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ================================= INIT =================================== */

/**
 * \brief   Ucpd_Init() rejects a null pointer and an invalid configuration.
 *
 * \par Expected results
 * - Null configuration, invalid role, Rp, transfer mode and Rx mask return UCPD_REQUEST_ERROR without any
 *   other module call (the mocks have no expectation).
 */
void Ut_Ucpd_Init_InvalidConfig_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( UCPD_NULL_PTR ) );

    config.Role = UCPD_ROLE_CNT;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );

    config         = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    config.RpValue = UCPD_RP_CNT;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );

    config          = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    config.XferMode = UCPD_XFER_MODE_CNT;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );

    config        = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    config.RxMask = UT_UCPD_RX_MASK_INVALID;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() of a sink in the interrupt mode configures the clock, the registers and the interrupt.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_OK, the peripheral is enabled, UCPD_CFG1 holds the prescaler 4 (32 MHz
 *   kernel clock), the half bit divider 13, the transition window, the inter-frame gap and all ordered sets.
 * - UCPD_CR holds both CC enabled and ANAMODE sink, the interrupt mask holds the Type-C and PD events.
 */
void Ut_Ucpd_Init_SinkIsrMode_ConfiguresRegisters( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL_HEX32( UtUcpd_Get_Cfg1( UT_UCPD_PSC_32MHZ, UCPD_RX_MASK_ALL ) | UCPD_CFG1_UCPDEN,
                             UCPD1->CFG1 );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CFG2_RXAFILTEN, UCPD1->CFG2 );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_CCENABLE | UCPD_CR_ANAMODE, UCPD1->CR );
    TEST_ASSERT_BITS_HIGH( UCPD_IMR_TYPECEVT1IE | UCPD_IMR_TYPECEVT2IE | UCPD_IMR_RXMSGENDIE, UCPD1->IMR );
    TEST_ASSERT_BITS_LOW( UCPD_IMR_TXISIE | UCPD_IMR_RXNEIE | UCPD_IMR_FRSEVTIE, UCPD1->IMR );
    TEST_ASSERT_NOT_NULL( utUcpd_Isr );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() of a source advertises the configured Rp.
 *
 * \par Expected results
 * - UCPD_CR holds both CC enabled, ANAMODE source and ANASUBMODE 3.0 A (value 3).
 */
void Ut_Ucpd_Init_Source3A_ProgramsRp( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );

    config.RpValue = UCPD_RP_3_0A;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_CCENABLE | UCPD_CR_ANASUBMODE, UCPD1->CR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() of a dual role port starts as a sink.
 *
 * \par Expected results
 * - UCPD_CR holds ANAMODE sink, the role reads back as the dual role.
 */
void Ut_Ucpd_Init_Drp_StartsAsSink( void )
{
#if defined(UCPD1)
    ucpd_Role_t role = UCPD_ROLE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_DRP, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_DRP, role );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() derives the PD clock from the HSI divider.
 *
 * \par Expected results
 * - A 64 MHz kernel clock gives the prescaler field 3 and an 8 MHz kernel clock gives the field 0, the half bit
 *   divider is the same (ratio 13) in both cases.
 */
void Ut_Ucpd_Init_OtherHsiDividers_SelectsPrescaler( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UtUcpd_Get_Cfg1( UT_UCPD_PSC_64MHZ, UCPD_RX_MASK_ALL ) | UCPD_CFG1_UCPDEN,
                             UCPD1->CFG1 );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );

    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_8 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UtUcpd_Get_Cfg1( UT_UCPD_PSC_8MHZ, UCPD_RX_MASK_ALL ) | UCPD_CFG1_UCPDEN,
                             UCPD1->CFG1 );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() fails when the kernel clock is too slow for the PD clock.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR before the clock of the peripheral is enabled, the module is not
 *   initialized.
 */
void Ut_Ucpd_Init_KernelClockTooSlow_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    ucpd_Role_t   role   = UCPD_ROLE_CNT;

    utUcpd_HsiDiv = UT_UCPD_HSI_DIV_64;
    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Role( &role ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() fails when the Rcc module cannot read the HSI divider.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Init_HsiDividerUnavailable_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() deinitializes the module when the clock of the peripheral cannot be enabled.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR, the interrupt and the clock are disabled (Deinit chain).
 */
void Ut_Ucpd_Init_RccFailure_DeinitializesAndReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() in the DMA mode initializes both Gpdma channels and enables the DMA requests.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_OK, UCPD_CFG1 has the TXDMAEN and RXDMAEN bits.
 */
void Ut_Ucpd_Init_DmaMode_InitializesChannels( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    TEST_ASSERT_BITS_HIGH( UCPD_CFG1_TXDMAEN | UCPD_CFG1_RXDMAEN, UCPD1->CFG1 );
    TEST_ASSERT_NOT_NULL( utUcpd_DmaErrorIsr );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() with a FRSTX pin configures the pin as an alternate function.
 *
 * \par Expected results
 * - The Gpio module is called once, the request returns UCPD_REQUEST_OK.
 */
void Ut_Ucpd_Init_FrsTxPin_ConfiguresPin( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    config.FrsTxPin = UCPD_FRSTX_PIN_PA10;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() fails and deinitializes when the Gpio module rejects the FRSTX pin.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR and the Deinit chain runs.
 */
void Ut_Ucpd_Init_FrsTxPinRejected_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    config.FrsTxPin = UCPD_FRSTX_PIN_PB12;
    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, config.IrqPriority, NVIC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() fails and deinitializes when the Gpdma module cannot initialize the transmit channel.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR and the Deinit chain stops both channels.
 */
void Ut_Ucpd_Init_GpdmaFailure_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    Gpdma_Init_Stub( UCPD_NULL_PTR );
    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, config.IrqPriority, NVIC_REQUEST_OK );
    Gpdma_Get_DefaultConfig_ExpectAnyArgsAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Init_ExpectAnyArgsAndReturn( GPDMA_REQUEST_ERROR );
    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Init() fails and deinitializes when the interrupt handler cannot be registered.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR and the Deinit chain runs.
 */
void Ut_Ucpd_Init_NvicHandlerRejected_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    Nvic_Set_PeriphIrq_Handler_Stub( UCPD_NULL_PTR );
    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_ExpectAnyArgsAndReturn( NVIC_REQUEST_ERROR );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ================================ DEINIT ================================== */

/**
 * \brief   Ucpd_Deinit() of an uninitialized module returns the error.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR without any other module call.
 */
void Ut_Ucpd_Deinit_NotInitialized_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Deinit() stops the peripheral and releases the clock and the interrupt.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_OK, UCPD_CFG1.UCPDEN and the interrupt mask are cleared, the
 *   functions that need the initialized module return the error.
 */
void Ut_Ucpd_Deinit_Initialized_ReleasesPeripheral( void )
{
#if defined(UCPD1)
    ucpd_Role_t role = UCPD_ROLE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
    TEST_ASSERT_BITS_LOW( UCPD_CFG1_UCPDEN, UCPD1->CFG1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UCPD1->IMR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Role( &role ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Deinit() in the DMA mode stops both channels and their interrupts.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_OK after the Gpdma calls of the transmit and the receive channel.
 */
void Ut_Ucpd_Deinit_DmaMode_StopsChannels( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ============================ ROLE AND RP ================================= */

/**
 * \brief   Ucpd_Set_Role() and Ucpd_Get_Role() change and read the role.
 *
 * \par Expected results
 * - A source role programs ANAMODE source and the Rp, the role reads back.
 * - An invalid role returns UCPD_REQUEST_ERROR and keeps the role.
 */
void Ut_Ucpd_Set_Role_Source_ProgramsAnalogMode( void )
{
#if defined(UCPD1)
    ucpd_Role_t role = UCPD_ROLE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_SOURCE, role );
    TEST_ASSERT_BITS_LOW( UCPD_CR_ANAMODE, UCPD1->CR );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_ANASUBMODE_0, UCPD1->CR & UCPD_CR_ANASUBMODE );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_CNT ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_SOURCE, role );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_Role() is refused while a PD transaction is running and for an uninitialized module.
 *
 * \par Expected results
 * - Uninitialized module, a running transmission and a message being received return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_Role_Transaction_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );

    instance->TxState = UCPD_TX_STATE_BUSY;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );

    instance->TxState      = UCPD_TX_STATE_IDLE;
    instance->RxInProgress = UCPD_FUNCTION_ACTIVE;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_Role() of an attached port detaches it.
 *
 * \par Expected results
 * - The connection callback is called once with the open state and no orientation.
 */
void Ut_Ucpd_Set_Role_Attached_ReportsDetach( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ConnectionCnt );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_OPEN, utUcpd_ConnectionCcState );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_NONE, utUcpd_ConnectionOrientation );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_Role() rejects a null pointer.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Get_Role_NullPointer_ReturnsError( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Role( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_RpValue() programs the Rp of a source and stores it for a sink.
 *
 * \par Expected results
 * - A source with 1.5 A has ANASUBMODE 2, the value reads back; a sink keeps ANAMODE sink and the value is
 *   advertised when the port becomes a source; an invalid value is refused.
 */
void Ut_Ucpd_Set_RpValue_SourceAndSink_ProgramsOrStores( void )
{
#if defined(UCPD1)
    ucpd_RpValue_t rpValue = UCPD_RP_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_RpValue( UCPD_RP_1_5A ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_RpValue( &rpValue ) );
    TEST_ASSERT_EQUAL( UCPD_RP_1_5A, rpValue );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_ANASUBMODE_1, UCPD1->CR & UCPD_CR_ANASUBMODE );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SINK ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_RpValue( UCPD_RP_3_0A ) );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UCPD1->CR & UCPD_CR_ANASUBMODE );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_ANASUBMODE, UCPD1->CR & UCPD_CR_ANASUBMODE );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RpValue( UCPD_RP_CNT ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_RpValue() and Ucpd_Get_RpValue() refuse invalid use.
 *
 * \par Expected results
 * - Uninitialized module, a running transaction and a null pointer return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_RpValue_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;
    ucpd_RpValue_t        rpValue  = UCPD_RP_CNT;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RpValue( UCPD_RP_1_5A ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_RpValue( &rpValue ) );

    UtUcpd_Do_Init( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );
    instance->TxState = UCPD_TX_STATE_BUSY;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RpValue( UCPD_RP_1_5A ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_RpValue( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ============================ CC STATE ==================================== */

/**
 * \brief   Ucpd_Get_CcState() decodes the voltage levels for a sink.
 *
 * \par Expected results
 * - Level 0 is open, 1 default Rp, 2 1.5 A Rp, 3 3.0 A Rp; both lines are decoded independently.
 */
void Ut_Ucpd_Get_CcState_Sink_DecodesRp( void )
{
#if defined(UCPD1)
    ucpd_CcState_t cc1State = UCPD_CC_STATE_CNT;
    ucpd_CcState_t cc2State = UCPD_CC_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_OPEN, cc1State );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RP_DEFAULT, cc2State );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_2, UT_UCPD_VSTATE_3 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RP_1_5A, cc1State );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RP_3_0A, cc2State );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_CcState() decodes the voltage levels for a source.
 *
 * \par Expected results
 * - Level 1 is Ra, 2 is Rd, 3 and 0 are open.
 */
void Ut_Ucpd_Get_CcState_Source_DecodesRdAndRa( void )
{
#if defined(UCPD1)
    ucpd_CcState_t cc1State = UCPD_CC_STATE_CNT;
    ucpd_CcState_t cc2State = UCPD_CC_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_2, UT_UCPD_VSTATE_1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RD, cc1State );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RA, cc2State );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_3, UT_UCPD_VSTATE_0 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_OPEN, cc1State );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_OPEN, cc2State );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_CcState() refuses a null pointer and an uninitialized module.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR, the outputs stay unchanged.
 */
void Ut_Ucpd_Get_CcState_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_CcState_t cc1State = (ucpd_CcState_t)UT_UCPD_UNTOUCHED_VALUE;
    ucpd_CcState_t cc2State = (ucpd_CcState_t)UT_UCPD_UNTOUCHED_VALUE;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_CcState( &cc1State, &cc2State ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_CcState( UCPD_NULL_PTR, &cc2State ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_CcState( &cc1State, UCPD_NULL_PTR ) );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, cc1State );
    TEST_ASSERT_EQUAL( UT_UCPD_UNTOUCHED_VALUE, cc2State );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_Orientation() finds the communication line of a sink and of a source.
 *
 * \par Expected results
 * - A sink with Rp on CC2 reports CC2, a source with Rd on CC1 reports CC1, no Rp / Rd reports none.
 */
void Ut_Ucpd_Get_Orientation_SinkAndSource_FindsLine( void )
{
#if defined(UCPD1)
    ucpd_Orientation_t orientation = UCPD_ORIENTATION_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC2, orientation );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_0 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_NONE, orientation );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SOURCE ) );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_2, UT_UCPD_VSTATE_1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC1, orientation );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_1, UT_UCPD_VSTATE_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC2, orientation );

    UCPD1->SR = UtUcpd_Get_VState( UT_UCPD_VSTATE_3, UT_UCPD_VSTATE_3 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_NONE, orientation );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Get_Orientation() refuses a null pointer and an uninitialized module.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Get_Orientation_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_Orientation_t orientation = UCPD_ORIENTATION_NONE;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Orientation( &orientation ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_Orientation( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ========================= TYPE-C EVENTS (ISR) ============================ */

/**
 * \brief   The Type-C event of an attach reports the connection and routes the receiver.
 *
 * \par Expected results
 * - A sink that sees Rp 1.5 A on CC2 calls the connection callback with the 1.5 A state and CC2, the
 *   control register selects CC2 (PHYCCSEL), the flag clear register clears the event.
 * - The same state again does not call the callback; Rp on CC1 selects CC1; the detach reports open / none.
 */
void Ut_Ucpd_Isr_TypeCEvent_ReportsAttachAndDetach( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT2 | UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_2 ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ConnectionCnt );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RP_1_5A, utUcpd_ConnectionCcState );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC2, utUcpd_ConnectionOrientation );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_PHYCCSEL, UCPD1->CR );
    TEST_ASSERT_BITS_HIGH( UCPD_ICR_TYPECEVT2CF, UCPD1->ICR );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT2 | UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_2 ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ConnectionCnt );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT1 | UtUcpd_Get_VState( UT_UCPD_VSTATE_3, UT_UCPD_VSTATE_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_CALL_CNT_2, utUcpd_ConnectionCnt );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RP_3_0A, utUcpd_ConnectionCcState );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC1, utUcpd_ConnectionOrientation );
    TEST_ASSERT_BITS_LOW( UCPD_CR_PHYCCSEL, UCPD1->CR );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT1 | UtUcpd_Get_VState( UT_UCPD_VSTATE_0, UT_UCPD_VSTATE_0 ) );
    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_CALL_CNT_3, utUcpd_ConnectionCnt );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_OPEN, utUcpd_ConnectionCcState );
    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_NONE, utUcpd_ConnectionOrientation );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The Type-C event of a source attach reports Rd and the orientation without a callback.
 *
 * \par Expected results
 * - The orientation of the module follows the event, a missing callback does not fail.
 */
void Ut_Ucpd_Isr_TypeCEventNoCallback_UpdatesOrientation( void )
{
#if defined(UCPD1)
    ucpd_Config_t         config   = UtUcpd_Get_Config( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;

    config.ConnectionCallback = UCPD_NULL_PTR;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT1 | UtUcpd_Get_VState( UT_UCPD_VSTATE_2, UT_UCPD_VSTATE_1 ) );

    TEST_ASSERT_EQUAL( UCPD_ORIENTATION_CC1, instance->Orientation );
    TEST_ASSERT_EQUAL( UCPD_CC_STATE_RD, instance->CommCcState );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUcpd_ConnectionCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ================================ TASK (DRP) ============================== */

/**
 * \brief   Ucpd_Task() toggles a dual role port between Rd and Rp while nothing is attached.
 *
 * \par Expected results
 * - After the configured count of calls the sink phase changes to the source phase (ANAMODE source with the
 *   Rp) and after the source count back to the sink phase.
 */
void Ut_Ucpd_Task_DrpUnattached_TogglesRole( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_DRP, UCPD_XFER_MODE_ISR );

    config.DrpSinkTicks   = UT_UCPD_DRP_PERIOD;
    config.DrpSourceTicks = UT_UCPD_DRP_PERIOD;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    for( uint32_t idx = 0u; ( UT_UCPD_DRP_PERIOD - 1u ) > idx; idx++ )
    {
        Ucpd_Task();
        TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );
    }

    Ucpd_Task();
    TEST_ASSERT_BITS_LOW( UCPD_CR_ANAMODE, UCPD1->CR );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANASUBMODE_0, UCPD1->CR );

    for( uint32_t idx = 0u; ( UT_UCPD_DRP_PERIOD - 1u ) > idx; idx++ )
    {
        Ucpd_Task();
        TEST_ASSERT_BITS_LOW( UCPD_CR_ANAMODE, UCPD1->CR );
    }

    Ucpd_Task();
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Task() does not toggle an attached dual role port or a port of a fixed role.
 *
 * \par Expected results
 * - The control register keeps the sink mode in both cases however many times the task runs.
 */
void Ut_Ucpd_Task_AttachedOrFixedRole_KeepsRole( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_DRP, UCPD_XFER_MODE_ISR );

    config.DrpSinkTicks = 1u;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    Ucpd_Task();
    Ucpd_Task();
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SINK ) );
    Ucpd_Task();
    Ucpd_Task();
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE, UCPD1->CR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Task() of an uninitialized module does nothing.
 *
 * \par Expected results
 * - No register changes.
 */
void Ut_Ucpd_Task_NotInitialized_DoesNothing( void )
{
#if defined(UCPD1)
    Ucpd_Task();

    TEST_ASSERT_EQUAL_HEX32( 0u, UCPD1->CR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ============================== RECEIVER ================================== */

/**
 * \brief   Ucpd_Set_PdRxStart() refuses invalid use.
 *
 * \par Expected results
 * - Uninitialized module, null buffer, zero size and a second start return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_PdRxStart_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( UCPD_NULL_PTR, UT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, 0u ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdRxStart() enables the byte interrupt and the receiver on the attached line.
 *
 * \par Expected results
 * - The RXNE interrupt is enabled; without a partner the receiver stays off, after the attach event it is
 *   enabled (PHYRXEN); Ucpd_Set_PdRxStop() disables both again.
 */
void Ut_Ucpd_Set_PdRxStart_IsrMode_EnablesReceiver( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_BITS_HIGH( UCPD_IMR_RXNEIE, UCPD1->IMR );
    TEST_ASSERT_BITS_LOW( UCPD_CR_PHYRXEN, UCPD1->CR );

    UtUcpd_Run_Isr( UCPD_SR_TYPECEVT1 | UtUcpd_Get_VState( UT_UCPD_VSTATE_1, UT_UCPD_VSTATE_0 ) );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_PHYRXEN, UCPD1->CR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStop() );
    TEST_ASSERT_BITS_LOW( UCPD_CR_PHYRXEN, UCPD1->CR );
    TEST_ASSERT_BITS_LOW( UCPD_IMR_RXNEIE, UCPD1->IMR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdRxStart() in the DMA mode arms the receive channel.
 *
 * \par Expected results
 * - The Gpdma channel is stopped, its size and destination are set, the data cache of the buffer is
 *   invalidated and the channel is enabled; Ucpd_Set_PdRxStop() stops the channel.
 */
void Ut_Ucpd_Set_PdRxStart_DmaMode_ArmsChannel( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Expect_RxArm();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );

    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStop() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdRxStart() in the DMA mode fails when the channel cannot be armed.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR and the receiver stays disarmed (a new start is accepted).
 */
void Ut_Ucpd_Set_PdRxStart_DmaFailure_ReturnsError( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );

    UtUcpd_Expect_RxArm();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdRxStop() of an uninitialized module returns the error.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_PdRxStop_NotInitialized_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStop() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A received message of the interrupt mode is delivered with its ordered set, length and CRC status.
 *
 * \par Expected results
 * - The ordered set detection, one received byte and the message end call the receive callback once with
 *   SOP, the payload size of the hardware, the byte in the data and the CRC status OK.
 */
void Ut_Ucpd_Isr_RxMessageIsrMode_DeliversMessage( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Start_Rx();

    UCPD1->RXDR = UT_UCPD_RX_BYTE;
    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP, UT_UCPD_RX_LENGTH, 0u );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_RxCnt );
    TEST_ASSERT_EQUAL( UCPD_ORDSET_SOP, utUcpd_RxOrderedSet );
    TEST_ASSERT_EQUAL_UINT16( UT_UCPD_RX_LENGTH, utUcpd_RxLength );
    TEST_ASSERT_EQUAL( UCPD_CRC_STATUS_OK, utUcpd_RxCrcStatus );
    TEST_ASSERT_EQUAL_HEX8( UT_UCPD_RX_BYTE, utUcpd_RxCopy[ 0u ] );
    TEST_ASSERT_BITS_HIGH( UCPD_ICR_RXMSGENDCF, UCPD1->ICR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A received message with a wrong CRC is delivered with the error status.
 *
 * \par Expected results
 * - The receive callback is called with SOP' and UCPD_CRC_STATUS_ERROR.
 */
void Ut_Ucpd_Isr_RxMessageCrcError_DeliversErrorStatus( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Start_Rx();

    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP_P, UT_UCPD_RX_LENGTH, UCPD_SR_RXERR );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_RxCnt );
    TEST_ASSERT_EQUAL( UCPD_ORDSET_SOP_P, utUcpd_RxOrderedSet );
    TEST_ASSERT_EQUAL( UCPD_CRC_STATUS_ERROR, utUcpd_RxCrcStatus );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The received ordered sets SOP'' and cable reset are mapped to the module items.
 *
 * \par Expected results
 * - Code 2 is UCPD_ORDSET_SOP_PP, code 5 is UCPD_ORDSET_CABLE_RESET, a reserved code is delivered as SOP.
 */
void Ut_Ucpd_Isr_RxOrderedSets_AreMapped( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Start_Rx();

    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP_PP, UT_UCPD_RX_LENGTH, 0u );
    TEST_ASSERT_EQUAL( UCPD_ORDSET_SOP_PP, utUcpd_RxOrderedSet );

    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_CABLE_RESET, 0u, 0u );
    TEST_ASSERT_EQUAL( UCPD_ORDSET_CABLE_RESET, utUcpd_RxOrderedSet );
    TEST_ASSERT_EQUAL_UINT16( 0u, utUcpd_RxLength );

    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_RESERVED, UT_UCPD_RX_LENGTH, 0u );
    TEST_ASSERT_EQUAL( UCPD_ORDSET_SOP, utUcpd_RxOrderedSet );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A message longer than the receive buffer is cut and reported.
 *
 * \par Expected results
 * - The receive callback gets the length of the buffer, the error callback gets UCPD_ERROR_RX_BUFFER.
 */
void Ut_Ucpd_Isr_RxMessageTooLong_CutsAndReportsError( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE_SMALL ) );

    UCPD1->RXDR = UT_UCPD_RX_BYTE;
    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP, UT_UCPD_BUFFER_SIZE, 0u );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_RxCnt );
    TEST_ASSERT_EQUAL_UINT16( UT_UCPD_BUFFER_SIZE_SMALL, utUcpd_RxLength );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UCPD_ERROR_RX_BUFFER, utUcpd_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A message that arrives while the receiver is not armed is not delivered.
 *
 * \par Expected results
 * - The receive callback is not called.
 */
void Ut_Ucpd_Isr_RxMessageNotArmed_IsNotDelivered( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP, UT_UCPD_RX_LENGTH, 0u );

    TEST_ASSERT_EQUAL_UINT32( 0u, utUcpd_RxCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A received message of the DMA mode is delivered and the channel is armed again.
 *
 * \par Expected results
 * - The data cache of the buffer is invalidated, the receive callback is called once, the Gpdma channel is
 *   stopped, set and enabled for the next message.
 */
void Ut_Ucpd_Isr_RxMessageDmaMode_DeliversAndRearms( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Expect_RxArm();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );

    Cache_Set_InvalidateRange_ExpectAnyArgsAndReturn( CACHE_REQUEST_OK );
    UtUcpd_Expect_RxArm();
    UtUcpd_Run_Isr( UCPD_SR_RXMSGEND );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_RxCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A failed re-arming of the receive channel disarms the receiver.
 *
 * \par Expected results
 * - After the failed re-arming a new Ucpd_Set_PdRxStart() is accepted.
 */
void Ut_Ucpd_Isr_RxMessageDmaRearmFailure_DisarmsReceiver( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    UtUcpd_Expect_RxArm();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );

    Cache_Set_InvalidateRange_ExpectAnyArgsAndReturn( CACHE_REQUEST_OK );
    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_ERROR );
    UtUcpd_Run_Isr( UCPD_SR_RXMSGEND );

    UtUcpd_Expect_RxArm();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A received hard reset and an overrun are reported.
 *
 * \par Expected results
 * - The hard reset callback and the error callback (UCPD_ERROR_RX_OVERRUN) are called once each.
 */
void Ut_Ucpd_Isr_HardResetAndOverrun_ReportCallbacks( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UtUcpd_Run_Isr( UCPD_SR_RXHRSTDET );
    UtUcpd_Run_Isr( UCPD_SR_RXOVR );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_HardResetCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UCPD_ERROR_RX_OVERRUN, utUcpd_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Events without a registered callback do not fail.
 *
 * \par Expected results
 * - A hard reset, an overrun, an underrun, a transmit end, a FRS event, a message and an error are handled
 *   without a callback, the module state follows the events.
 */
void Ut_Ucpd_Isr_NoCallbacks_AreHandled( void )
{
#if defined(UCPD1)
    ucpd_Config_t         config   = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;

    config.PdRxCallback       = UCPD_NULL_PTR;
    config.PdTxCallback       = UCPD_NULL_PTR;
    config.HardResetCallback  = UCPD_NULL_PTR;
    config.FrsCallback        = UCPD_NULL_PTR;
    config.ErrorCallback      = UCPD_NULL_PTR;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );
    UtUcpd_Start_Rx();

    UtUcpd_Run_Isr( UCPD_SR_RXHRSTDET | UCPD_SR_RXOVR | UCPD_SR_TXUND | UCPD_SR_FRSEVT );
    UtUcpd_Receive_Message( UT_UCPD_RX_ORDSET_SOP, UT_UCPD_BUFFER_SIZE + 1u, 0u );
    instance->TxState = UCPD_TX_STATE_BUSY;
    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, instance->TxState );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUcpd_RxCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUcpd_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ============================ TRANSMITTER ================================= */

/**
 * \brief   Ucpd_Set_PdTxStart() refuses invalid use.
 *
 * \par Expected results
 * - Uninitialized module, no partner, null message, null data, a cable reset item, a too short and a too
 *   long message return UCPD_REQUEST_ERROR and the transmitter stays idle.
 */
void Ut_Ucpd_Set_PdTxStart_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    ucpd_PdMessage_t message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };
    ucpd_TxState_t   txState = UCPD_TX_STATE_CNT;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( UCPD_NULL_PTR ) );

    message.Data = UCPD_NULL_PTR;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    message.Data       = utUcpd_TxData;
    message.OrderedSet = UCPD_ORDSET_CABLE_RESET;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    message.OrderedSet = UCPD_ORDSET_SOP;
    message.Length     = UT_UCPD_MESSAGE_LENGTH_TOO_SHORT;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    message.Length = UT_UCPD_MESSAGE_LENGTH_TOO_LONG;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, txState );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdTxStart() of the interrupt mode programs the ordered set, the size and the send command.
 *
 * \par Expected results
 * - The ordered set register holds the K-codes of SOP, SOP' and SOP'', the payload size register the length,
 *   the control register the send command with the packet mode, the TXIS interrupt is enabled and the
 *   transmitter is busy; a second start is refused.
 */
void Ut_Ucpd_Set_PdTxStart_IsrMode_ProgramsMessage( void )
{
#if defined(UCPD1)
    ucpd_PdMessage_t message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };
    ucpd_TxState_t   txState = UCPD_TX_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );

    TEST_ASSERT_EQUAL_HEX32( UT_UCPD_TX_ORDSET_SOP, UCPD1->TX_ORDSET );
    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_MESSAGE_LENGTH, UCPD1->TX_PAYSZ );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_TXSEND, UCPD1->CR );
    TEST_ASSERT_BITS_LOW( UCPD_CR_TXMODE, UCPD1->CR );
    TEST_ASSERT_BITS_HIGH( UCPD_IMR_TXISIE, UCPD1->IMR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_BUSY, txState );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    message.OrderedSet = UCPD_ORDSET_SOP_P;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );
    TEST_ASSERT_EQUAL_HEX32( UT_UCPD_TX_ORDSET_SOP_P, UCPD1->TX_ORDSET );

    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    message.OrderedSet = UCPD_ORDSET_SOP_PP;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );
    TEST_ASSERT_EQUAL_HEX32( UT_UCPD_TX_ORDSET_SOP_PP, UCPD1->TX_ORDSET );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The TXIS interrupt writes the message bytes to the data register in order.
 *
 * \par Expected results
 * - The first interrupt writes the first byte, the second one the second byte; after the last byte a further
 *   interrupt writes nothing.
 */
void Ut_Ucpd_Isr_TxDataRequest_WritesBytesInOrder( void )
{
#if defined(UCPD1)
    ucpd_PdMessage_t message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );

    UtUcpd_Run_Isr( UCPD_SR_TXIS );
    TEST_ASSERT_EQUAL_HEX32( utUcpd_TxData[ 0u ], UCPD1->TXDR );

    UtUcpd_Run_Isr( UCPD_SR_TXIS );
    TEST_ASSERT_EQUAL_HEX32( utUcpd_TxData[ UT_UCPD_SECOND_BYTE ], UCPD1->TXDR );

    for( uint32_t idx = 0u; ( UT_UCPD_MESSAGE_LENGTH + UT_UCPD_TXIS_EXTRA_CNT ) > idx; idx++ )
    {
        UtUcpd_Run_Isr( UCPD_SR_TXIS );
    }

    TEST_ASSERT_EQUAL_HEX32( utUcpd_TxData[ UT_UCPD_MESSAGE_LENGTH - 1u ], UCPD1->TXDR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The end of a transmission is reported and releases the transmitter.
 *
 * \par Expected results
 * - A sent message calls the transmit callback with UCPD_TX_RESULT_SENT, a discarded one with
 *   UCPD_TX_RESULT_DISCARDED; the transmitter is idle and the TXIS interrupt disabled afterwards.
 */
void Ut_Ucpd_Isr_TxMessageEnd_ReportsResult( void )
{
#if defined(UCPD1)
    ucpd_PdMessage_t message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };
    ucpd_TxState_t   txState = UCPD_TX_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );

    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_TxCnt );
    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_SENT, utUcpd_TxResult );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, txState );
    TEST_ASSERT_BITS_LOW( UCPD_IMR_TXISIE, UCPD1->IMR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );
    UtUcpd_Run_Isr( UCPD_SR_TXMSGDISC );

    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_CALL_CNT_2, utUcpd_TxCnt );
    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_DISCARDED, utUcpd_TxResult );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A transmit underrun is reported to the error callback.
 *
 * \par Expected results
 * - The error callback is called once with UCPD_ERROR_TX_UNDERRUN.
 */
void Ut_Ucpd_Isr_TxUnderrun_ReportsError( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    UtUcpd_Run_Isr( UCPD_SR_TXUND );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UCPD_ERROR_TX_UNDERRUN, utUcpd_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdTxStart() in the DMA mode arms the transmit channel before the send command.
 *
 * \par Expected results
 * - The Gpdma block size and the source address are set, the data cache of the message is cleaned and
 *   the channel is enabled; the send command is written; the end of the message stops the channel.
 */
void Ut_Ucpd_Set_PdTxStart_DmaMode_ArmsChannel( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config  = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );
    ucpd_PdMessage_t    message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    UtUcpd_Expect_TxStart();
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_TXSEND, UCPD1->CR );
    TEST_ASSERT_BITS_LOW( UCPD_IMR_TXISIE, UCPD1->IMR );

    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_TxCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_PdTxStart() in the DMA mode fails when the channel cannot be armed.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR, the send command is not written and the transmitter is idle.
 */
void Ut_Ucpd_Set_PdTxStart_DmaFailure_ReturnsError( void )
{
#if defined(UCPD1)
    const ucpd_Config_t config  = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );
    ucpd_PdMessage_t    message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };
    ucpd_TxState_t      txState = UCPD_TX_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    Gpdma_Set_BlockSize_ExpectAndReturn( config.DmaPeriphId,
                                         config.DmaTxChannelId,
                                         UT_UCPD_MESSAGE_LENGTH,
                                         GPDMA_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdTxStart( &message ) );

    TEST_ASSERT_BITS_LOW( UCPD_CR_TXSEND, UCPD1->CR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, txState );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A Gpdma error of a transfer channel is reported to the error callback.
 *
 * \par Expected results
 * - The error callback is called once with UCPD_ERROR_DMA.
 */
void Ut_Ucpd_DmaError_Channel_ReportsError( void )
{
#if defined(UCPD1)
    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    TEST_ASSERT_NOT_NULL( utUcpd_DmaErrorIsr );
    utUcpd_DmaErrorIsr( GPDMA_ERROR_TRANSFER );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UCPD_ERROR_DMA, utUcpd_ErrorMask );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A Gpdma error without a registered callback does not fail.
 *
 * \par Expected results
 * - The handler returns, no error callback is called.
 */
void Ut_Ucpd_DmaError_NoCallback_IsHandled( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    config.ErrorCallback = UCPD_NULL_PTR;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    utUcpd_DmaErrorIsr( GPDMA_ERROR_TRANSFER );

    TEST_ASSERT_EQUAL_UINT32( 0u, utUcpd_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ====================== HARD RESET AND CABLE RESET ======================== */

/**
 * \brief   Ucpd_Set_HardReset() refuses invalid use.
 *
 * \par Expected results
 * - Uninitialized module, no partner and a running hard reset return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_HardReset_InvalidUse_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_HardReset() );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_HardReset() );

    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_HardReset() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_HardReset() );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The hard reset is sent and its end is reported.
 *
 * \par Expected results
 * - The control register holds the hard reset command, the transmitter is busy, the end flag calls the
 *   callback with UCPD_TX_RESULT_HARD_RESET_SENT and releases the transmitter; a discarded hard reset is
 *   reported as UCPD_TX_RESULT_HARD_RESET_DISCARDED.
 */
void Ut_Ucpd_Set_HardReset_Attached_SendsAndReportsEnd( void )
{
#if defined(UCPD1)
    ucpd_TxState_t txState = UCPD_TX_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_HardReset() );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_TXHRST, UCPD1->CR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_BUSY, txState );

    UtUcpd_Run_Isr( UCPD_SR_HRSTSENT );

    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_HARD_RESET_SENT, utUcpd_TxResult );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, txState );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_HardReset() );
    UtUcpd_Run_Isr( UCPD_SR_HRSTDISC );

    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_HARD_RESET_DISCARDED, utUcpd_TxResult );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   A hard reset aborts a message being transmitted.
 *
 * \par Expected results
 * - The abort flag reports UCPD_TX_RESULT_ABORTED and keeps the transmitter busy, the following hard reset
 *   end reports UCPD_TX_RESULT_HARD_RESET_SENT and releases it.
 */
void Ut_Ucpd_Isr_HardResetDuringMessage_ReportsAbortThenHardReset( void )
{
#if defined(UCPD1)
    ucpd_PdMessage_t message = { UCPD_ORDSET_SOP, utUcpd_TxData, UT_UCPD_MESSAGE_LENGTH };
    ucpd_TxState_t   txState = UCPD_TX_STATE_CNT;

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdTxStart( &message ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_HardReset() );

    UtUcpd_Run_Isr( UCPD_SR_TXMSGABT );

    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_ABORTED, utUcpd_TxResult );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_BUSY, txState );

    UtUcpd_Run_Isr( UCPD_SR_HRSTSENT );

    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_CALL_CNT_2, utUcpd_TxCnt );
    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_HARD_RESET_SENT, utUcpd_TxResult );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_PdTxState( &txState ) );
    TEST_ASSERT_EQUAL( UCPD_TX_STATE_IDLE, txState );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_CableReset() sends the cable reset and refuses invalid use.
 *
 * \par Expected results
 * - Uninitialized module, no partner and a running transmission return UCPD_REQUEST_ERROR; otherwise the
 *   control register holds the send command with the cable reset mode (1) and the end is reported as sent.
 */
void Ut_Ucpd_Set_CableReset_Attached_SendsAndReportsEnd( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_CableReset() );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_CableReset() );

    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_CableReset() );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_TXSEND, UCPD1->CR );
    TEST_ASSERT_EQUAL_HEX32( UCPD_CR_TXMODE_0, UCPD1->CR & UCPD_CR_TXMODE );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_CableReset() );

    UtUcpd_Run_Isr( UCPD_SR_TXMSGSENT );

    TEST_ASSERT_EQUAL( UCPD_TX_RESULT_SENT, utUcpd_TxResult );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* ====================== ORDERED SET MASK, FRS, IRQ ======================== */

/**
 * \brief   Ucpd_Set_RxOrderedSetMask() reconfigures the peripheral with the new mask.
 *
 * \par Expected results
 * - UCPD_CFG1 holds the new mask, the peripheral is enabled and the CC line control is kept (sink mode).
 * - An invalid mask, an uninitialized module and a running transaction return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_Set_RxOrderedSetMask_Valid_ReconfiguresPeripheral( void )
{
#if defined(UCPD1)
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RxOrderedSetMask( UT_UCPD_RX_MASK_TEST ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_RxOrderedSetMask( UT_UCPD_RX_MASK_TEST ) );
    TEST_ASSERT_EQUAL_HEX32( UtUcpd_Get_Cfg1( UT_UCPD_PSC_32MHZ, UT_UCPD_RX_MASK_TEST ) | UCPD_CFG1_UCPDEN,
                             UCPD1->CFG1 );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_ANAMODE | UCPD_CR_CCENABLE, UCPD1->CR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RxOrderedSetMask( UT_UCPD_RX_MASK_INVALID ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );
    instance->TxState = UCPD_TX_STATE_BUSY;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RxOrderedSetMask( UCPD_RX_MASK_ALL ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   The FRS detection is enabled on the attached line and reports the event.
 *
 * \par Expected results
 * - Without a partner and for an uninitialized module Ucpd_Set_FrsActive() returns UCPD_REQUEST_ERROR.
 * - With a partner the control register has FRSRXEN, the FRS interrupt is enabled, the event calls the FRS
 *   callback once; Ucpd_Set_FrsInactive() clears both again.
 */
void Ut_Ucpd_Set_FrsActive_Attached_EnablesDetection( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsActive() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsInactive() );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsActive() );

    UtUcpd_Set_Attached( UCPD_ORIENTATION_CC1 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_FrsActive() );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_FRSRXEN, UCPD1->CR );
    TEST_ASSERT_BITS_HIGH( UCPD_IMR_FRSEVTIE, UCPD1->IMR );

    UtUcpd_Run_Isr( UCPD_SR_FRSEVT );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUcpd_FrsCnt );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_FrsInactive() );
    TEST_ASSERT_BITS_LOW( UCPD_CR_FRSRXEN, UCPD1->CR );
    TEST_ASSERT_BITS_LOW( UCPD_IMR_FRSEVTIE, UCPD1->IMR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_FrsSignal() generates the FRS signal only with a configured FRSTX pin.
 *
 * \par Expected results
 * - Uninitialized module and a configuration without the pin return UCPD_REQUEST_ERROR; with the pin the
 *   control register holds the FRSTX command.
 */
void Ut_Ucpd_Set_FrsSignal_WithPin_SendsSignal( void )
{
#if defined(UCPD1)
    ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsSignal() );

    UtUcpd_Do_Init( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_FrsSignal() );
    TEST_ASSERT_BITS_LOW( UCPD_CR_FRSTX, UCPD1->CR );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );

    config.FrsTxPin = UCPD_FRSTX_PIN_PA10;
    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_FrsSignal() );
    TEST_ASSERT_BITS_HIGH( UCPD_CR_FRSTX, UCPD1->CR );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_Set_IrqPriority() and Ucpd_Get_IrqPriority() forward the priority to the Nvic module.
 *
 * \par Expected results
 * - Both requests return UCPD_REQUEST_OK, the priority read back is the one the Nvic mock returns.
 * - A rejected priority, a null pointer and an uninitialized module return UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_IrqPriority_SetAndGet_ForwardsToNvic( void )
{
#if defined(UCPD1)
    ucpd_IrqPrio_t irqPriority = 0u;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_IrqPriority( UT_UCPD_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_IrqPriority( &irqPriority ) );

    UtUcpd_Do_Init( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, UT_UCPD_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_IrqPriority( UT_UCPD_IRQ_PRIO ) );

    utUcpd_NvicPrio = UT_UCPD_IRQ_PRIO;
    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, UCPD_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &utUcpd_NvicPrio );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( UT_UCPD_IRQ_PRIO, irqPriority );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, UT_UCPD_IRQ_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_IrqPriority( UT_UCPD_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Get_IrqPriority( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   Ucpd_InitFrsTxGpio() rejects the unused pin and configures a valid one.
 *
 * \par Expected results
 * - The unused pin returns UCPD_REQUEST_ERROR without a Gpio call; a valid pin returns UCPD_REQUEST_OK after
 *   one Gpio_Init() call and UCPD_REQUEST_ERROR when the Gpio module rejects it.
 */
void Ut_Ucpd_InitFrsTxGpio_Pins_ConfiguresOrRejects( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_InitFrsTxGpio( UCPD_FRSTX_PIN_UNUSED ) );

    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_InitFrsTxGpio( UCPD_FRSTX_PIN_PG7 ) );

    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_InitFrsTxGpio( UCPD_FRSTX_PIN_PG6 ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}


/**
 * \brief   UcpdPriv_Get_Instance() refuses a null pointer.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void Ut_Ucpd_PrivGetInstance_NullPointer_ReturnsError( void )
{
#if defined(UCPD1)
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, UcpdPriv_Get_Instance( UCPD_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* =========================== REGISTER ACCESS ============================== */

/**
 * \brief   The generic register accessors ignore an invalid register ID.
 *
 * \par Expected results
 * - Set / reset / get with UCPD_REG_CNT change nothing and return no bit.
 */
void Ut_Ucpd_Reg_InvalidRegisterId_IsIgnored( void )
{
#if defined(UCPD1)
    Ucpd_Set_RegBit( UCPD_REG_CNT, UINT32_MAX );
    Ucpd_Reset_RegBit( UCPD_REG_CNT, UINT32_MAX );
    Ucpd_Set_RegVal( UCPD_REG_CNT, UINT32_MAX, UINT32_MAX );
    Ucpd_Set_RegWrite( UCPD_REG_CNT, UINT32_MAX );

    TEST_ASSERT_EQUAL_HEX32( 0u, Ucpd_Get_RegBit( UCPD_REG_CNT, UINT32_MAX ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, Ucpd_Get_RegVal( UCPD_REG_CNT, UINT32_MAX ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UCPD1->CFG1 );
#else
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */
}

/* =========================== LOCAL FUNCTIONS ============================== */

#if defined(UCPD1)

/** Stub of Nvic_Set_PeriphIrq_Handler - stores the registered UCPD interrupt handler */
static nvic_RequestState_t UtUcpd_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                      const nvic_IsrCallback_t irqHandler,
                                                      int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_UCPD1, irqId );

    utUcpd_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Stub of Gpdma_Init - stores the error handler of the channel and accepts the configuration */
static gpdma_RequestState_t UtUcpd_GpdmaInitStub( gpdma_ConfigStruct_t * const configStruct,
                                                  int callCnt )
{
    (void)callCnt;

    utUcpd_DmaErrorIsr = configStruct->ErrorIsr;

    return ( GPDMA_REQUEST_OK );
}


/** Connection callback of the tests */
static void UtUcpd_ConnectionCallback( ucpd_CcState_t ccState,
                                       ucpd_Orientation_t orientation )
{
    utUcpd_ConnectionCnt++;
    utUcpd_ConnectionCcState     = ccState;
    utUcpd_ConnectionOrientation = orientation;
}


/** Receive callback of the tests - copies the delivered data */
static void UtUcpd_PdRxCallback( const ucpd_PdMessage_t * const message,
                                 ucpd_CrcStatus_t crcStatus )
{
    utUcpd_RxCnt++;
    utUcpd_RxOrderedSet = message->OrderedSet;
    utUcpd_RxLength     = message->Length;
    utUcpd_RxCrcStatus  = crcStatus;

    for( uint32_t idx = 0u; ( message->Length > idx ); idx++ )
    {
        utUcpd_RxCopy[ idx ] = message->Data[ idx ];
    }
}


/** Transmit callback of the tests */
static void UtUcpd_PdTxCallback( ucpd_TxResult_t result )
{
    utUcpd_TxCnt++;
    utUcpd_TxResult = result;
}


/** Hard reset callback of the tests */
static void UtUcpd_HardResetCallback( void )
{
    utUcpd_HardResetCnt++;
}


/** FRS callback of the tests */
static void UtUcpd_FrsCallback( void )
{
    utUcpd_FrsCnt++;
}


/** Error callback of the tests */
static void UtUcpd_ErrorCallback( ucpd_ErrorMask_t errorMask )
{
    utUcpd_ErrorCnt++;
    utUcpd_ErrorMask = errorMask;
}


/** Configuration of the tests: default values, the callbacks of the tests and the given role / mode */
static ucpd_Config_t UtUcpd_Get_Config( ucpd_Role_t role,
                                        ucpd_XferMode_t xferMode )
{
    ucpd_Config_t config;

    (void)Ucpd_Get_DefaultConfig( &config );

    config.Role               = role;
    config.XferMode           = xferMode;
    config.IrqPriority        = UT_UCPD_IRQ_PRIO;
    config.ConnectionCallback = UtUcpd_ConnectionCallback;
    config.PdRxCallback       = UtUcpd_PdRxCallback;
    config.PdTxCallback       = UtUcpd_PdTxCallback;
    config.HardResetCallback  = UtUcpd_HardResetCallback;
    config.FrsCallback        = UtUcpd_FrsCallback;
    config.ErrorCallback      = UtUcpd_ErrorCallback;

    return ( config );
}


/** Expects the Init calls of the other modules in the order of Ucpd_Init() */
static void UtUcpd_Expect_Init( const ucpd_Config_t * const config,
                                rcc_OscDiv_t hsiDiv )
{
    utUcpd_HsiDiv = hsiDiv;

    Rcc_Get_OscDiv_ExpectAnyArgsAndReturn( RCC_REQUEST_OK );
    Rcc_Get_OscDiv_ReturnThruPtr_oscDiv( &utUcpd_HsiDiv );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_UCPD1, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, config->IrqPriority, NVIC_REQUEST_OK );

    if( UCPD_FRSTX_PIN_UNUSED != config->FrsTxPin )
    {
        Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    }
    else
    {
        /* No FRSTX pin, no Gpio call is expected */
    }

    if( UCPD_XFER_MODE_DMA == config->XferMode )
    {
        Gpdma_Get_DefaultConfig_ExpectAnyArgsAndReturn( GPDMA_REQUEST_OK );
        Gpdma_Set_InterruptActive_ExpectAndReturn( config->DmaPeriphId, config->DmaTxChannelId, GPDMA_REQUEST_OK );
        Gpdma_Get_DefaultConfig_ExpectAnyArgsAndReturn( GPDMA_REQUEST_OK );
        Gpdma_Set_InterruptActive_ExpectAndReturn( config->DmaPeriphId, config->DmaRxChannelId, GPDMA_REQUEST_OK );
    }
    else
    {
        /* The interrupt mode uses no channel, no Gpdma call is expected */
    }

    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_UCPD1, NVIC_REQUEST_OK );
}


/** Initializes the module with the configuration of the tests (the mock chain of Ucpd_Init) */
static void UtUcpd_Do_Init( ucpd_Role_t role,
                            ucpd_XferMode_t xferMode )
{
    const ucpd_Config_t config = UtUcpd_Get_Config( role, xferMode );

    UtUcpd_Expect_Init( &config, UT_UCPD_HSI_DIV_2 );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );
}


/** Puts the module into the attached state of the given orientation (as the Type-C event does) */
static void UtUcpd_Set_Attached( ucpd_Orientation_t orientation )
{
    ucpd_InstanceData_t * instance = UCPD_NULL_PTR;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, UcpdPriv_Get_Instance( &instance ) );

    instance->Orientation = orientation;
}


/** Presets UCPD_SR and calls the registered interrupt handler */
static void UtUcpd_Run_Isr( uint32_t srValue )
{
    TEST_ASSERT_NOT_NULL( utUcpd_Isr );

    UCPD1->SR = srValue;
    utUcpd_Isr();
}


/** Value of the TYPEC_VSTATE fields of UCPD_SR */
static uint32_t UtUcpd_Get_VState( uint32_t cc1VState,
                                   uint32_t cc2VState )
{
    return ( ( cc1VState << UCPD_SR_TYPEC_VSTATE_CC1_Pos ) | ( cc2VState << UCPD_SR_TYPEC_VSTATE_CC2_Pos ) );
}


/** Value of UCPD_CFG1 without UCPDEN and the DMA bits the module writes for a prescaler and a mask */
static uint32_t UtUcpd_Get_Cfg1( uint32_t pscValue,
                                 uint32_t rxMask )
{
    return ( ( pscValue << UCPD_CFG1_PSC_UCPDCLK_Pos                  ) |
             ( UT_UCPD_TRANSWIN << UCPD_CFG1_TRANSWIN_Pos             ) |
             ( UT_UCPD_IFRGAP << UCPD_CFG1_IFRGAP_Pos                 ) |
             ( UT_UCPD_HBITCLKDIV_8MHZ << UCPD_CFG1_HBITCLKDIV_Pos    ) |
             ( rxMask << UCPD_CFG1_RXORDSETEN_Pos                     ) );
}


/** Expects the Gpdma and Cache calls that arm the receive channel */
static void UtUcpd_Expect_RxArm( void )
{
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    Gpdma_Set_ChannelInactive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
    Gpdma_Set_BlockSize_ExpectAndReturn( config.DmaPeriphId,
                                         config.DmaRxChannelId,
                                         UT_UCPD_BUFFER_SIZE,
                                         GPDMA_REQUEST_OK );
    Gpdma_Set_DestinationAddr_ExpectAnyArgsAndReturn( GPDMA_REQUEST_OK );
    Cache_Set_InvalidateRange_ExpectAnyArgsAndReturn( CACHE_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( config.DmaPeriphId, config.DmaRxChannelId, GPDMA_REQUEST_OK );
}


/** Expects the Gpdma and Cache calls that arm the transmit channel */
static void UtUcpd_Expect_TxStart( void )
{
    const ucpd_Config_t config = UtUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    Gpdma_Set_BlockSize_ExpectAndReturn( config.DmaPeriphId,
                                         config.DmaTxChannelId,
                                         UT_UCPD_MESSAGE_LENGTH,
                                         GPDMA_REQUEST_OK );
    Gpdma_Set_SourceAddr_ExpectAnyArgsAndReturn( GPDMA_REQUEST_OK );
    Cache_Set_CleanRange_ExpectAnyArgsAndReturn( CACHE_REQUEST_OK );
    Gpdma_Set_ChannelActive_ExpectAndReturn( config.DmaPeriphId, config.DmaTxChannelId, GPDMA_REQUEST_OK );
}


/** Arms the receiver of the interrupt mode with the receive buffer of the tests */
static void UtUcpd_Start_Rx( void )
{
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( utUcpd_RxBuffer, UT_UCPD_BUFFER_SIZE ) );
}


/** Runs the interrupts of one received message: the ordered set, one byte and the message end */
static void UtUcpd_Receive_Message( uint32_t ordSetCode,
                                    uint32_t payloadSize,
                                    uint32_t errorFlag )
{
    UCPD1->RX_ORDSET = ordSetCode;
    UtUcpd_Run_Isr( UCPD_SR_RXORDDET );

    UtUcpd_Run_Isr( UCPD_SR_RXNE );

    UCPD1->RX_PAYSZ = payloadSize;
    UtUcpd_Run_Isr( UCPD_SR_RXMSGEND | errorFlag );
}

#endif /* UCPD1 */
