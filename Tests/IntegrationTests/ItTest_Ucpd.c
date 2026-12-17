/**
 * \author Mr.Nobody
 * \file ItTest_Ucpd.c
 * \ingroup Ucpd
 * \brief Integration tests of the USB Type-C / Power Delivery (UCPD) module on target.
 *
 * Ucpd module runs on the MCU together with the real RCC, NVIC, GPIO, GPDMA and Cache modules and the
 * hardware. The tests verify what the unit tests (emulated registers) cannot: the initialization and the
 * read-back of the real peripheral in the interrupt and in the DMA mode, the role and Rp changes, the
 * decoding of the CC line levels of a real line and the reconfiguration for the ordered set mask.
 *
 * Used resources:
 * - UCPD1, HSI oscillator (kernel clock), GPDMA1 channels 0 and 1 (DMA mode test)
 * - no external wiring is required; the tests do not assume a partner on the Type-C connector and work with
 *   a cable plugged or not. The tests that need a Type-C partner (attach with a known Rp / Rd, the PD
 *   message exchange, the hard reset on the line, the FRS) are ignored.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Ucpd_Port.h"                      /* Module under test              */
#include "Stm32.h"                          /* UCPD1 instance definition      */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static ucpd_Config_t        ItUcpd_Get_Config           ( ucpd_Role_t role,
                                                          ucpd_XferMode_t xferMode );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Interrupt priority used by tests */
#define IT_UCPD_IRQ_PRIO                    ( 5u )

/** Interrupt priority set by the priority test */
#define IT_UCPD_IRQ_PRIO_OTHER              ( 6u )

/** Size of the receive buffer */
#define IT_UCPD_BUFFER_SIZE                 ( 32u )

/** Receive buffer of the tests */
static ucpd_Data_t                          itUcpd_RxBuffer[ IT_UCPD_BUFFER_SIZE ];

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    /* Nothing to prepare, every test initializes the module itself */
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case */
}

/* =============================== TESTS ==================================== */

/**
 * \brief   Ucpd_Init() of a sink in the interrupt mode starts the peripheral and Ucpd_Deinit() stops it.
 *
 * \par Expected results
 * - Ucpd_Init() returns UCPD_REQUEST_OK, the role reads back as the sink, the CC states and the orientation
 *   can be read, Ucpd_Deinit() returns UCPD_REQUEST_OK and a second Ucpd_Deinit() UCPD_REQUEST_ERROR.
 */
void It_Ucpd_Init_SinkIsrMode_StartsAndStops( void )
{
    ucpd_Config_t      config      = ItUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    ucpd_Role_t        role        = UCPD_ROLE_CNT;
    ucpd_CcState_t     cc1State    = UCPD_CC_STATE_CNT;
    ucpd_CcState_t     cc2State    = UCPD_CC_STATE_CNT;
    ucpd_Orientation_t orientation = UCPD_ORIENTATION_CNT;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_SINK, role );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );
    TEST_ASSERT_TRUE( UCPD_CC_STATE_CNT > cc1State );
    TEST_ASSERT_TRUE( UCPD_CC_STATE_CNT > cc2State );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Orientation( &orientation ) );
    TEST_ASSERT_TRUE( UCPD_ORIENTATION_CNT > orientation );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Deinit() );
}


/**
 * \brief   Ucpd_Init() of a source advertises the Rp, the Rp and the role can be changed at run time.
 *
 * \par Expected results
 * - The Rp 3.0 A reads back, after Ucpd_Set_RpValue( 1.5 A ) it reads 1.5 A, after Ucpd_Set_Role( sink ) the
 *   role reads sink; Ucpd_Set_Role() with an invalid role returns UCPD_REQUEST_ERROR.
 */
void It_Ucpd_SetRoleAndRp_Source_ReadBack( void )
{
    ucpd_Config_t  config  = ItUcpd_Get_Config( UCPD_ROLE_SOURCE, UCPD_XFER_MODE_ISR );
    ucpd_Role_t    role    = UCPD_ROLE_CNT;
    ucpd_RpValue_t rpValue = UCPD_RP_CNT;

    config.RpValue = UCPD_RP_3_0A;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_RpValue( &rpValue ) );
    TEST_ASSERT_EQUAL( UCPD_RP_3_0A, rpValue );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_RpValue( UCPD_RP_1_5A ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_RpValue( &rpValue ) );
    TEST_ASSERT_EQUAL( UCPD_RP_1_5A, rpValue );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_Role( UCPD_ROLE_SINK ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_SINK, role );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_Role( UCPD_ROLE_CNT ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
}


/**
 * \brief   Ucpd_Init() of a dual role port toggles the role in Ucpd_Task() without a failure.
 *
 * \par Expected results
 * - Ucpd_Init() with the dual role returns UCPD_REQUEST_OK, the calls of Ucpd_Task() keep the module working
 *   (the role reads back as the dual role and the CC states can be read).
 */
void It_Ucpd_Task_Drp_KeepsModuleWorking( void )
{
    ucpd_Config_t  config   = ItUcpd_Get_Config( UCPD_ROLE_DRP, UCPD_XFER_MODE_ISR );
    ucpd_Role_t    role     = UCPD_ROLE_CNT;
    ucpd_CcState_t cc1State = UCPD_CC_STATE_CNT;
    ucpd_CcState_t cc2State = UCPD_CC_STATE_CNT;

    config.DrpSinkTicks   = 1u;
    config.DrpSourceTicks = 1u;
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    for( uint32_t idx = 0u; ( IT_UCPD_BUFFER_SIZE > idx ); idx++ )
    {
        Ucpd_Task();
    }

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_Role( &role ) );
    TEST_ASSERT_EQUAL( UCPD_ROLE_DRP, role );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_CcState( &cc1State, &cc2State ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
}


/**
 * \brief   Ucpd_Init() in the DMA mode initializes the Gpdma channels and Ucpd_Set_PdRxStart() arms the receiver.
 *
 * \par Expected results
 * - Ucpd_Init() returns UCPD_REQUEST_OK, Ucpd_Set_PdRxStart() and Ucpd_Set_PdRxStop() return
 *   UCPD_REQUEST_OK, Ucpd_Deinit() returns UCPD_REQUEST_OK.
 */
void It_Ucpd_Init_DmaMode_ArmsReceiver( void )
{
    ucpd_Config_t config = ItUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_DMA );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStart( itUcpd_RxBuffer, IT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_PdRxStart( itUcpd_RxBuffer, IT_UCPD_BUFFER_SIZE ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_PdRxStop() );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
}


/**
 * \brief   Ucpd_Set_RxOrderedSetMask() reconfigures the running peripheral and the interrupt priority is kept.
 *
 * \par Expected results
 * - The mask change returns UCPD_REQUEST_OK, an invalid mask UCPD_REQUEST_ERROR, the priority set by
 *   Ucpd_Set_IrqPriority() reads back.
 */
void It_Ucpd_SetRxOrderedSetMask_Running_Reconfigures( void )
{
    ucpd_Config_t  config      = ItUcpd_Get_Config( UCPD_ROLE_SINK, UCPD_XFER_MODE_ISR );
    ucpd_IrqPrio_t irqPriority = 0u;

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Init( &config ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_RxOrderedSetMask( UCPD_RX_MASK_SOP | UCPD_RX_MASK_HARD_RESET ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_RxOrderedSetMask( (ucpd_RxMask_t)~UCPD_RX_MASK_ALL ) );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Set_IrqPriority( IT_UCPD_IRQ_PRIO_OTHER ) );
    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( IT_UCPD_IRQ_PRIO_OTHER, irqPriority );

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Deinit() );
}


/**
 * \brief   Ucpd_Set_DeadBatteryInactive() returns the error: the Pwr module has no function for the bit.
 *
 * \par Expected results
 * - The request returns UCPD_REQUEST_ERROR.
 */
void It_Ucpd_Set_DeadBatteryInactive_NoPwrFunction_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( UCPD_REQUEST_ERROR, Ucpd_Set_DeadBatteryInactive() );
}


/**
 * \brief   The attach of a Type-C partner with a known Rp / Rd is reported (needs a partner).
 *
 * \par Expected results
 * - Ignored: no Type-C partner (source, sink or tester) is wired to the board of the integration test.
 */
void It_Ucpd_Attach_KnownPartner_ReportsConnection( void )
{
    TEST_IGNORE_MESSAGE( "Needs a Type-C partner with a known Rp / Rd, none is wired" );
}


/**
 * \brief   A PD message exchange, the hard reset and the FRS with a partner (need a PD partner or analyser).
 *
 * \par Expected results
 * - Ignored: no PD partner is wired to the board of the integration test.
 */
void It_Ucpd_PdExchange_Partner_SendsAndReceives( void )
{
    TEST_IGNORE_MESSAGE( "Needs a PD partner or analyser, none is wired" );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief   Configuration of the tests: default values with the given role and transfer mode.
 *
 * \param role     [in] : Power role.
 * \param xferMode [in] : Transfer mode of the PD data.
 *
 * \return Configuration structure.
 */
static ucpd_Config_t ItUcpd_Get_Config( ucpd_Role_t role,
                                        ucpd_XferMode_t xferMode )
{
    ucpd_Config_t config;

#if !defined(UCPD1)
    TEST_IGNORE_MESSAGE( "No UCPD1 on this line" );
#endif /* UCPD1 */

    TEST_ASSERT_EQUAL( UCPD_REQUEST_OK, Ucpd_Get_DefaultConfig( &config ) );

    config.Role        = role;
    config.XferMode    = xferMode;
    config.IrqPriority = IT_UCPD_IRQ_PRIO;

    return ( config );
}
