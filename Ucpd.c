/**
 * \author Mr.Nobody
 * \file Ucpd.c
 * \ingroup Ucpd
 * \brief Ucpd module functionality
 *
 * Implementation for the STM32H5 lines. The UCPD peripheral exists on every line except STM32H503
 * (CMSIS definition \c UCPD1); every public function checks it (\c defined(UCPD1)): on STM32H503 it
 * only returns \ref UCPD_REQUEST_ERROR (\ref Ucpd_Task does nothing, \ref Ucpd_Get_ModuleVersion
 * returns the version). The module owns the UCPD registers (Ucpd_Reg.c), the PD data move by the
 * byte level interrupts or by two Gpdma channels (UCPD1_TX, UCPD1_RX requests) configured by the
 * application (DmaPeriphId / DmaTxChannelId / DmaRxChannelId / DmaPriority of ucpd_Config_t).
 *
 * Kernel clock note: the kernel clock of the UCPD is the HSI oscillator after its divider (RM0481 RCC
 * chapter, "To UCPD1"). The Rcc module lists APB1 as the source of UCPD1 for Rcc_Get_PeriphClk, so
 * that function is not used here; the HSI divider is read by Rcc_Get_OscDiv instead (see the README).
 *
 * Dead battery note: the Pwr module has no function for the dead battery bit (PWR_UCPDR.UCPD_DBDIS),
 * so \ref Ucpd_Set_DeadBatteryInactive returns \ref UCPD_REQUEST_ERROR until it has one (see the README).
 *
 * Trimming note: the software trimming of the Rp / Rd devices (UCPD_CFG3, RM0481 62.5.5) is not
 * implemented, the hardware trimming stays active until the first write of UCPD_CFG3 (see the README).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Ucpd.h"                           /* Own header include             */
#include "Ucpd_Reg.h"                       /* Register access                */
#include "Rcc_Port.h"                       /* RCC Port module definitions    */
#include "Gpio_Port.h"                      /* GPIO Port module definitions   */
#include "Gpdma_Port.h"                     /* GPDMA Port module definitions  */
#include "Cache_Port.h"                     /* Cache Port module definitions  */
#include "Stm32.h"                          /* UCPD registers definition      */
/* ============================== TYPEDEFS ================================== */

/* ======================== FORWARD DECLARATIONS ============================ */

#if defined(UCPD1)

static ucpd_RequestState_t UcpdPriv_InitAltFuncGpio ( gpio_PortId_t portId,
                                                      gpio_PinId_t pinId,
                                                      gpio_AltFunction_t altFunc );
static ucpd_RequestState_t UcpdPriv_From_Rcc        ( rcc_RequestState_t rccState );
static ucpd_RequestState_t UcpdPriv_From_Nvic       ( nvic_RequestState_t nvicState );
static ucpd_RequestState_t UcpdPriv_Get_ClockConfig ( uint32_t * const cfg1Clock );
static ucpd_RequestState_t UcpdPriv_Configure_Hw    ( void );
static uint32_t            UcpdPriv_Get_CrValue     ( void );
static void                UcpdPriv_Set_Phy         ( void );
static ucpd_CcState_t      UcpdPriv_Decode_CcState  ( uint32_t vState );
static ucpd_Orientation_t  UcpdPriv_Eval_Orientation( ucpd_CcState_t cc1State,
                                                      ucpd_CcState_t cc2State,
                                                      ucpd_CcState_t * const commState );
static void                UcpdPriv_Get_CcStates    ( uint32_t srValue,
                                                      ucpd_CcState_t * const cc1State,
                                                      ucpd_CcState_t * const cc2State );
static ucpd_FunctionState_t UcpdPriv_Is_Transaction ( void );
static void                UcpdPriv_Set_Detached    ( void );
static uint32_t            UcpdPriv_Get_OrdSetCode  ( ucpd_OrderedSet_t orderedSet );
static ucpd_RequestState_t UcpdPriv_Dma_Init        ( ucpd_DmaChannelId_t channelId,
                                                      gpdma_Direction_t direction );
static ucpd_RequestState_t UcpdPriv_Dma_Stop        ( ucpd_DmaChannelId_t channelId );
static ucpd_RequestState_t UcpdPriv_Dma_Deinit      ( ucpd_DmaChannelId_t channelId );
static ucpd_RequestState_t UcpdPriv_Dma_TxStart     ( const ucpd_Data_t * const data,
                                                      ucpd_DataCnt_t length );
static ucpd_RequestState_t UcpdPriv_Dma_RxArm       ( void );
static void                UcpdPriv_Handle_TypeC    ( uint32_t srValue );
static void                UcpdPriv_Handle_Rx       ( uint32_t srValue );
static void                UcpdPriv_Handle_Tx       ( uint32_t srValue );
static void                UcpdPriv_Handle_Tx_End   ( ucpd_TxResult_t result );
static void                Ucpd_Dma_Error           ( gpdma_ErrorMaskId_t errorMask );
static void                Ucpd_Isr                 ( void );

#endif /* UCPD1 */

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Module version major number */
#define UCPD_VERSION_MAJOR                      ( 0u )

/** Module version minor number */
#define UCPD_VERSION_MINOR                      ( 1u )

/** Module version patch number */
#define UCPD_VERSION_PATCH                      ( 0u )

/** Frequency of the HSI oscillator before its divider, the kernel clock source of the UCPD [Hz] */
#define UCPD_KER_CLK_BASE_HZ                    ( 64000000u )

/** Highest recommended frequency of the PD clock (ucpd_clk) [Hz] */
#define UCPD_PD_CLK_MAX_HZ                      ( 9000000u )

/** Lowest allowed frequency of the PD clock (ucpd_clk) [Hz] */
#define UCPD_PD_CLK_MIN_HZ                      ( 6000000u )

/** Nominal frequency of the half bit clock (300 kbit/s BMC) [Hz] */
#define UCPD_HBIT_CLK_HZ                        ( 600000u )

/** Count of the prescaler steps of the PD clock (1, 2, 4, 8, 16) */
#define UCPD_PSC_CNT                            ( 5u )

/** Largest division ratio of the half bit clock divider */
#define UCPD_HBITCLKDIV_RATIO_MAX               ( 64u )

/** Value of the transition window field (ratio 10 of the half bit clock, 16.7 us) */
#define UCPD_TRANSWIN_VALUE                     ( 9u )

/** Value of the inter-frame gap field (ratio 15, the nominal value of USB PD 2.0) */
#define UCPD_IFRGAP_VALUE                       ( 14u )

/** Offset between the Rp value enumeration and the ANASUBMODE field of a source (0 means disabled) */
#define UCPD_ANASUBMODE_RP_OFFSET               ( 1u )

/** Both CC line PHYs enabled (UCPD_CR.CCENABLE) */
#define UCPD_CCENABLE_BOTH                      ( UCPD_CR_CCENABLE )

/** Type-C voltage state of a source: Ra on the line */
#define UCPD_VSTATE_SOURCE_RA                   ( 1u )

/** Type-C voltage state of a source: Rd on the line */
#define UCPD_VSTATE_SOURCE_RD                   ( 2u )

/** Type-C voltage state of a sink: Rp of the default USB current */
#define UCPD_VSTATE_SINK_RP_DEFAULT             ( 1u )

/** Type-C voltage state of a sink: Rp of 1.5 A */
#define UCPD_VSTATE_SINK_RP_1_5A                ( 2u )

/** Type-C voltage state of a sink: Rp of 3.0 A */
#define UCPD_VSTATE_SINK_RP_3_0A                ( 3u )

/** K-code Sync-1 */
#define UCPD_KCODE_SYNC1                        ( 0x18u )

/** K-code Sync-2 */
#define UCPD_KCODE_SYNC2                        ( 0x11u )

/** K-code Sync-3 */
#define UCPD_KCODE_SYNC3                        ( 0x06u )

/** Count of the Ucpd_Task calls of one DRP phase in the default configuration */
#define UCPD_DRP_TICKS_DEFAULT                  ( 100u )

/** Bit width of one K-code */
#define UCPD_KCODE_BIT_CNT                      ( 5u )

/** Ordered set to transmit: four K-codes, the first K-code is sent first */
#define UCPD_ORDSET_ENCODE( K1, K2, K3, K4 ) \
            ( ( (uint32_t)(K1) <<                          0u ) | \
              ( (uint32_t)(K2) << ( 1u * UCPD_KCODE_BIT_CNT ) ) | \
              ( (uint32_t)(K3) << ( 2u * UCPD_KCODE_BIT_CNT ) ) | \
              ( (uint32_t)(K4) << ( 3u * UCPD_KCODE_BIT_CNT ) )   )

/** Ordered set SOP (Sync-1, Sync-1, Sync-1, Sync-2) */
#define UCPD_TX_ORDSET_SOP                      ( UCPD_ORDSET_ENCODE( UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC2  ) )

/** Ordered set SOP' (Sync-1, Sync-1, Sync-3, Sync-3) */
#define UCPD_TX_ORDSET_SOP_P                    ( UCPD_ORDSET_ENCODE( UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC3, \
                                                              UCPD_KCODE_SYNC3  ) )

/** Ordered set SOP'' (Sync-1, Sync-3, Sync-1, Sync-3) */
#define UCPD_TX_ORDSET_SOP_PP                   ( UCPD_ORDSET_ENCODE( UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC3, \
                                                              UCPD_KCODE_SYNC1, \
                                                              UCPD_KCODE_SYNC3  ) )

/** Code of the received ordered set (UCPD_RX_ORDSET.RXORDSET): SOP */
#define UCPD_RX_ORDSET_CODE_SOP                 ( 0u )

/** Code of the received ordered set: SOP' */
#define UCPD_RX_ORDSET_CODE_SOP_P               ( 1u )

/** Code of the received ordered set: SOP'' */
#define UCPD_RX_ORDSET_CODE_SOP_PP              ( 2u )

/** Code of the received ordered set: cable reset */
#define UCPD_RX_ORDSET_CODE_CABLE_RESET         ( 5u )

/** Value of the transmit mode field: the packet defined by the other registers */
#define UCPD_TXMODE_PACKET                      ( 0u )

/** Value of the transmit mode field: the cable reset sequence */
#define UCPD_TXMODE_CABLE_RESET                 ( 1u )

/** Interrupts enabled for the whole time the module is initialized */
#define UCPD_IT_COMMON                          ( UCPD_IMR_TYPECEVT1IE | UCPD_IMR_TYPECEVT2IE | \
                                                  UCPD_IMR_RXORDDETIE  | UCPD_IMR_RXHRSTDETIE | \
                                                  UCPD_IMR_RXOVRIE     | UCPD_IMR_RXMSGENDIE  | \
                                                  UCPD_IMR_TXUNDIE     | UCPD_IMR_HRSTSENTIE  | \
                                                  UCPD_IMR_HRSTDISCIE  | UCPD_IMR_TXMSGABTIE  | \
                                                  UCPD_IMR_TXMSGSENTIE | UCPD_IMR_TXMSGDISCIE   )

/** Every flag of UCPD_SR that has a clear bit in UCPD_ICR */
#define UCPD_ICR_ALL                            ( UCPD_ICR_TXMSGDISCCF | UCPD_ICR_TXMSGSENTCF | \
                                                  UCPD_ICR_TXMSGABTCF  | UCPD_ICR_HRSTDISCCF  | \
                                                  UCPD_ICR_HRSTSENTCF  | UCPD_ICR_TXUNDCF     | \
                                                  UCPD_ICR_RXORDDETCF  | UCPD_ICR_RXHRSTDETCF | \
                                                  UCPD_ICR_RXOVRCF     | UCPD_ICR_RXMSGENDCF  | \
                                                  UCPD_ICR_TYPECEVT1CF | UCPD_ICR_TYPECEVT2CF | \
                                                  UCPD_ICR_FRSEVTCF                              )

/** Bits of UCPD_CR controlled by the role, the orientation, the receiver and the FRS detection */
#define UCPD_CR_PHY_MASK                        ( UCPD_CR_CCENABLE | UCPD_CR_ANAMODE | UCPD_CR_ANASUBMODE | \
                                                  UCPD_CR_PHYCCSEL | UCPD_CR_PHYRXEN | UCPD_CR_FRSRXEN      )

/** Gpdma errors reported by the module as \ref UCPD_ERROR_DMA */
#define UCPD_DMA_ERROR_MASK                     ( (gpdma_ErrorMaskId_t)( (uint32_t)GPDMA_ERROR_TRANSFER      | \
                                                                         (uint32_t)GPDMA_ERROR_CONFIG_UPDATE | \
                                                                         (uint32_t)GPDMA_ERROR_CONFIG_ERROR  | \
                                                                         (uint32_t)GPDMA_ERROR_TRIG_OVERRUN    ) )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

#if defined(UCPD1)

/** \brief Single UCPD instance run-time state (the device has only one instance) */
static ucpd_InstanceData_t    ucpd_Instance;

/** \brief Gpdma transfer list of the transmit channel (must be static, used by GPDMA HW) */
static gpdma_XferList_t       ucpd_DmaTxXferList;

/** \brief Gpdma transfer list of the receive channel (must be static, used by GPDMA HW) */
static gpdma_XferList_t       ucpd_DmaRxXferList;

/** \brief Gpdma transmit channel ownership (Gpdma does not support de-initialization of a single channel) */
static ucpd_FunctionState_t   ucpd_DmaTxChannelInit = UCPD_FUNCTION_INACTIVE;

/** \brief Gpdma receive channel ownership (Gpdma does not support de-initialization of a single channel) */
static ucpd_FunctionState_t   ucpd_DmaRxChannelInit = UCPD_FUNCTION_INACTIVE;

/** \brief Message handed to the receive callback (the data point into the receive buffer) */
static ucpd_PdMessage_t       ucpd_RxMessage;

#endif /* UCPD1 */

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns the module version.
 *
 * \return Module version.
 */
ucpd_ModuleVersion_t Ucpd_Get_ModuleVersion( void )
{
    ucpd_ModuleVersion_t version =
    {
        .Major = UCPD_VERSION_MAJOR,
        .Minor = UCPD_VERSION_MINOR,
        .Patch = UCPD_VERSION_PATCH,
    };

    return ( version );
}


/**
 * \brief Fills a configuration structure with safe default values (sink, default USB Rp, DRP periods of
 *        100 Task calls, all ordered sets detected, interrupt mode, no FRS pin, no callbacks).
 *
 * \param ucpdConfig [out] : Pointer to the configuration structure.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter.
 */
ucpd_RequestState_t Ucpd_Get_DefaultConfig( ucpd_Config_t * const ucpdConfig )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_NULL_PTR != ucpdConfig )
    {
        ucpdConfig->Role              = UCPD_ROLE_SINK;
        ucpdConfig->RpValue           = UCPD_RP_DEFAULT;
        ucpdConfig->DrpSourceTicks    = UCPD_DRP_TICKS_DEFAULT;
        ucpdConfig->DrpSinkTicks      = UCPD_DRP_TICKS_DEFAULT;
        ucpdConfig->RxMask            = UCPD_RX_MASK_ALL;
        ucpdConfig->XferMode          = UCPD_XFER_MODE_ISR;
        ucpdConfig->IrqPriority       = 0u;
        ucpdConfig->DmaPeriphId       = GPDMA_PERIPH_1;
        ucpdConfig->DmaTxChannelId    = GPDMA_CHANNEL_0;
        ucpdConfig->DmaRxChannelId    = GPDMA_CHANNEL_1;
        ucpdConfig->DmaPriority       = GPDMA_PRIORITY_LOW;
        ucpdConfig->FrsTxPin          = UCPD_FRSTX_PIN_UNUSED;
        ucpdConfig->ConnectionCallback = UCPD_NULL_PTR;
        ucpdConfig->PdRxCallback      = UCPD_NULL_PTR;
        ucpdConfig->PdTxCallback      = UCPD_NULL_PTR;
        ucpdConfig->HardResetCallback = UCPD_NULL_PTR;
        ucpdConfig->FrsCallback       = UCPD_NULL_PTR;
        ucpdConfig->ErrorCallback     = UCPD_NULL_PTR;

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)ucpdConfig;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Initializes the UCPD instance: the peripheral clock, the PD clock dividers, the FRS pin, the
 *        interrupt, the Gpdma channels (DMA mode) and the control registers; starts the CC line
 *        detection with the configured role. The result is verified by read-back; on a failure the
 *        instance is deinitialized.
 *
 * \note  The dead battery pull-downs are not released here, see \ref Ucpd_Set_DeadBatteryInactive.
 *
 * \param ucpdConfig [in] : Pointer to the configuration structure.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise (the instance is deinitialized).
 */
ucpd_RequestState_t Ucpd_Init( const ucpd_Config_t * const ucpdConfig )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_NULL_PTR      != ucpdConfig                                 ) &&
        ( UCPD_ROLE_CNT      >  ucpdConfig->Role                           ) &&
        ( UCPD_RP_CNT        >  ucpdConfig->RpValue                        ) &&
        ( UCPD_XFER_MODE_CNT >  ucpdConfig->XferMode                       ) &&
        ( 0u                 == ( ucpdConfig->RxMask & ~UCPD_RX_MASK_ALL ) )    )
    {
        uint32_t cfg1Clock = 0u;

        retState = UcpdPriv_Get_ClockConfig( &cfg1Clock );

        if( UCPD_REQUEST_OK == retState )
        {
            ucpd_Instance.Initialized  = UCPD_FUNCTION_ACTIVE;
            ucpd_Instance.Config       = *ucpdConfig;
            ucpd_Instance.Cfg1Clock    = cfg1Clock;
            ucpd_Instance.Orientation  = UCPD_ORIENTATION_NONE;
            ucpd_Instance.CommCcState  = UCPD_CC_STATE_OPEN;
            ucpd_Instance.DrpTickCnt   = 0u;
            ucpd_Instance.FrsActive    = UCPD_FUNCTION_INACTIVE;
            ucpd_Instance.RxActive     = UCPD_FUNCTION_INACTIVE;
            ucpd_Instance.RxInProgress = UCPD_FUNCTION_INACTIVE;
            ucpd_Instance.RxBuffer     = UCPD_NULL_PTR;
            ucpd_Instance.RxBufferSize = 0u;
            ucpd_Instance.RxIdx        = 0u;
            ucpd_Instance.RxOrderedSet = UCPD_ORDSET_SOP;
            ucpd_Instance.TxState      = UCPD_TX_STATE_IDLE;
            ucpd_Instance.TxHardReset  = UCPD_FUNCTION_INACTIVE;
            ucpd_Instance.TxData       = UCPD_NULL_PTR;
            ucpd_Instance.TxLength     = 0u;
            ucpd_Instance.TxIdx        = 0u;

            if( UCPD_ROLE_SOURCE == ucpdConfig->Role )
            {
                ucpd_Instance.ActiveRole = UCPD_ROLE_SOURCE;
            }
            else
            {
                /* A sink and a dual role port start as a sink */
                ucpd_Instance.ActiveRole = UCPD_ROLE_SINK;
            }

            retState = UcpdPriv_From_Rcc( Rcc_Set_PeriphActive( RCC_PERIPH_UCPD1 ) );
        }
        else
        {
            /* The kernel clock does not fit the PD clock range, no action required */
        }

        if( UCPD_REQUEST_OK == retState )
        {
            retState = UcpdPriv_From_Nvic( Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_UCPD1, Ucpd_Isr ) );
        }
        else
        {
            /* Previous step failed, no action required */
        }

        if( UCPD_REQUEST_OK == retState )
        {
            retState = UcpdPriv_From_Nvic( Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_UCPD1, ucpdConfig->IrqPriority ) );
        }
        else
        {
            /* Previous step failed, no action required */
        }

        if( ( UCPD_REQUEST_OK       == retState             ) &&
            ( UCPD_FRSTX_PIN_UNUSED != ucpdConfig->FrsTxPin )    )
        {
            retState = Ucpd_InitFrsTxGpio( ucpdConfig->FrsTxPin );
        }
        else
        {
            /* Previous step failed or FRS is not used, no action required */
        }

        if( ( UCPD_REQUEST_OK    == retState             ) &&
            ( UCPD_XFER_MODE_DMA == ucpdConfig->XferMode )    )
        {
            retState = UcpdPriv_Dma_Init( ucpdConfig->DmaTxChannelId, GPDMA_DIR_MEMORY_TO_PERIPH );

            if( UCPD_REQUEST_OK == retState )
            {
                retState = UcpdPriv_Dma_Init( ucpdConfig->DmaRxChannelId, GPDMA_DIR_PERIPH_TO_MEMORY );
            }
            else
            {
                /* Transmit channel failed, no action required */
            }
        }
        else
        {
            /* Previous step failed or the interrupt mode is used, no action required */
        }

        if( UCPD_REQUEST_OK == retState )
        {
            retState = UcpdPriv_Configure_Hw();
        }
        else
        {
            /* Previous step failed, no action required */
        }

        if( UCPD_REQUEST_OK == retState )
        {
            retState = UcpdPriv_From_Nvic( Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_UCPD1 ) );
        }
        else
        {
            /* Previous step failed, no action required */
        }

        if( UCPD_REQUEST_OK != retState )
        {
            (void)Ucpd_Deinit();
            retState = UCPD_REQUEST_ERROR;
        }
        else
        {
            /* Interface is enabled and detects the CC lines, no action required */
        }
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)ucpdConfig;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Deinitializes the UCPD instance: stops the Gpdma channels, disables the peripheral (all control
 *        bits return to their reset values) and the interrupt and disables the peripheral clock.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance.
 */
ucpd_RequestState_t Ucpd_Deinit( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized )
    {
        if( UCPD_XFER_MODE_DMA == ucpd_Instance.Config.XferMode )
        {
            (void)UcpdPriv_Dma_Deinit( ucpd_Instance.Config.DmaTxChannelId );
            (void)UcpdPriv_Dma_Deinit( ucpd_Instance.Config.DmaRxChannelId );
        }
        else
        {
            /* The interrupt mode uses no channel, no action required */
        }

        (void)Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_UCPD1 );
        Ucpd_Set_RegWrite( UCPD_REG_IMR, 0u );
        (void)Ucpd_Reg_Set_Disable();
        (void)Rcc_Set_PeriphInactive( RCC_PERIPH_UCPD1 );

        ucpd_Instance.Initialized = UCPD_FUNCTION_INACTIVE;

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Instance not initialized, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Periodic work of the module: the toggling of a dual role port. While no partner is attached,
 *        the port changes between Rp and Rd after the configured number of calls; an attached partner
 *        stops the toggling. Call it with a constant period.
 */
void Ucpd_Task( void )
{
#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized  ) &&
        ( UCPD_ROLE_DRP          == ucpd_Instance.Config.Role  ) &&
        ( UCPD_ORIENTATION_NONE  == ucpd_Instance.Orientation  ) &&
        ( UCPD_TX_STATE_IDLE     == ucpd_Instance.TxState      ) &&
        ( UCPD_FUNCTION_INACTIVE == ucpd_Instance.RxInProgress )    )
    {
        ucpd_DrpTicks_t period = ucpd_Instance.Config.DrpSinkTicks;

        if( UCPD_ROLE_SOURCE == ucpd_Instance.ActiveRole )
        {
            period = ucpd_Instance.Config.DrpSourceTicks;
        }
        else
        {
            /* A sink phase, the sink period is used */
        }

        ucpd_Instance.DrpTickCnt++;

        if( ucpd_Instance.DrpTickCnt >= period )
        {
            if( UCPD_ROLE_SOURCE == ucpd_Instance.ActiveRole )
            {
                ucpd_Instance.ActiveRole = UCPD_ROLE_SINK;
            }
            else
            {
                ucpd_Instance.ActiveRole = UCPD_ROLE_SOURCE;
            }

            ucpd_Instance.DrpTickCnt = 0u;
            UcpdPriv_Set_Phy();
        }
        else
        {
            /* The phase is not over, no action required */
        }
    }
    else
    {
        /* Not a toggling dual role port, no action required */
    }
#else
    return;
#endif /* UCPD1 */
}


/**
 * \brief Sets the power role. Accepted only when no PD transaction is running. A role change of an
 *        attached port detaches it (the connection callback reports the detach).
 *
 * \param role [in] : New role (a dual role port starts as a sink).
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid role, an uninitialized
 *         instance or a running PD transaction.
 */
ucpd_RequestState_t Ucpd_Set_Role( ucpd_Role_t role )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    const ucpd_FunctionState_t transaction = UcpdPriv_Is_Transaction();

    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized ) &&
        ( UCPD_ROLE_CNT          >  role                      ) &&
        ( UCPD_FUNCTION_INACTIVE == transaction               )    )
    {
        ucpd_Instance.Config.Role = role;
        ucpd_Instance.DrpTickCnt  = 0u;

        if( UCPD_ROLE_SOURCE == role )
        {
            ucpd_Instance.ActiveRole = UCPD_ROLE_SOURCE;
        }
        else
        {
            ucpd_Instance.ActiveRole = UCPD_ROLE_SINK;
        }

        UcpdPriv_Set_Detached();
        UcpdPriv_Set_Phy();

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, uninitialized instance or running transaction, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)role;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the configured power role.
 *
 * \param role [out] : Pointer to the role.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_Role( ucpd_Role_t * const role )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != role                      )    )
    {
        *role    = ucpd_Instance.Config.Role;
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)role;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Sets the current a source advertises. Accepted only when no PD transaction is running; while
 *        the port is a sink the value is stored and advertised when the port becomes a source.
 *
 * \param rpValue [in] : New Rp value.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid value, an uninitialized
 *         instance or a running PD transaction.
 */
ucpd_RequestState_t Ucpd_Set_RpValue( ucpd_RpValue_t rpValue )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    const ucpd_FunctionState_t transaction = UcpdPriv_Is_Transaction();

    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized ) &&
        ( UCPD_RP_CNT            >  rpValue                   ) &&
        ( UCPD_FUNCTION_INACTIVE == transaction               )    )
    {
        ucpd_Instance.Config.RpValue = rpValue;
        UcpdPriv_Set_Phy();

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, uninitialized instance or running transaction, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)rpValue;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the current a source advertises.
 *
 * \param rpValue [out] : Pointer to the Rp value.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_RpValue( ucpd_RpValue_t * const rpValue )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != rpValue                   )    )
    {
        *rpValue = ucpd_Instance.Config.RpValue;
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)rpValue;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the state of both CC lines as the hardware detects them now (debounced).
 *
 * \param cc1State [out] : Pointer to the state of CC1.
 * \param cc2State [out] : Pointer to the state of CC2.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_CcState( ucpd_CcState_t * const cc1State, ucpd_CcState_t * const cc2State )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != cc1State                  ) &&
        ( UCPD_NULL_PTR        != cc2State                  )    )
    {
        const uint32_t srValue = Ucpd_Get_RegVal( UCPD_REG_SR, UCPD_SR_TYPEC_VSTATE_CC1 | UCPD_SR_TYPEC_VSTATE_CC2 );

        UcpdPriv_Get_CcStates( srValue, cc1State, cc2State );
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)cc1State;
    (void)cc2State;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the orientation of the attached partner as the hardware detects it now: the source
 *        looks for Rd, the sink for Rp.
 *
 * \param orientation [out] : Pointer to the orientation.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_Orientation( ucpd_Orientation_t * const orientation )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != orientation               )    )
    {
        const uint32_t srValue = Ucpd_Get_RegVal( UCPD_REG_SR, UCPD_SR_TYPEC_VSTATE_CC1 | UCPD_SR_TYPEC_VSTATE_CC2 );
        ucpd_CcState_t cc1State  = UCPD_CC_STATE_OPEN;
        ucpd_CcState_t cc2State  = UCPD_CC_STATE_OPEN;
        ucpd_CcState_t commState = UCPD_CC_STATE_OPEN;

        UcpdPriv_Get_CcStates( srValue, &cc1State, &cc2State );
        *orientation = UcpdPriv_Eval_Orientation( cc1State, cc2State, &commState );
        retState     = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)orientation;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Releases the dead battery pull-downs of the CC pins (PWR_UCPDR.UCPD_DBDIS).
 *
 * \note  Not available: the Pwr module has no function for the dead battery bit and the register of
 *        another peripheral is not accessed here. The pull-downs are released by Rcc_Init() (the Rcc
 *        module sets the bit at every start). Returns \ref UCPD_REQUEST_ERROR until the Pwr module
 *        offers the function.
 *
 * \return UCPD_REQUEST_ERROR.
 */
ucpd_RequestState_t Ucpd_Set_DeadBatteryInactive( void )
{
    return ( UCPD_REQUEST_ERROR );
}


/**
 * \brief Arms the receiver: the messages of the ordered sets enabled in the mask are delivered to the
 *        PdRxCallback, one at a time, into the buffer (the data are valid during the callback, the
 *        buffer is reused for the next message). The receiver listens on the attached CC line.
 *
 * \param buffer     [out] : Receive buffer.
 * \param bufferSize [in]  : Size of the buffer in bytes.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter, an uninitialized
 *         instance or an armed receiver.
 */
ucpd_RequestState_t Ucpd_Set_PdRxStart( ucpd_Data_t * const buffer, ucpd_DataCnt_t bufferSize )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized ) &&
        ( UCPD_FUNCTION_INACTIVE == ucpd_Instance.RxActive    ) &&
        ( UCPD_NULL_PTR          != buffer                    ) &&
        ( 0u                     <  bufferSize                )    )
    {
        ucpd_Instance.RxBuffer     = buffer;
        ucpd_Instance.RxBufferSize = bufferSize;
        ucpd_Instance.RxIdx        = 0u;
        ucpd_Instance.RxInProgress = UCPD_FUNCTION_INACTIVE;
        ucpd_Instance.RxActive     = UCPD_FUNCTION_ACTIVE;

        retState = UCPD_REQUEST_OK;

        if( UCPD_XFER_MODE_DMA == ucpd_Instance.Config.XferMode )
        {
            retState = UcpdPriv_Dma_RxArm();
        }
        else
        {
            Ucpd_Set_RegBit( UCPD_REG_IMR, UCPD_IMR_RXNEIE );
        }

        if( UCPD_REQUEST_OK == retState )
        {
            UcpdPriv_Set_Phy();
        }
        else
        {
            ucpd_Instance.RxActive = UCPD_FUNCTION_INACTIVE;
        }
    }
    else
    {
        /* Invalid parameter, uninitialized instance or armed receiver, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)buffer;
    (void)bufferSize;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Disarms the receiver. A message being received is lost.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance.
 */
ucpd_RequestState_t Ucpd_Set_PdRxStop( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized )
    {
        ucpd_Instance.RxActive     = UCPD_FUNCTION_INACTIVE;
        ucpd_Instance.RxInProgress = UCPD_FUNCTION_INACTIVE;

        Ucpd_Reset_RegBit( UCPD_REG_IMR, UCPD_IMR_RXNEIE );
        UcpdPriv_Set_Phy();

        retState = UCPD_REQUEST_OK;

        if( UCPD_XFER_MODE_DMA == ucpd_Instance.Config.XferMode )
        {
            retState = UcpdPriv_Dma_Stop( ucpd_Instance.Config.DmaRxChannelId );
        }
        else
        {
            /* The interrupt mode uses no channel, no action required */
        }
    }
    else
    {
        /* Uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Starts the transmission of a PD message (the CRC is added by the hardware). The end is reported
 *        by the PdTxCallback; a message discarded because a message is being received has to be sent
 *        again. The data must stay unchanged until the callback.
 *
 * \param message [in] : Message with the ordered set SOP, SOP' or SOP'', the data and the length.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid message, an uninitialized
 *         instance, a running transmission or a port without an attached partner.
 */
ucpd_RequestState_t Ucpd_Set_PdTxStart( const ucpd_PdMessage_t * const message )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE  == ucpd_Instance.Initialized ) &&
        ( UCPD_TX_STATE_IDLE    == ucpd_Instance.TxState     ) &&
        ( UCPD_ORIENTATION_NONE != ucpd_Instance.Orientation ) &&
        ( UCPD_NULL_PTR         != message                   )    )
    {
        if( ( UCPD_ORDSET_CABLE_RESET >  message->OrderedSet ) &&
            ( UCPD_NULL_PTR           != message->Data       ) &&
            ( UCPD_PAYLOAD_SIZE_MIN   <= message->Length     ) &&
            ( UCPD_PAYLOAD_SIZE_MAX   >= message->Length     )    )
        {
            ucpd_Instance.TxData   = message->Data;
            ucpd_Instance.TxLength = message->Length;
            ucpd_Instance.TxIdx    = 0u;
            ucpd_Instance.TxState  = UCPD_TX_STATE_BUSY;

            Ucpd_Set_RegWrite( UCPD_REG_TX_ORDSET, UcpdPriv_Get_OrdSetCode( message->OrderedSet ) );
            Ucpd_Set_RegWrite( UCPD_REG_TX_PAYSZ, message->Length );

            retState = UCPD_REQUEST_OK;

            if( UCPD_XFER_MODE_DMA == ucpd_Instance.Config.XferMode )
            {
                retState = UcpdPriv_Dma_TxStart( message->Data, message->Length );
            }
            else
            {
                Ucpd_Set_RegBit( UCPD_REG_IMR, UCPD_IMR_TXISIE );
            }

            if( UCPD_REQUEST_OK == retState )
            {
                Ucpd_Set_RegVal( UCPD_REG_CR, UCPD_CR_TXMODE | UCPD_CR_TXSEND, UCPD_CR_TXSEND );
            }
            else
            {
                ucpd_Instance.TxState = UCPD_TX_STATE_IDLE;
            }
        }
        else
        {
            /* Invalid message, no action required */
            retState = UCPD_REQUEST_ERROR;
        }
    }
    else
    {
        /* Invalid parameter, uninitialized instance, running transmission or no partner, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)message;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the state of the transmitter (a message, a reset or the data transfer is running or not).
 *
 * \param txState [out] : Pointer to the state.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_PdTxState( ucpd_TxState_t * const txState )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != txState                   )    )
    {
        *txState = ucpd_Instance.TxState;
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)txState;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Sets the ordered sets the receiver detects. The register is writable only while the peripheral
 *        is disabled, so the peripheral is reconfigured: a message being received is lost. Accepted only
 *        when no PD transaction is running.
 *
 * \param rxMask [in] : Bit mask of UCPD_RX_MASK_* items.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid mask, an uninitialized
 *         instance or a running PD transaction.
 */
ucpd_RequestState_t Ucpd_Set_RxOrderedSetMask( ucpd_RxMask_t rxMask )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    const ucpd_FunctionState_t transaction = UcpdPriv_Is_Transaction();

    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized      ) &&
        ( 0u                     == ( rxMask & ~UCPD_RX_MASK_ALL ) ) &&
        ( UCPD_FUNCTION_INACTIVE == transaction                    )    )
    {
        ucpd_Instance.Config.RxMask = rxMask;
        retState                    = UcpdPriv_Configure_Hw();
    }
    else
    {
        /* Invalid parameter, uninitialized instance or running transaction, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)rxMask;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Starts the transmission of the hard reset; it has the priority over a message being transmitted
 *        (the message is aborted). The end is reported by the PdTxCallback.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance or a port without
 *         an attached partner.
 */
ucpd_RequestState_t Ucpd_Set_HardReset( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE   == ucpd_Instance.Initialized ) &&
        ( UCPD_FUNCTION_INACTIVE == ucpd_Instance.TxHardReset ) &&
        ( UCPD_ORIENTATION_NONE  != ucpd_Instance.Orientation )    )
    {
        ucpd_Instance.TxHardReset = UCPD_FUNCTION_ACTIVE;
        ucpd_Instance.TxState     = UCPD_TX_STATE_BUSY;

        Ucpd_Set_RegBit( UCPD_REG_CR, UCPD_CR_TXHRST );

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Uninitialized instance, running hard reset or no partner, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Starts the transmission of the cable reset. The end is reported by the PdTxCallback.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance, a running
 *         transmission or a port without an attached partner.
 */
ucpd_RequestState_t Ucpd_Set_CableReset( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE  == ucpd_Instance.Initialized ) &&
        ( UCPD_TX_STATE_IDLE    == ucpd_Instance.TxState     ) &&
        ( UCPD_ORIENTATION_NONE != ucpd_Instance.Orientation )    )
    {
        ucpd_Instance.TxData   = UCPD_NULL_PTR;
        ucpd_Instance.TxLength = 0u;
        ucpd_Instance.TxIdx    = 0u;
        ucpd_Instance.TxState  = UCPD_TX_STATE_BUSY;

        Ucpd_Set_RegVal( UCPD_REG_CR,
                         UCPD_CR_TXMODE | UCPD_CR_TXSEND,
                         ( UCPD_TXMODE_CABLE_RESET << UCPD_CR_TXMODE_Pos ) | UCPD_CR_TXSEND );

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Uninitialized instance, running transmission or no partner, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Enables the detection of the fast role swap signal of the partner on the attached CC line; the
 *        FrsCallback reports it.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance or a port without
 *         an attached partner.
 */
ucpd_RequestState_t Ucpd_Set_FrsActive( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE  == ucpd_Instance.Initialized ) &&
        ( UCPD_ORIENTATION_NONE != ucpd_Instance.Orientation )    )
    {
        ucpd_Instance.FrsActive = UCPD_FUNCTION_ACTIVE;

        Ucpd_Set_RegWrite( UCPD_REG_ICR, UCPD_ICR_FRSEVTCF );
        Ucpd_Set_RegBit( UCPD_REG_IMR, UCPD_IMR_FRSEVTIE );
        UcpdPriv_Set_Phy();

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Uninitialized instance or no partner, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Disables the detection of the fast role swap signal.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance.
 */
ucpd_RequestState_t Ucpd_Set_FrsInactive( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized )
    {
        ucpd_Instance.FrsActive = UCPD_FUNCTION_INACTIVE;

        Ucpd_Reset_RegBit( UCPD_REG_IMR, UCPD_IMR_FRSEVTIE );
        UcpdPriv_Set_Phy();

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Generates the fast role swap signal on the FRSTX pin (the hardware ends the pulse by itself). The
 *        pin has to be configured in ucpd_Config_t.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance or without the pin.
 */
ucpd_RequestState_t Ucpd_Set_FrsSignal( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE  == ucpd_Instance.Initialized     ) &&
        ( UCPD_FRSTX_PIN_UNUSED != ucpd_Instance.Config.FrsTxPin )    )
    {
        Ucpd_Set_RegBit( UCPD_REG_CR, UCPD_CR_FRSTX );

        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Uninitialized instance or no FRSTX pin, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    /* No peripheral on the device, no action required */
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Sets the interrupt priority.
 *
 * \param irqPriority [in] : NVIC priority.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an uninitialized instance or when the Nvic
 *         module rejects the priority.
 */
ucpd_RequestState_t Ucpd_Set_IrqPriority( ucpd_IrqPrio_t irqPriority )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized )
    {
        retState = UcpdPriv_From_Nvic( Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_UCPD1, irqPriority ) );

        if( UCPD_REQUEST_OK == retState )
        {
            ucpd_Instance.Config.IrqPriority = irqPriority;
        }
        else
        {
            /* The Nvic module rejected the priority, no action required */
        }
    }
    else
    {
        /* Uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Gets the interrupt priority.
 *
 * \param irqPriority [out] : Pointer to the NVIC priority.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for an invalid parameter or an uninitialized
 *         instance.
 */
ucpd_RequestState_t Ucpd_Get_IrqPriority( ucpd_IrqPrio_t * const irqPriority )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.Initialized ) &&
        ( UCPD_NULL_PTR        != irqPriority               )    )
    {
        retState = UcpdPriv_From_Nvic( Nvic_Get_PeriphIrq_Prio( NVIC_PERIPH_IRQ_UCPD1, irqPriority ) );
    }
    else
    {
        /* Invalid parameter or uninitialized instance, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* UCPD1 */

    return ( retState );
}


/**
 * \brief Configures the UCPD1_FRSTX pin as an alternate function output.
 *
 * \param frsTxPin [in] : FRSTX pin.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for the unused pin or when the Gpio module
 *         rejects the configuration.
 */
ucpd_RequestState_t Ucpd_InitFrsTxGpio( ucpd_FrsTxPin_t frsTxPin )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

#if defined(UCPD1)
    if( UCPD_FRSTX_PIN_UNUSED != frsTxPin )
    {
        retState = UcpdPriv_InitAltFuncGpio( (gpio_PortId_t)UCPD_BIT_MASK_DECODE_PORT( frsTxPin ),
                                             (gpio_PinId_t)UCPD_BIT_MASK_DECODE_PIN( frsTxPin ),
                                             (gpio_AltFunction_t)UCPD_BIT_MASK_DECODE_AF( frsTxPin ) );
    }
    else
    {
        /* Unused pin, no action required */
        retState = UCPD_REQUEST_ERROR;
    }
#else
    (void)frsTxPin;
#endif /* UCPD1 */

    return ( retState );
}

/* ====================== PRIVATE EXPORTED FUNCTIONS ======================== */

#if defined(UCPD1)

/**
 * \brief Gives the unit tests access to the single instance state, so they can put the module into a
 *        state without the long chain of the Init steps. Not a part of the public interface.
 *
 * \param instance [out] : Pointer to the pointer to the instance state.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR for a null pointer.
 */
ucpd_RequestState_t UcpdPriv_Get_Instance( ucpd_InstanceData_t ** const instance )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

    if( UCPD_NULL_PTR != instance )
    {
        *instance = &ucpd_Instance;
        retState  = UCPD_REQUEST_OK;
    }
    else
    {
        /* Invalid parameter, no action required */
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Configures one GPIO pin as a UCPD alternate function output.
 *
 * \param portId  [in] : Port of the pin.
 * \param pinId   [in] : Pin identification.
 * \param altFunc [in] : Alternate function of the pin.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR when the Gpio module rejects a step.
 */
static ucpd_RequestState_t UcpdPriv_InitAltFuncGpio( gpio_PortId_t portId,
                                                     gpio_PinId_t pinId,
                                                     gpio_AltFunction_t altFunc )
{
    ucpd_RequestState_t retState  = UCPD_REQUEST_ERROR;
    gpio_Config_t       gpioConfig;
    gpio_RequestState_t gpioState = GPIO_REQUEST_ERROR;

    gpioConfig.PortId         = portId;
    gpioConfig.PinId          = pinId;
    gpioConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    gpioConfig.PinPull        = GPIO_PIN_PULL_NONE;
    gpioConfig.PinSpeed       = GPIO_PIN_SPEED_VERY_HIGH;
    gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    gpioConfig.PinAltFunction = altFunc;
    gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;
    gpioState                 = Gpio_Init( &gpioConfig );

    if( GPIO_REQUEST_OK == gpioState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* Gpio rejected the configuration, no action required */
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Converts the result of an Rcc request to the result of the module.
 *
 * \param rccState [in] : Result of the Rcc request.
 *
 * \return UCPD_REQUEST_OK for RCC_REQUEST_OK, otherwise UCPD_REQUEST_ERROR.
 */
static ucpd_RequestState_t UcpdPriv_From_Rcc( rcc_RequestState_t rccState )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

    if( RCC_REQUEST_OK == rccState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* The Rcc module rejected the request, no action required */
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Converts the result of a Nvic request to the result of the module.
 *
 * \param nvicState [in] : Result of the Nvic request.
 *
 * \return UCPD_REQUEST_OK for NVIC_REQUEST_OK, otherwise UCPD_REQUEST_ERROR.
 */
static ucpd_RequestState_t UcpdPriv_From_Nvic( nvic_RequestState_t nvicState )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

    if( NVIC_REQUEST_OK == nvicState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        /* The Nvic module rejected the request, no action required */
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Derives the clock fields of UCPD_CFG1 from the kernel clock (HSI after its divider): the
 *        prescaler brings the PD clock below 9 MHz (the range 6 - 9 MHz is recommended), the half bit
 *        divider makes the half bit clock about 600 kHz.
 *
 * \param cfg1Clock [out] : Prescaler, half bit divider, transition window and inter-frame gap fields.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR when the Rcc module fails or the kernel clock
 *         cannot be divided into the PD clock range.
 */
static ucpd_RequestState_t UcpdPriv_Get_ClockConfig( uint32_t * const cfg1Clock )
{
    ucpd_RequestState_t retState  = UCPD_REQUEST_ERROR;
    rcc_OscDiv_t        hsiDiv    = 0u;
    rcc_RequestState_t  rccState  = Rcc_Get_OscDiv( RCC_OSC_HSI64, &hsiDiv );

    if( ( RCC_REQUEST_OK == rccState ) &&
        ( 0u             <  hsiDiv   )    )
    {
        const uint32_t kerFreq   = UCPD_KER_CLK_BASE_HZ / hsiDiv;
        uint32_t       pscValue  = 0u;
        uint32_t       pdFreq    = kerFreq;

        for( uint32_t idx = 0u; UCPD_PSC_CNT > idx; idx++ )
        {
            if( UCPD_PD_CLK_MAX_HZ < pdFreq )
            {
                pscValue++;
                pdFreq = ( kerFreq >> pscValue );
            }
            else
            {
                /* The PD clock is in the range, no action required */
            }
        }

        const uint32_t hbitRatio = ( pdFreq + ( UCPD_HBIT_CLK_HZ / 2u ) ) / UCPD_HBIT_CLK_HZ;

        if( ( UCPD_PD_CLK_MAX_HZ        >= pdFreq    ) &&
            ( UCPD_PD_CLK_MIN_HZ        <= pdFreq    ) &&
            ( 0u                        <  hbitRatio ) &&
            ( UCPD_HBITCLKDIV_RATIO_MAX >= hbitRatio )    )
        {
            *cfg1Clock = ( ( pscValue << UCPD_CFG1_PSC_UCPDCLK_Pos ) |
                           ( UCPD_TRANSWIN_VALUE << UCPD_CFG1_TRANSWIN_Pos ) |
                           ( UCPD_IFRGAP_VALUE   << UCPD_CFG1_IFRGAP_Pos   ) |
                           ( ( hbitRatio - 1u )  << UCPD_CFG1_HBITCLKDIV_Pos ) );
            retState   = UCPD_REQUEST_OK;
        }
        else
        {
            /* The kernel clock does not fit the PD clock range, no action required */
            retState = UCPD_REQUEST_ERROR;
        }
    }
    else
    {
        /* The HSI divider is not available, no action required */
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the configuration registers (they are writable while the peripheral is disabled), enables
 *        the peripheral, programs the CC line control and the interrupts and verifies the control register
 *        by read-back. A running message and a pending event are lost.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR when the peripheral does not change its enable
 *         state or the control register does not read back.
 */
static ucpd_RequestState_t UcpdPriv_Configure_Hw( void )
{
    ucpd_RequestState_t retState = Ucpd_Reg_Set_Disable();

    if( UCPD_REQUEST_OK == retState )
    {
        uint32_t cfg1Value = ( ucpd_Instance.Cfg1Clock |
                               ( (uint32_t)ucpd_Instance.Config.RxMask << UCPD_CFG1_RXORDSETEN_Pos ) );

        if( UCPD_XFER_MODE_DMA == ucpd_Instance.Config.XferMode )
        {
            cfg1Value |= ( UCPD_CFG1_TXDMAEN | UCPD_CFG1_RXDMAEN );
        }
        else
        {
            /* The interrupt mode uses no DMA request, no action required */
        }

        Ucpd_Set_RegWrite( UCPD_REG_CFG1, cfg1Value );
        Ucpd_Set_RegWrite( UCPD_REG_CFG2, UCPD_CFG2_RXAFILTEN );

        retState = Ucpd_Reg_Set_Enable();
    }
    else
    {
        /* The peripheral did not stop, no action required */
    }

    if( UCPD_REQUEST_OK == retState )
    {
        const uint32_t crValue = UcpdPriv_Get_CrValue();

        Ucpd_Set_RegVal( UCPD_REG_CR, UCPD_CR_PHY_MASK, crValue );
        Ucpd_Set_RegWrite( UCPD_REG_ICR, UCPD_ICR_ALL );
        Ucpd_Set_RegWrite( UCPD_REG_IMR, UCPD_IT_COMMON );

        if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.RxActive )
        {
            Ucpd_Set_RegBit( UCPD_REG_IMR, UCPD_IMR_RXNEIE );
        }
        else
        {
            /* The receiver is not armed, no action required */
        }

        const uint32_t crReadBack = Ucpd_Get_RegVal( UCPD_REG_CR, UCPD_CR_PHY_MASK );

        if( crValue != crReadBack )
        {
            retState = UCPD_REQUEST_ERROR;
        }
        else
        {
            /* The control register reads back as written, no action required */
        }
    }
    else
    {
        /* Previous step failed, no action required */
    }

    return ( retState );
}


/**
 * \brief Builds the bits of UCPD_CR that follow the role, the Rp value, the orientation, the receiver and
 *        the FRS detection (UCPD_CR_PHY_MASK).
 *
 * \return Value of the bits of UCPD_CR_PHY_MASK.
 */
static uint32_t UcpdPriv_Get_CrValue( void )
{
    uint32_t crValue = UCPD_CCENABLE_BOTH;

    if( UCPD_ROLE_SINK == ucpd_Instance.ActiveRole )
    {
        crValue |= UCPD_CR_ANAMODE;
    }
    else
    {
        crValue |= ( ( (uint32_t)ucpd_Instance.Config.RpValue + UCPD_ANASUBMODE_RP_OFFSET ) <<
                     UCPD_CR_ANASUBMODE_Pos );
    }

    if( UCPD_ORIENTATION_CC2 == ucpd_Instance.Orientation )
    {
        crValue |= UCPD_CR_PHYCCSEL;
    }
    else
    {
        /* CC1 carries the communication or no partner is attached, no action required */
    }

    if( ( UCPD_FUNCTION_ACTIVE  == ucpd_Instance.RxActive    ) &&
        ( UCPD_ORIENTATION_NONE != ucpd_Instance.Orientation )    )
    {
        crValue |= UCPD_CR_PHYRXEN;
    }
    else
    {
        /* The receiver is not armed or no partner is attached, no action required */
    }

    if( UCPD_FUNCTION_ACTIVE == ucpd_Instance.FrsActive )
    {
        crValue |= UCPD_CR_FRSRXEN;
    }
    else
    {
        /* The FRS detection is not enabled, no action required */
    }

    return ( crValue );
}


/**
 * \brief Writes the bits of UCPD_CR that follow the role, the orientation, the receiver and the FRS
 *        detection (UCPD_CR_PHY_MASK) from the instance state.
 */
static void UcpdPriv_Set_Phy( void )
{
    Ucpd_Set_RegVal( UCPD_REG_CR, UCPD_CR_PHY_MASK, UcpdPriv_Get_CrValue() );
}


/**
 * \brief Decodes the Type-C voltage state of a CC line with the meaning of the active role (RM0481
 *        table "Coding for ANAMODE, ANASUBMODE and link with TYPEC_VSTATE_CCx").
 *
 * \param vState [in] : Value of the TYPEC_VSTATE_CCx field.
 *
 * \return State of the CC line.
 */
static ucpd_CcState_t UcpdPriv_Decode_CcState( uint32_t vState )
{
    ucpd_CcState_t ccState = UCPD_CC_STATE_OPEN;

    if( UCPD_ROLE_SOURCE == ucpd_Instance.ActiveRole )
    {
        if( UCPD_VSTATE_SOURCE_RA == vState )
        {
            ccState = UCPD_CC_STATE_RA;
        }
        else if( UCPD_VSTATE_SOURCE_RD == vState )
        {
            ccState = UCPD_CC_STATE_RD;
        }
        else
        {
            /* The highest level and the not used level mean nothing connected */
            ccState = UCPD_CC_STATE_OPEN;
        }
    }
    else
    {
        if( UCPD_VSTATE_SINK_RP_DEFAULT == vState )
        {
            ccState = UCPD_CC_STATE_RP_DEFAULT;
        }
        else if( UCPD_VSTATE_SINK_RP_1_5A == vState )
        {
            ccState = UCPD_CC_STATE_RP_1_5A;
        }
        else if( UCPD_VSTATE_SINK_RP_3_0A == vState )
        {
            ccState = UCPD_CC_STATE_RP_3_0A;
        }
        else
        {
            /* The lowest level is an open line (a sink cannot tell it from Ra) */
            ccState = UCPD_CC_STATE_OPEN;
        }
    }

    return ( ccState );
}


/**
 * \brief Decodes both CC line states from a UCPD_SR value.
 *
 * \param srValue  [in]  : Value of UCPD_SR (the TYPEC_VSTATE fields are used).
 * \param cc1State [out] : State of CC1.
 * \param cc2State [out] : State of CC2.
 */
static void UcpdPriv_Get_CcStates( uint32_t srValue,
                                   ucpd_CcState_t * const cc1State,
                                   ucpd_CcState_t * const cc2State )
{
    *cc1State = UcpdPriv_Decode_CcState( ( srValue & UCPD_SR_TYPEC_VSTATE_CC1 ) >> UCPD_SR_TYPEC_VSTATE_CC1_Pos );
    *cc2State = UcpdPriv_Decode_CcState( ( srValue & UCPD_SR_TYPEC_VSTATE_CC2 ) >> UCPD_SR_TYPEC_VSTATE_CC2_Pos );
}


/**
 * \brief Finds the CC line that carries the communication: the line with Rd (a source) or with Rp
 *        (a sink). CC1 is preferred when both lines qualify.
 *
 * \param cc1State  [in]  : State of CC1.
 * \param cc2State  [in]  : State of CC2.
 * \param commState [out] : State of the line that carries the communication (open when none).
 *
 * \return Orientation of the partner.
 */
static ucpd_Orientation_t UcpdPriv_Eval_Orientation( ucpd_CcState_t cc1State,
                                                     ucpd_CcState_t cc2State,
                                                     ucpd_CcState_t * const commState )
{
    ucpd_Orientation_t orientation = UCPD_ORIENTATION_NONE;

    *commState = UCPD_CC_STATE_OPEN;

    if( UCPD_ROLE_SINK == ucpd_Instance.ActiveRole )
    {
        /* A sink is attached to any Rp, the line with the Rp is the communication line */
        if( UCPD_CC_STATE_RP_DEFAULT <= cc1State )
        {
            orientation = UCPD_ORIENTATION_CC1;
            *commState  = cc1State;
        }
        else if( UCPD_CC_STATE_RP_DEFAULT <= cc2State )
        {
            orientation = UCPD_ORIENTATION_CC2;
            *commState  = cc2State;
        }
        else
        {
            /* No Rp on a line, no partner attached */
            orientation = UCPD_ORIENTATION_NONE;
        }
    }
    else
    {
        if( UCPD_CC_STATE_RD == cc1State )
        {
            orientation = UCPD_ORIENTATION_CC1;
            *commState  = cc1State;
        }
        else if( UCPD_CC_STATE_RD == cc2State )
        {
            orientation = UCPD_ORIENTATION_CC2;
            *commState  = cc2State;
        }
        else
        {
            /* No Rd on a line, no partner attached */
            orientation = UCPD_ORIENTATION_NONE;
        }
    }

    return ( orientation );
}


/**
 * \brief Tells whether a PD transaction is running: a transmission or the reception of a message.
 *
 * \return UCPD_FUNCTION_ACTIVE when a transaction is running.
 */
static ucpd_FunctionState_t UcpdPriv_Is_Transaction( void )
{
    ucpd_FunctionState_t transaction = UCPD_FUNCTION_INACTIVE;

    if( ( UCPD_TX_STATE_BUSY   == ucpd_Instance.TxState      ) ||
        ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.RxInProgress )    )
    {
        transaction = UCPD_FUNCTION_ACTIVE;
    }
    else
    {
        /* No transaction is running, no action required */
        transaction = UCPD_FUNCTION_INACTIVE;
    }

    return ( transaction );
}


/**
 * \brief Forgets an attached partner (a role change breaks the connection) and reports the detach.
 */
static void UcpdPriv_Set_Detached( void )
{
    if( UCPD_ORIENTATION_NONE != ucpd_Instance.Orientation )
    {
        ucpd_Instance.Orientation = UCPD_ORIENTATION_NONE;
        ucpd_Instance.CommCcState = UCPD_CC_STATE_OPEN;

        if( UCPD_NULL_PTR != ucpd_Instance.Config.ConnectionCallback )
        {
            ucpd_Instance.Config.ConnectionCallback( UCPD_CC_STATE_OPEN, UCPD_ORIENTATION_NONE );
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* No partner was attached, no action required */
    }
}


/**
 * \brief Returns the value of UCPD_TX_ORDSET of an ordered set.
 *
 * \param orderedSet [in] : SOP, SOP' or SOP''.
 *
 * \return Four K-codes of the ordered set.
 */
static uint32_t UcpdPriv_Get_OrdSetCode( ucpd_OrderedSet_t orderedSet )
{
    uint32_t ordSetCode = UCPD_TX_ORDSET_SOP;

    if( UCPD_ORDSET_SOP_P == orderedSet )
    {
        ordSetCode = UCPD_TX_ORDSET_SOP_P;
    }
    else if( UCPD_ORDSET_SOP_PP == orderedSet )
    {
        ordSetCode = UCPD_TX_ORDSET_SOP_PP;
    }
    else
    {
        /* SOP, no action required */
        ordSetCode = UCPD_TX_ORDSET_SOP;
    }

    return ( ordSetCode );
}


/**
 * \brief Initializes (or reuses) a Gpdma channel of the PD data and enables its error interrupt. The
 *        buffer address and size are set at every transfer.
 *
 * \param channelId [in] : Gpdma channel.
 * \param direction [in] : GPDMA_DIR_MEMORY_TO_PERIPH for the transmit channel, GPDMA_DIR_PERIPH_TO_MEMORY
 *                         for the receive channel.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise.
 */
static ucpd_RequestState_t UcpdPriv_Dma_Init( ucpd_DmaChannelId_t channelId,
                                              gpdma_Direction_t direction )
{
    ucpd_RequestState_t    retState    = UCPD_REQUEST_ERROR;
    gpdma_ConfigStruct_t   dmaConfig   = { 0 };
    gpdma_TransferConfig_t xferConfig  = { 0 };
    gpdma_RequestState_t   dmaState    = GPDMA_REQUEST_ERROR;
    ucpd_FunctionState_t * channelInit = &ucpd_DmaRxChannelInit;
    gpdma_XferList_t *     xferList    = &ucpd_DmaRxXferList;

    xferConfig.Direction              = direction;
    xferConfig.EventMode              = GPDMA_TRANSFER_EVENT_BLOCK;
    xferConfig.TriggerType            = GPDMA_TRG_NOT_USED;
    xferConfig.TriggerMode            = GPDMA_TRIGGER_BLOCK;
    xferConfig.RequestMode            = GPDMA_PERIPH_REQ_SINGLE;
    xferConfig.BlockSize              = 0u;
    xferConfig.BlockRepetitionCount   = 0u;
    xferConfig.SourceDataSize         = GPDMA_DATA_SIZE_8BITS;
    xferConfig.SourceBurstLength      = 1u;
    xferConfig.SourcePortId           = GPDMA_PORT_DEFAULT;
    xferConfig.SourceDataOp           = GPDMA_SRC_DATA_PRESERVE;
    xferConfig.DestinationDataSize    = GPDMA_DATA_SIZE_8BITS;
    xferConfig.DestinationBurstLength = 1u;
    xferConfig.DestinationPortId      = GPDMA_PORT_DEFAULT;
    xferConfig.DestinationDataOp      = GPDMA_DEST_DATA_PRESERVE;

    if( GPDMA_DIR_MEMORY_TO_PERIPH == direction )
    {
        xferConfig.RequestSource       = GPDMA_REQ_UCPD1_TX;
        xferConfig.SourceAddr          = 0u;
        xferConfig.SourceAddrMode      = GPDMA_ADDR_INCREMENT;
        xferConfig.DestinationAddr     = (gpdma_DstAddr_t)Ucpd_Reg_Get_TxDataRegAddr();
        xferConfig.DestinationAddrMode = GPDMA_ADDR_STATIC;
        channelInit                    = &ucpd_DmaTxChannelInit;
        xferList                       = &ucpd_DmaTxXferList;
    }
    else
    {
        xferConfig.RequestSource       = GPDMA_REQ_UCPD1_RX;
        xferConfig.SourceAddr          = (gpdma_SrcAddr_t)Ucpd_Reg_Get_RxDataRegAddr();
        xferConfig.SourceAddrMode      = GPDMA_ADDR_STATIC;
        xferConfig.DestinationAddr     = 0u;
        xferConfig.DestinationAddrMode = GPDMA_ADDR_INCREMENT;
    }

    dmaState = Gpdma_Get_DefaultConfig( &dmaConfig );

    dmaConfig.PeriphId            = (gpdma_PeriphId_t)ucpd_Instance.Config.DmaPeriphId;
    dmaConfig.ChannelId           = (gpdma_ChannelId_t)channelId;
    dmaConfig.ChannelPrio         = (gpdma_Priority_t)ucpd_Instance.Config.DmaPriority;
    dmaConfig.TransferExecMode    = GPDMA_XFER_EXEC_CONTINUOUS;
    dmaConfig.TransferConfig      = &xferConfig;
    dmaConfig.TransfersCount      = 1u;
    dmaConfig.XferListAccessMode  = GPDMA_TRANSFER_LIST_ACCESS_SINGLE;
    dmaConfig.XferList            = xferList;
    dmaConfig.TransferLockState   = GPDMA_TRANSFER_LIST_LOCKED;
    dmaConfig.TransferCompleteIsr = GPDMA_NULL_PTR;
    dmaConfig.HalfTransferIsr     = GPDMA_NULL_PTR;
    dmaConfig.ErrorIsr            = Ucpd_Dma_Error;
    dmaConfig.ErrorMask           = UCPD_DMA_ERROR_MASK;

    if( UCPD_FUNCTION_ACTIVE == *channelInit )
    {
        dmaState = Gpdma_Set_Priority( dmaConfig.PeriphId, dmaConfig.ChannelId, dmaConfig.ChannelPrio );
    }
    else if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Init( &dmaConfig );

        if( GPDMA_REQUEST_OK == dmaState )
        {
            *channelInit = UCPD_FUNCTION_ACTIVE;
        }
        else
        {
            /* Gpdma channel initialization failed */
        }
    }
    else
    {
        /* Default configuration is not available */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_InterruptActive( dmaConfig.PeriphId, dmaConfig.ChannelId );
    }
    else
    {
        /* Gpdma channel configuration failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disables a Gpdma channel (its configuration is kept, see \ref UcpdPriv_Dma_Init).
 *
 * \param channelId [in] : Gpdma channel.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise.
 */
static ucpd_RequestState_t UcpdPriv_Dma_Stop( ucpd_DmaChannelId_t channelId )
{
    ucpd_RequestState_t        retState = UCPD_REQUEST_ERROR;
    const gpdma_RequestState_t dmaState = Gpdma_Set_ChannelInactive( ucpd_Instance.Config.DmaPeriphId, channelId );

    if( GPDMA_REQUEST_OK == dmaState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disables a Gpdma channel and its interrupt (the channel configuration is kept).
 *
 * \param channelId [in] : Gpdma channel.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise.
 */
static ucpd_RequestState_t UcpdPriv_Dma_Deinit( ucpd_DmaChannelId_t channelId )
{
    ucpd_RequestState_t retState = UcpdPriv_Dma_Stop( channelId );

    if( UCPD_REQUEST_OK == retState )
    {
        const gpdma_RequestState_t dmaState = Gpdma_Set_InterruptInactive( ucpd_Instance.Config.DmaPeriphId,
                                                                           channelId );

        if( GPDMA_REQUEST_OK != dmaState )
        {
            retState = UCPD_REQUEST_ERROR;
        }
        else
        {
            /* The channel interrupt is disabled, no action required */
        }
    }
    else
    {
        /* The channel could not be disabled, no action required */
    }

    return ( retState );
}


/**
 * \brief Arms the transmit channel with the data of a message: cleans the data cache of the buffer and
 *        enables the channel, which moves the bytes on the requests of the UCPD.
 *
 * \param data   [in] : Message data.
 * \param length [in] : Count of the bytes.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise.
 */
static ucpd_RequestState_t UcpdPriv_Dma_TxStart( const ucpd_Data_t * const data,
                                                 ucpd_DataCnt_t length )
{
    ucpd_RequestState_t     retState   = UCPD_REQUEST_ERROR;
    const gpdma_PeriphId_t  dmaPeriph  = ucpd_Instance.Config.DmaPeriphId;
    const gpdma_ChannelId_t dmaChannel = ucpd_Instance.Config.DmaTxChannelId;
    gpdma_RequestState_t    dmaState   = Gpdma_Set_BlockSize( dmaPeriph, dmaChannel, (gpdma_BlockSize_t)length );

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_SourceAddr( dmaPeriph, dmaChannel, (gpdma_SrcAddr_t)data );
    }
    else
    {
        /* Block size configuration failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        (void)Cache_Set_CleanRange( CACHE_DATA, (uint32_t)data, length );
        dmaState = Gpdma_Set_ChannelActive( dmaPeriph, dmaChannel );
    }
    else
    {
        /* Source address configuration failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Arms the receive channel with the receive buffer (also after every received message): stops the
 *        channel, sets the size and the address, invalidates the data cache of the buffer and enables the
 *        channel, which moves the bytes on the requests of the UCPD.
 *
 * \return UCPD_REQUEST_OK on success, UCPD_REQUEST_ERROR otherwise.
 */
static ucpd_RequestState_t UcpdPriv_Dma_RxArm( void )
{
    ucpd_RequestState_t     retState   = UcpdPriv_Dma_Stop( ucpd_Instance.Config.DmaRxChannelId );
    const gpdma_PeriphId_t  dmaPeriph  = ucpd_Instance.Config.DmaPeriphId;
    const gpdma_ChannelId_t dmaChannel = ucpd_Instance.Config.DmaRxChannelId;
    gpdma_RequestState_t    dmaState   = GPDMA_REQUEST_ERROR;

    if( UCPD_REQUEST_OK == retState )
    {
        dmaState = Gpdma_Set_BlockSize( dmaPeriph, dmaChannel, (gpdma_BlockSize_t)ucpd_Instance.RxBufferSize );
    }
    else
    {
        /* The channel could not be disabled, no action required */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_DestinationAddr( dmaPeriph, dmaChannel, (gpdma_DstAddr_t)ucpd_Instance.RxBuffer );
    }
    else
    {
        /* Block size configuration failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        (void)Cache_Set_InvalidateRange( CACHE_DATA, (uint32_t)ucpd_Instance.RxBuffer, ucpd_Instance.RxBufferSize );
        dmaState = Gpdma_Set_ChannelActive( dmaPeriph, dmaChannel );
    }
    else
    {
        /* Destination address configuration failed */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        retState = UCPD_REQUEST_OK;
    }
    else
    {
        retState = UCPD_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Handles a change of the Type-C voltage level: evaluates the orientation, routes the receiver
 *        and the FRS detection to the communication line and reports an attach, a detach or a change of
 *        the advertised current.
 *
 * \param srValue [in] : Value of UCPD_SR read at the start of the interrupt.
 */
static void UcpdPriv_Handle_TypeC( uint32_t srValue )
{
    ucpd_CcState_t     cc1State  = UCPD_CC_STATE_OPEN;
    ucpd_CcState_t     cc2State  = UCPD_CC_STATE_OPEN;
    ucpd_CcState_t     commState = UCPD_CC_STATE_OPEN;
    ucpd_Orientation_t orientation = UCPD_ORIENTATION_NONE;

    UcpdPriv_Get_CcStates( srValue, &cc1State, &cc2State );
    orientation = UcpdPriv_Eval_Orientation( cc1State, cc2State, &commState );

    if( ( orientation != ucpd_Instance.Orientation ) ||
        ( commState   != ucpd_Instance.CommCcState )    )
    {
        ucpd_Instance.Orientation = orientation;
        ucpd_Instance.CommCcState = commState;

        UcpdPriv_Set_Phy();

        if( UCPD_NULL_PTR != ucpd_Instance.Config.ConnectionCallback )
        {
            ucpd_Instance.Config.ConnectionCallback( commState, orientation );
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* The evaluated state did not change, no action required */
    }
}


/**
 * \brief Handles the receiver events: the ordered set detection, the received bytes (interrupt mode),
 *        the end of a message, the hard reset and the overrun.
 *
 * \param srValue [in] : Value of UCPD_SR read at the start of the interrupt.
 */
static void UcpdPriv_Handle_Rx( uint32_t srValue )
{
    if( 0u != ( srValue & UCPD_SR_RXORDDET ) )
    {
        const uint32_t ordSetCode = Ucpd_Get_RegVal( UCPD_REG_RX_ORDSET, UCPD_RX_ORDSET_RXORDSET );

        ucpd_Instance.RxIdx        = 0u;
        ucpd_Instance.RxInProgress = UCPD_FUNCTION_ACTIVE;

        if( UCPD_RX_ORDSET_CODE_SOP_P == ordSetCode )
        {
            ucpd_Instance.RxOrderedSet = UCPD_ORDSET_SOP_P;
        }
        else if( UCPD_RX_ORDSET_CODE_SOP_PP == ordSetCode )
        {
            ucpd_Instance.RxOrderedSet = UCPD_ORDSET_SOP_PP;
        }
        else if( UCPD_RX_ORDSET_CODE_CABLE_RESET == ordSetCode )
        {
            ucpd_Instance.RxOrderedSet = UCPD_ORDSET_CABLE_RESET;
        }
        else
        {
            /* SOP, no action required */
            ucpd_Instance.RxOrderedSet = UCPD_ORDSET_SOP;
        }
    }
    else
    {
        /* No ordered set detected, no action required */
    }

    if( ( 0u                 != ( srValue & UCPD_SR_RXNE )    ) &&
        ( UCPD_XFER_MODE_ISR == ucpd_Instance.Config.XferMode )    )
    {
        const uint32_t rxData = Ucpd_Get_RegVal( UCPD_REG_RXDR, UCPD_RXDR_RXDATA );

        if( ( UCPD_NULL_PTR              != ucpd_Instance.RxBuffer ) &&
            ( ucpd_Instance.RxBufferSize >  ucpd_Instance.RxIdx    )    )
        {
            ucpd_Instance.RxBuffer[ ucpd_Instance.RxIdx ] = (ucpd_Data_t)rxData;
        }
        else
        {
            /* The buffer is full, the byte is lost (reported at the end of the message) */
        }

        ucpd_Instance.RxIdx++;
    }
    else
    {
        /* No received byte to read, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_RXMSGEND ) )
    {
        const uint32_t payloadSize = Ucpd_Get_RegVal( UCPD_REG_RX_PAYSZ, UCPD_RX_PAYSZ_RXPAYSZ );
        ucpd_CrcStatus_t crcStatus = UCPD_CRC_STATUS_OK;
        ucpd_DataCnt_t   length    = (ucpd_DataCnt_t)payloadSize;

        if( 0u != ( srValue & UCPD_SR_RXERR ) )
        {
            crcStatus = UCPD_CRC_STATUS_ERROR;
        }
        else
        {
            /* The CRC is correct, no action required */
        }

        if( ucpd_Instance.RxBufferSize < length )
        {
            length = ucpd_Instance.RxBufferSize;

            if( UCPD_NULL_PTR != ucpd_Instance.Config.ErrorCallback )
            {
                ucpd_Instance.Config.ErrorCallback( UCPD_ERROR_RX_BUFFER );
            }
            else
            {
                /* No callback registered, no action required */
            }
        }
        else
        {
            /* The message fits the buffer, no action required */
        }

        ucpd_Instance.RxInProgress = UCPD_FUNCTION_INACTIVE;

        if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.RxActive        ) &&
            ( UCPD_XFER_MODE_DMA   == ucpd_Instance.Config.XferMode )    )
        {
            (void)Cache_Set_InvalidateRange( CACHE_DATA, (uint32_t)ucpd_Instance.RxBuffer, ucpd_Instance.RxBufferSize );
        }
        else
        {
            /* The interrupt mode has the data in the buffer already, no action required */
        }

        if( ( UCPD_NULL_PTR        != ucpd_Instance.Config.PdRxCallback ) &&
            ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.RxActive            )    )
        {
            ucpd_RxMessage.OrderedSet = ucpd_Instance.RxOrderedSet;
            ucpd_RxMessage.Data       = ucpd_Instance.RxBuffer;
            ucpd_RxMessage.Length     = length;

            ucpd_Instance.Config.PdRxCallback( &ucpd_RxMessage, crcStatus );
        }
        else
        {
            /* No callback registered or the receiver is not armed, no action required */
        }

        ucpd_Instance.RxIdx = 0u;

        if( ( UCPD_FUNCTION_ACTIVE == ucpd_Instance.RxActive        ) &&
            ( UCPD_XFER_MODE_DMA   == ucpd_Instance.Config.XferMode )    )
        {
            const ucpd_RequestState_t armState = UcpdPriv_Dma_RxArm();

            if( UCPD_REQUEST_OK != armState )
            {
                ucpd_Instance.RxActive = UCPD_FUNCTION_INACTIVE;
            }
            else
            {
                /* The channel is armed for the next message, no action required */
            }
        }
        else
        {
            /* The interrupt mode needs no re-arming, no action required */
        }
    }
    else
    {
        /* No message end, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_RXHRSTDET ) )
    {
        ucpd_Instance.RxInProgress = UCPD_FUNCTION_INACTIVE;

        if( UCPD_NULL_PTR != ucpd_Instance.Config.HardResetCallback )
        {
            ucpd_Instance.Config.HardResetCallback();
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* No hard reset received, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_RXOVR ) )
    {
        if( UCPD_NULL_PTR != ucpd_Instance.Config.ErrorCallback )
        {
            ucpd_Instance.Config.ErrorCallback( UCPD_ERROR_RX_OVERRUN );
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* No overrun, no action required */
    }
}


/**
 * \brief Handles the transmitter events: the data request (interrupt mode), the underrun, the end of a
 *        message and of a hard reset.
 *
 * \param srValue [in] : Value of UCPD_SR read at the start of the interrupt.
 */
static void UcpdPriv_Handle_Tx( uint32_t srValue )
{
    if( ( 0u                 != ( srValue & UCPD_SR_TXIS )    ) &&
        ( UCPD_XFER_MODE_ISR == ucpd_Instance.Config.XferMode )    )
    {
        if( ( UCPD_NULL_PTR          != ucpd_Instance.TxData ) &&
            ( ucpd_Instance.TxLength >  ucpd_Instance.TxIdx  )    )
        {
            Ucpd_Set_RegWrite( UCPD_REG_TXDR, ucpd_Instance.TxData[ ucpd_Instance.TxIdx ] );
            ucpd_Instance.TxIdx++;
        }
        else
        {
            /* Every byte is written, no action required */
        }
    }
    else
    {
        /* No data request, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_TXUND ) )
    {
        if( UCPD_NULL_PTR != ucpd_Instance.Config.ErrorCallback )
        {
            ucpd_Instance.Config.ErrorCallback( UCPD_ERROR_TX_UNDERRUN );
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* No underrun, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_TXMSGABT ) )
    {
        UcpdPriv_Handle_Tx_End( UCPD_TX_RESULT_ABORTED );
    }
    else
    {
        /* No aborted message, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_TXMSGSENT ) )
    {
        UcpdPriv_Handle_Tx_End( UCPD_TX_RESULT_SENT );
    }
    else
    {
        /* No sent message, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_TXMSGDISC ) )
    {
        UcpdPriv_Handle_Tx_End( UCPD_TX_RESULT_DISCARDED );
    }
    else
    {
        /* No discarded message, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_HRSTSENT ) )
    {
        UcpdPriv_Handle_Tx_End( UCPD_TX_RESULT_HARD_RESET_SENT );
    }
    else
    {
        /* No sent hard reset, no action required */
    }

    if( 0u != ( srValue & UCPD_SR_HRSTDISC ) )
    {
        UcpdPriv_Handle_Tx_End( UCPD_TX_RESULT_HARD_RESET_DISCARDED );
    }
    else
    {
        /* No discarded hard reset, no action required */
    }
}


/**
 * \brief Ends a transmission: stops the data transfer, releases the transmitter (a message aborted by
 *        a hard reset keeps it busy until the hard reset ends) and reports the result.
 *
 * \param result [in] : Result of the transmission.
 */
static void UcpdPriv_Handle_Tx_End( ucpd_TxResult_t result )
{
    if( UCPD_TX_RESULT_ABORTED != result )
    {
        ucpd_Instance.TxState     = UCPD_TX_STATE_IDLE;
        ucpd_Instance.TxHardReset = UCPD_FUNCTION_INACTIVE;
    }
    else
    {
        /* The hard reset follows the aborted message, no action required */
    }

    if( UCPD_XFER_MODE_ISR == ucpd_Instance.Config.XferMode )
    {
        Ucpd_Reset_RegBit( UCPD_REG_IMR, UCPD_IMR_TXISIE );
    }
    else
    {
        (void)UcpdPriv_Dma_Stop( ucpd_Instance.Config.DmaTxChannelId );
    }

    if( UCPD_NULL_PTR != ucpd_Instance.Config.PdTxCallback )
    {
        ucpd_Instance.Config.PdTxCallback( result );
    }
    else
    {
        /* No callback registered, no action required */
    }
}


/**
 * \brief Gpdma error handler of the transfer channels, forwarded as \ref UCPD_ERROR_DMA.
 *
 * \param errorMask [in] : Gpdma error bit mask (not forwarded as is, only the module's own
 *                         UCPD_ERROR_DMA bit is reported).
 */
static void Ucpd_Dma_Error( gpdma_ErrorMaskId_t errorMask )
{
    (void)errorMask;

    if( UCPD_NULL_PTR != ucpd_Instance.Config.ErrorCallback )
    {
        ucpd_Instance.Config.ErrorCallback( UCPD_ERROR_DMA );
    }
    else
    {
        /* No callback registered, no action required */
    }
}


/**
 * \brief UCPD interrupt handler: reads the status, clears the flags and handles the Type-C, receiver,
 *        transmitter and FRS events.
 */
static void Ucpd_Isr( void )
{
    const uint32_t srValue = Ucpd_Get_RegVal( UCPD_REG_SR, UINT32_MAX );

    Ucpd_Set_RegWrite( UCPD_REG_ICR, ( srValue & UCPD_ICR_ALL ) );

    if( 0u != ( srValue & ( UCPD_SR_TYPECEVT1 | UCPD_SR_TYPECEVT2 ) ) )
    {
        UcpdPriv_Handle_TypeC( srValue );
    }
    else
    {
        /* No Type-C event, no action required */
    }

    UcpdPriv_Handle_Rx( srValue );
    UcpdPriv_Handle_Tx( srValue );

    if( 0u != ( srValue & UCPD_SR_FRSEVT ) )
    {
        if( UCPD_NULL_PTR != ucpd_Instance.Config.FrsCallback )
        {
            ucpd_Instance.Config.FrsCallback();
        }
        else
        {
            /* No callback registered, no action required */
        }
    }
    else
    {
        /* No FRS event, no action required */
    }

    __DSB();
}

#endif /* UCPD1 */
