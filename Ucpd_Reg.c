/**
 * \author Mr.Nobody
 * \file Ucpd_Reg.c
 * \ingroup Ucpd
 * \brief Ucpd module Reg component functionality.
 *
 * Register access of the module: generic accessors (bounds checked register ID) and the
 * enable protocol of the peripheral. The registers are written only here, the masks come
 * from the CMSIS device header.
 *
 * Properties of the registers, which the module respects (RM0481 / RM0517, UCPD chapter):
 * - UCPD_CFG1 (except UCPDEN) and UCPD_CFG2 are writable only while UCPDEN = 0, the other
 *   registers only while UCPDEN = 1. Clearing UCPDEN resets all control bits to their reset values.
 * - UCPD_ICR is write only (setting a bit clears the matching UCPD_SR flag), UCPD_SR is read only.
 * - A read of UCPD_RXDR removes the received byte (clears RXNE), so UCPD_RXDR is never read
 *   by a read-modify-write.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Ucpd_Reg.h"                       /* Self include                   */
#include "Ucpd_Types.h"                     /* Module types definitions       */
#include "Stm32.h"                          /* UCPD registers definition      */
/* ============================== TYPEDEFS ================================== */

#if defined(UCPD1)

/** \brief Structure type used to store physical address of UCPD registers.
 * This array is used to reduce size of configuration array. With this style
 * the registers are referenced through enumeration.
 *
 */
typedef struct
{
    ucpd_RegId_t        RegId;   /**< Peripheral register ID      */
    volatile uint32_t * RegAddr; /**< Peripheral register address */
}   ucpd_RegList_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static ucpd_FunctionState_t Ucpd_Reg_Get_BitState   ( ucpd_RegId_t regId, uint32_t bitMask );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Count of read-back iterations of a written register value */
#define UCPD_REG_READBACK_TIMEOUT_RAW   ( 0x1000u )

/** \brief Register value without any bit set (masked register value of an inactive bit field) */
#define UCPD_REG_BITS_CLEAR             ( 0u )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief UCPD registers configuration structure
 *
 * This structure is used to store addresses of UCPD registers.
 * It is used to reduce code size while referring to UCPD registers.
 */
static const ucpd_RegList_t             ucpd_RegList[] =
{
    { .RegId = UCPD_REG_CFG1      , .RegAddr = &(UCPD1->CFG1     ) }, /**< UCPD configuration register 1     */
    { .RegId = UCPD_REG_CFG2      , .RegAddr = &(UCPD1->CFG2     ) }, /**< UCPD configuration register 2     */
    { .RegId = UCPD_REG_CR        , .RegAddr = &(UCPD1->CR       ) }, /**< UCPD control register             */
    { .RegId = UCPD_REG_IMR       , .RegAddr = &(UCPD1->IMR      ) }, /**< UCPD interrupt mask register      */
    { .RegId = UCPD_REG_SR        , .RegAddr = &(UCPD1->SR       ) }, /**< UCPD status register              */
    { .RegId = UCPD_REG_ICR       , .RegAddr = &(UCPD1->ICR      ) }, /**< UCPD interrupt flag clear register */
    { .RegId = UCPD_REG_TX_ORDSET , .RegAddr = &(UCPD1->TX_ORDSET) }, /**< UCPD Tx ordered set register      */
    { .RegId = UCPD_REG_TX_PAYSZ  , .RegAddr = &(UCPD1->TX_PAYSZ ) }, /**< UCPD Tx payload size register     */
    { .RegId = UCPD_REG_TXDR      , .RegAddr = &(UCPD1->TXDR     ) }, /**< UCPD Tx data register             */
    { .RegId = UCPD_REG_RX_ORDSET , .RegAddr = &(UCPD1->RX_ORDSET) }, /**< UCPD Rx ordered set register      */
    { .RegId = UCPD_REG_RX_PAYSZ  , .RegAddr = &(UCPD1->RX_PAYSZ ) }, /**< UCPD Rx payload size register     */
    { .RegId = UCPD_REG_RXDR      , .RegAddr = &(UCPD1->RXDR     ) }, /**< UCPD Rx data register             */
};

_Static_assert( (sizeof(ucpd_RegList) / sizeof(ucpd_RegList_t)) == UCPD_REG_CNT,
                "Ucpd_Reg: ucpd_RegList has incorrect size." );

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Sets the register bit with given mask.
 *
 * \param regId   [in]: UCPD register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Ucpd_Set_RegBit( ucpd_RegId_t regId, uint32_t bitMask )
{
    if( UCPD_REG_CNT > regId )
    {
        *ucpd_RegList[regId].RegAddr |= bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Resets the register bit with given mask.
 *
 * \param regId   [in]: UCPD register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Ucpd_Reset_RegBit( ucpd_RegId_t regId, uint32_t bitMask )
{
    if( UCPD_REG_CNT > regId )
    {
        *ucpd_RegList[regId].RegAddr &= ~bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register bit value with given mask.
 *
 * \param regId   [in]: UCPD register ID
 * \param bitMask [in]: Mask to apply to the register
 * \return Register bit value with applied mask, no bit set for invalid register ID
 */
uint32_t Ucpd_Get_RegBit( ucpd_RegId_t regId, uint32_t bitMask )
{
    uint32_t retValue = UCPD_REG_BITS_CLEAR;

    if( UCPD_REG_CNT > regId )
    {
        retValue = ( *ucpd_RegList[regId].RegAddr & bitMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = UCPD_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with given mask and value.
 *
 * \param regId    [in]: UCPD register ID
 * \param regMask  [in]: Mask to apply to the register
 * \param regValue [in]: Value to set in the register
 */
void Ucpd_Set_RegVal( ucpd_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    if( UCPD_REG_CNT > regId )
    {
        /* Set the register value with mask */
        *ucpd_RegList[regId].RegAddr = ( ( *ucpd_RegList[regId].RegAddr & ~regMask ) |
                                         ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with given mask.
 *
 * \param regId   [in]: UCPD register ID.
 * \param regMask [in]: Mask to apply to the register
 * \return Register value with applied mask, no bit set for invalid register ID
 */
uint32_t Ucpd_Get_RegVal( ucpd_RegId_t regId, uint32_t regMask )
{
    uint32_t retValue = UCPD_REG_BITS_CLEAR;

    if( UCPD_REG_CNT > regId )
    {
        /* Get the register value with mask */
        retValue = ( *ucpd_RegList[regId].RegAddr & regMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = UCPD_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Writes the whole register without reading it first (the registers that are write only or
 *        that change on a read: UCPD_ICR, UCPD_TXDR).
 *
 * \param regId    [in]: UCPD register ID
 * \param regValue [in]: Value to write
 */
void Ucpd_Set_RegWrite( ucpd_RegId_t regId, uint32_t regValue )
{
    if( UCPD_REG_CNT > regId )
    {
        *ucpd_RegList[regId].RegAddr = regValue;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Returns the address of the UCPD Tx data register, used as the Gpdma destination
 *        address of the transmit transfer.
 *
 * \return Address of UCPD_TXDR.
 */
uint32_t Ucpd_Reg_Get_TxDataRegAddr( void )
{
    return ( (uint32_t)&(UCPD1->TXDR) );
}


/**
 * \brief Returns the address of the UCPD Rx data register, used as the Gpdma source
 *        address of the receive transfer.
 *
 * \return Address of UCPD_RXDR.
 */
uint32_t Ucpd_Reg_Get_RxDataRegAddr( void )
{
    return ( (uint32_t)&(UCPD1->RXDR) );
}


/**
 * \brief Sets UCPD_CFG1.UCPDEN and verifies it by read-back.
 *
 * \return Returns \ref UCPD_REQUEST_OK if the bit read back within the timeout. Otherwise
 *         returns \ref UCPD_REQUEST_ERROR.
 */
ucpd_RequestState_t Ucpd_Reg_Set_Enable( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

    Ucpd_Set_RegBit( UCPD_REG_CFG1, UCPD_CFG1_UCPDEN );

    for( uint32_t iterationCnt = 0u; UCPD_REG_READBACK_TIMEOUT_RAW > iterationCnt; iterationCnt++ )
    {
        const ucpd_FunctionState_t enableState = Ucpd_Reg_Get_EnableState();

        if( UCPD_FUNCTION_ACTIVE == enableState )
        {
            retState = UCPD_REQUEST_OK;
            break;
        }
        else
        {
            /* Not confirmed yet */
            retState = UCPD_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Resets UCPD_CFG1.UCPDEN and verifies it by read-back.
 *
 * \return Returns \ref UCPD_REQUEST_OK if the bit read back within the timeout. Otherwise
 *         returns \ref UCPD_REQUEST_ERROR.
 */
ucpd_RequestState_t Ucpd_Reg_Set_Disable( void )
{
    ucpd_RequestState_t retState = UCPD_REQUEST_ERROR;

    Ucpd_Reset_RegBit( UCPD_REG_CFG1, UCPD_CFG1_UCPDEN );

    for( uint32_t iterationCnt = 0u; UCPD_REG_READBACK_TIMEOUT_RAW > iterationCnt; iterationCnt++ )
    {
        const ucpd_FunctionState_t enableState = Ucpd_Reg_Get_EnableState();

        if( UCPD_FUNCTION_INACTIVE == enableState )
        {
            retState = UCPD_REQUEST_OK;
            break;
        }
        else
        {
            /* Not confirmed yet */
            retState = UCPD_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Returns the UCPD_CFG1.UCPDEN bit.
 *
 * \return \ref UCPD_FUNCTION_ACTIVE if the peripheral is enabled, otherwise
 *         \ref UCPD_FUNCTION_INACTIVE.
 */
ucpd_FunctionState_t Ucpd_Reg_Get_EnableState( void )
{
    return ( Ucpd_Reg_Get_BitState( UCPD_REG_CFG1, UCPD_CFG1_UCPDEN ) );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Returns the state of a register bit field as module enumeration.
 *
 * \param regId   [in]: UCPD register ID
 * \param bitMask [in]: Mask of the checked bits
 *
 * \return \ref UCPD_FUNCTION_ACTIVE if any bit of the mask is set, otherwise
 *         \ref UCPD_FUNCTION_INACTIVE (also for an invalid register ID).
 */
static ucpd_FunctionState_t Ucpd_Reg_Get_BitState( ucpd_RegId_t regId, uint32_t bitMask )
{
    ucpd_FunctionState_t retState = UCPD_FUNCTION_INACTIVE;
    const uint32_t        bitValue = Ucpd_Get_RegBit( regId, bitMask );

    if( UCPD_REG_BITS_CLEAR != bitValue )
    {
        retState = UCPD_FUNCTION_ACTIVE;
    }
    else
    {
        retState = UCPD_FUNCTION_INACTIVE;
    }

    return ( retState );
}

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */

#endif /* UCPD1 */
