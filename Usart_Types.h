/**
 * \defgroup Usart Usart
 * \brief Usart module
 */

/**
 * \author Mr.Nobody
 * \file Usart_Types.h
 * \ingroup Usart
 * \brief Universal Synchronous-Asynchronous Receiver Transmitter (USART)
 *        module types definitions
 *
 * This file contains the types definitions used across the module and are 
 * available for other modules through Port file.
 *
 */

#ifndef USART_USART_TYPES_H
#define USART_USART_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Types.h"                     /* GPIO types definitions         */
#include "Dma_Types.h"                      /* DMA types definitions          */
#include "Stm32_usart.h"                    /* USART RAL functionality        */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define USART_NULL_PTR                        ( ( void* ) 0u )

/** Maximum count of bits used for RX timeout feature */
#define USART_RX_TIMEOUT_MAX                  ( 0x00FFFFFF )

/** Minimum count of bits used for RX timeout feature */
#define USART_RX_TIMEOUT_MIN                  ( 0x00 )

/** Peripheral identification bit offset in encoded value */
#define USART_BIT_MASK_PERIPH_BIT_OFFSET      ( 15u )

/** Port identification bit offset in encoded value */
#define USART_BIT_MASK_PORT_BIT_OFFSET        ( 10u )

/** Pin identification bit offset in encoded value */
#define USART_BIT_MASK_PIN_BIT_OFFSET         ( 5u )

/** Alternative function identification bit offset in encoded value */
#define USART_BIT_MASK_AF_BIT_OFFSET          ( 0u )

/** USART / UART bus identification bit offset in encoded DMA channel value */
#define USART_DMA_BIT_MASK_PERIPH_BIT_OFFSET  ( 15u )

/** DMA peripheral identification bit offset in encoded DMA channel value */
#define USART_DMA_BIT_MASK_DMA_BIT_OFFSET     ( 10u )

/** DMA channel identification bit offset in encoded DMA channel value */
#define USART_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ( 5u )

/** Request selection (DMA_CSELR value, 0 with DMAMUX1) bit offset in encoded DMA channel value */
#define USART_DMA_BIT_MASK_CSELR_BIT_OFFSET   ( 0u )

/* ========================== EXPORTED MACROS =============================== */

/** Encode channel pin configuration into single 16bit bit-mask */
#define USART_PIN_BIT_MASK_ENCODE(PERIPH_ID,PORT_ID,PIN_ID,AF_ID)   ( ( (uint32_t)(PERIPH_ID)  << USART_BIT_MASK_PERIPH_BIT_OFFSET  ) | \
                                                                      ( (uint32_t)(PORT_ID)    << USART_BIT_MASK_PORT_BIT_OFFSET    ) | \
                                                                      ( (uint32_t)(PIN_ID)     << USART_BIT_MASK_PIN_BIT_OFFSET     ) | \
                                                                      ( (uint32_t)(AF_ID)      << USART_BIT_MASK_AF_BIT_OFFSET      )   )

/** Extract Peripheral ID from encoded value */
#define USART_BIT_MASK_DECODE_PERIPH(CODED_VAL)  \
    ( ( (uint32_t)(CODED_VAL) >> USART_BIT_MASK_PERIPH_BIT_OFFSET ) & 0x1Fu )

/** Extract port ID from encoded value */
#define USART_BIT_MASK_DECODE_PORT(CODED_VAL)  \
    ( ( (uint32_t)(CODED_VAL) >> USART_BIT_MASK_PORT_BIT_OFFSET ) & 0x1Fu )

/** Extract pin ID from encoded value */
#define USART_BIT_MASK_DECODE_PIN(CODED_VAL)  \
    ( ( (uint32_t)(CODED_VAL) >> USART_BIT_MASK_PIN_BIT_OFFSET ) & 0x1Fu )

/** Extract alternative function ID from encoded value */
#define USART_BIT_MASK_DECODE_AF(CODED_VAL)  \
    ( ( (uint32_t)(CODED_VAL) >> USART_BIT_MASK_AF_BIT_OFFSET ) & 0x1Fu )

/**
 * \brief Encodes DMA channel (USART / UART bus, DMA peripheral, channel, request selection) into single
 *        value of \ref usart_DmaCode_t
 *
 * The macro defines the values of the DMA channel lists \ref usart_TxDma_t and \ref usart_RxDma_t, e.g. the
 * USART1 transmit request on DMA1 channel 4 (request selection 2) is \ref USART_TX_DMA_BUS1_DMA1_CHANNEL4:
 * USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 2u )
 */
#define USART_DMA_ENCODE( BUS_ID, DMA_ID, CHANNEL_ID, CSELR )   ( (usart_DmaCode_t)( ( (uint32_t)(BUS_ID)  << USART_DMA_BIT_MASK_PERIPH_BIT_OFFSET  ) | \
                                                                                     ( (uint32_t)(DMA_ID)     << USART_DMA_BIT_MASK_DMA_BIT_OFFSET     ) | \
                                                                                     ( (uint32_t)(CHANNEL_ID) << USART_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ) | \
                                                                                     ( (uint32_t)(CSELR)      << USART_DMA_BIT_MASK_CSELR_BIT_OFFSET   )   ) )

/** DMA channel is not configured by the module (value of the *_DMA_UNUSED items of the DMA channel lists) */
#define USART_DMA_CODE_UNUSED                 USART_DMA_ENCODE( USART_BUS_CNT, USART_DMA_PERIPH_CNT, USART_DMA_CHANNEL_CNT, 0u )

/** Extract USART / UART bus ID from encoded DMA channel value */
#define USART_DMA_BIT_MASK_DECODE_PERIPH( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> USART_DMA_BIT_MASK_PERIPH_BIT_OFFSET ) & 0x1Fu )

/** Extract DMA peripheral ID from encoded DMA channel value */
#define USART_DMA_BIT_MASK_DECODE_DMA( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> USART_DMA_BIT_MASK_DMA_BIT_OFFSET ) & 0x1Fu )

/** Extract DMA channel ID from encoded DMA channel value */
#define USART_DMA_BIT_MASK_DECODE_CHANNEL( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> USART_DMA_BIT_MASK_CHANNEL_BIT_OFFSET ) & 0x1Fu )

/** Extract request selection (DMA_CSELR value, 0 with DMAMUX1) from encoded DMA channel value */
#define USART_DMA_BIT_MASK_DECODE_CSELR( CODED_VAL )  \
    ( ( (uint32_t)(CODED_VAL) >> USART_DMA_BIT_MASK_CSELR_BIT_OFFSET ) & 0x1Fu )

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t usart_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t usart_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t usart_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    usart_MajorVersion_t Major; /**< Major version */
    usart_MinorVersion_t Minor; /**< Minor version */
    usart_PatchVersion_t Patch; /**< Patch version */
}   usart_ModuleVersion_t;


/** Function status enumeration */
typedef enum
{
    USART_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    USART_FUNCTION_ACTIVE         /**< Function status is active   */
}   usart_FunctionState_t;


/** Flag states enumeration */
typedef enum
{
    USART_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    USART_FLAG_ACTIVE         /**< Active flag state   */
}   usart_FlagState_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    USART_REQUEST_ERROR = 0u, /**< Processing request failed  */
    USART_REQUEST_OK          /**< Processing request succeed */
}   usart_RequestState_t;


/** USART/UART baud-rate value representation */
typedef uint32_t usart_Baudrate_t;

/** Frequency values type represented in Hz */
typedef uint32_t usart_FreqHz_t;

/** Receiver timeout value in terms of number of bits during which there is
 * no activity on the RX line. */
typedef uint32_t usart_RxTimeout_t;

/** Transmit register address */
typedef uint32_t usart_TxRegAddr_t;

/** Receive register address */
typedef uint32_t usart_RxRegAddr_t;

/** Type representing transmit data */
typedef uint8_t usart_TxData_t;

/** Type representing receive data */
typedef uint8_t usart_RxData_t;

/** Driver Enable (DE) pin assertion time representation */
typedef uint8_t usart_AssertTime_us_t;

/** Driver Enable (DE) pin de-assertion time representation */
typedef uint8_t usart_DeassertTime_us_t;

/** Type representing count of transmitted data */
typedef uint16_t usart_TxDataCnt_t;

/** Type representing count of received data */
typedef uint16_t usart_RxDataCnt_t;

/** Type representing address of memory where received data shall be stored */
typedef uint32_t usart_RxDataAddr_t;

/** Type representing address of memory from which data shall be transmitted */
typedef uint32_t usart_TxDataAddr_t;

/** \brief Interrupt priority type definition */
typedef uint32_t usart_IrqPrio_t;


/** \brief USART clock prescaler enumeration. */
typedef enum
{
    USART_PRESCALER_1 = 0u, /**< USART clock not divided    */
    USART_PRESCALER_2,      /**< USART clock divided by 2   */
    USART_PRESCALER_4,      /**< USART clock divided by 4   */
    USART_PRESCALER_6,      /**< USART clock divided by 6   */
    USART_PRESCALER_8,      /**< USART clock divided by 8   */
    USART_PRESCALER_10,     /**< USART clock divided by 10  */
    USART_PRESCALER_12,     /**< USART clock divided by 12  */
    USART_PRESCALER_16,     /**< USART clock divided by 16  */
    USART_PRESCALER_32,     /**< USART clock divided by 32  */
    USART_PRESCALER_64,     /**< USART clock divided by 64  */
    USART_PRESCALER_128,    /**< USART clock divided by 128 */
    USART_PRESCALER_256,    /**< USART clock divided by 256 */
    USART_PRESCALER_CNT     /**< Count of options           */
}   usart_Prescaler_t;


/**
 * \brief USART/UART bus identification
 *
 * \note  LPUART1 (\ref USART_BUS_LPUART1) is handled by the same interface with these
 *        limitations: over-sampling by 16 only (\ref USART_OVERSAMPLING_16), 1 or 2 stop bits,
 *        no receiver timeout (RxTimeoutValue shall be 0, \ref USART_RX_END_TIMEOUT is refused),
 *        Driver Enable assertion / de-assertion times expressed in LPUART kernel clock cycles.
 */
typedef enum
{
#ifdef USART1
    USART_BUS_1 = 0u,  /**< USART bus 1 ID         */
#endif
#ifdef USART2
    USART_BUS_2,       /**< USART bus 2 ID         */
#endif
#ifdef USART3
    USART_BUS_3,       /**< USART bus 3 ID         */
#endif
#ifdef UART4
    USART_BUS_4,       /**< USART bus 4 ID (UART4) */
#endif
#ifdef UART5
    USART_BUS_5,       /**< USART bus 5 ID (UART5) */
#endif
#ifdef LPUART1
    USART_BUS_LPUART1, /**< Low-power UART 1 ID    */
#endif
    USART_BUS_CNT
}   usart_PeriphId_t;


/** \brief List of RX pins available for USART/UART peripherals */
typedef enum
{
    USART_RX_PIN_BUS1_PA10     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_A   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_7   ), /**< USART1 RX pin connected to PA10  */
    USART_RX_PIN_BUS1_PB7      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_B   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_7   ), /**< USART1 RX pin connected to PB7   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    USART_RX_PIN_BUS1_PG10     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_G   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_7   ), /**< USART1 RX pin connected to PG10  */
#endif

    USART_RX_PIN_BUS2_PA3      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_A   , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_7   ), /**< USART2 RX pin connected to PA3   */
#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_RX_PIN_BUS2_PA15     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_A   , GPIO_PIN_ID_15 , GPIO_ALT_FUNC_3   ), /**< USART2 RX pin connected to PA15  */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L485xx)
    USART_RX_PIN_BUS2_PD6      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_D   , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_7   ), /**< USART2 RX pin connected to PD6   */
#endif

#if defined(USART3)
    USART_RX_PIN_BUS3_PB11     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_B   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_7   ), /**< USART3 RX pin connected to PB11  */
    USART_RX_PIN_BUS3_PC5      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_C   , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_7   ), /**< USART3 RX pin connected to PC5   */
    USART_RX_PIN_BUS3_PC11     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_C   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_7   ), /**< USART3 RX pin connected to PC11  */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L485xx)
    USART_RX_PIN_BUS3_PD9      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_D   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_7   ), /**< USART3 RX pin connected to PD9   */
#endif
#endif /* USART3 */

#if defined(UART4)
    USART_RX_PIN_BUS4_PA1      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4      , GPIO_PORT_A   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_8   ), /**< UART4 RX pin connected to PA1   */
    USART_RX_PIN_BUS4_PC11     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4      , GPIO_PORT_C   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_8   ), /**< UART4 RX pin connected to PC11  */
#endif /* UART4 */

#if defined(UART5)
    USART_RX_PIN_BUS5_PD2      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_5      , GPIO_PORT_D   , GPIO_PIN_ID_2  , GPIO_ALT_FUNC_8   ), /**< UART5 RX pin connected to PD2   */
#endif /* UART5 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_RX_PIN_LPBUS1_PA3    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_A   , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_8   ), /**< LPUART1 RX pin connected to PA3   */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    USART_RX_PIN_LPBUS1_PB10   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_B   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_8   ), /**< LPUART1 RX pin connected to PB10  */
    USART_RX_PIN_LPBUS1_PC0    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_C   , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_8   ), /**< LPUART1 RX pin connected to PC0   */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    USART_RX_PIN_LPBUS1_PG8    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_G   , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_8   ), /**< LPUART1 RX pin connected to PG8   */
#endif

    USART_RX_PIN_UNUSED        = USART_PIN_BIT_MASK_ENCODE( USART_BUS_CNT  , GPIO_PORT_CNT , GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT ), /**< Identification of unused pin  */
}   usart_RxPin_t;


/** \brief List of TX pins available for USART/UART peripherals */
typedef enum
{
    USART_TX_PIN_BUS1_PA9      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_A   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_7   ), /**< USART1 TX pin connected to PA9   */
    USART_TX_PIN_BUS1_PB6      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_B   , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_7   ), /**< USART1 TX pin connected to PB6   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    USART_TX_PIN_BUS1_PG9      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_G   , GPIO_PIN_ID_9  , GPIO_ALT_FUNC_7   ), /**< USART1 TX pin connected to PG9   */
#endif

    USART_TX_PIN_BUS2_PA2      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_A   , GPIO_PIN_ID_2  , GPIO_ALT_FUNC_7   ), /**< USART2 TX pin connected to PA2   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L485xx)
    USART_TX_PIN_BUS2_PD5      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_D   , GPIO_PIN_ID_5  , GPIO_ALT_FUNC_7   ), /**< USART2 TX pin connected to PD5   */
#endif

#if defined(USART3)
    USART_TX_PIN_BUS3_PB10     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_B   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_7   ), /**< USART3 TX pin connected to PB10  */
    USART_TX_PIN_BUS3_PC4      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_C   , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_7   ), /**< USART3 TX pin connected to PC4   */
    USART_TX_PIN_BUS3_PC10     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_C   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_7   ), /**< USART3 TX pin connected to PC10  */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L485xx)
    USART_TX_PIN_BUS3_PD8      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_D   , GPIO_PIN_ID_8  , GPIO_ALT_FUNC_7   ), /**< USART3 TX pin connected to PD8   */
#endif
#endif /* USART3 */

#if defined(UART4)
    USART_TX_PIN_BUS4_PA0      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4      , GPIO_PORT_A   , GPIO_PIN_ID_0  , GPIO_ALT_FUNC_8   ), /**< UART4 TX pin connected to PA0   */
    USART_TX_PIN_BUS4_PC10     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4      , GPIO_PORT_C   , GPIO_PIN_ID_10 , GPIO_ALT_FUNC_8   ), /**< UART4 TX pin connected to PC10  */
#endif /* UART4 */

#if defined(UART5)
    USART_TX_PIN_BUS5_PC12     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_5      , GPIO_PORT_C   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_8   ), /**< UART5 TX pin connected to PC12  */
#endif /* UART5 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_TX_PIN_LPBUS1_PA2    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_A   , GPIO_PIN_ID_2  , GPIO_ALT_FUNC_8   ), /**< LPUART1 TX pin connected to PA2   */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    USART_TX_PIN_LPBUS1_PB11   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_B   , GPIO_PIN_ID_11 , GPIO_ALT_FUNC_8   ), /**< LPUART1 TX pin connected to PB11  */
    USART_TX_PIN_LPBUS1_PC1    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_C   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_8   ), /**< LPUART1 TX pin connected to PC1   */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    USART_TX_PIN_LPBUS1_PG7    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_G   , GPIO_PIN_ID_7  , GPIO_ALT_FUNC_8   ), /**< LPUART1 TX pin connected to PG7   */
#endif

    USART_TX_PIN_UNUSED        = USART_PIN_BIT_MASK_ENCODE( USART_BUS_CNT  , GPIO_PORT_CNT , GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT ), /**< Identification of unused pin  */
}   usart_TxPin_t;


/**
 * \brief List of Driver Enable (DE) pins available for USART/UART peripherals
 *
 * The pads and alternate functions are the same as of the RTS pins of the hardware flow control
 * (\ref usart_RtsPin_t).
 */
typedef enum
{
    USART_DE_PIN_BUS1_PA12     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_A   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_7   ), /**< USART1 DE pin connected to PA12  */
    USART_DE_PIN_BUS1_PB3      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_B   , GPIO_PIN_ID_3  , GPIO_ALT_FUNC_7   ), /**< USART1 DE pin connected to PB3   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    USART_DE_PIN_BUS1_PG12     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1      , GPIO_PORT_G   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_7   ), /**< USART1 DE pin connected to PG12  */
#endif

    USART_DE_PIN_BUS2_PA1      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_A   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_7   ), /**< USART2 DE pin connected to PA1   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L485xx)
    USART_DE_PIN_BUS2_PD4      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2      , GPIO_PORT_D   , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_7   ), /**< USART2 DE pin connected to PD4   */
#endif

#if defined(USART3)
#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_DE_PIN_BUS3_PA15     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_A   , GPIO_PIN_ID_15 , GPIO_ALT_FUNC_7   ), /**< USART3 DE pin connected to PA15  */
#endif
    USART_DE_PIN_BUS3_PB1      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_B   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_7   ), /**< USART3 DE pin connected to PB1   */
    USART_DE_PIN_BUS3_PB14     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_B   , GPIO_PIN_ID_14 , GPIO_ALT_FUNC_7   ), /**< USART3 DE pin connected to PB14  */
    USART_DE_PIN_BUS3_PD2      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_D   , GPIO_PIN_ID_2  , GPIO_ALT_FUNC_7   ), /**< USART3 DE pin connected to PD2   */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L485xx)
    USART_DE_PIN_BUS3_PD12     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3      , GPIO_PORT_D   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_7   ), /**< USART3 DE pin connected to PD12  */
#endif
#endif /* USART3 */

#if defined(UART4)
    USART_DE_PIN_BUS4_PA15     = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4      , GPIO_PORT_A   , GPIO_PIN_ID_15 , GPIO_ALT_FUNC_8   ), /**< UART4 DE pin connected to PA15  */
#endif /* UART4 */

#if defined(UART5)
    USART_DE_PIN_BUS5_PB4      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_5      , GPIO_PORT_B   , GPIO_PIN_ID_4  , GPIO_ALT_FUNC_8   ), /**< UART5 DE pin connected to PB4   */
#endif /* UART5 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_DE_PIN_LPBUS1_PB1    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_B   , GPIO_PIN_ID_1  , GPIO_ALT_FUNC_8   ), /**< LPUART1 DE pin connected to PB1   */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    USART_DE_PIN_LPBUS1_PB12   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_B   , GPIO_PIN_ID_12 , GPIO_ALT_FUNC_8   ), /**< LPUART1 DE pin connected to PB12  */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    USART_DE_PIN_LPBUS1_PG6    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1, GPIO_PORT_G   , GPIO_PIN_ID_6  , GPIO_ALT_FUNC_8   ), /**< LPUART1 DE pin connected to PG6   */
#endif

    USART_DE_PIN_UNUSED        = USART_PIN_BIT_MASK_ENCODE( USART_BUS_CNT  , GPIO_PORT_CNT , GPIO_PIN_ID_CNT, GPIO_ALT_FUNC_CNT ), /**< Identification of unused pin  */
}   usart_DePin_t;


/** \brief List of Clear To Send (CTS) pins available for USART/UART peripherals (input of the hardware flow control) */
typedef enum
{
    USART_CTS_PIN_BUS1_PA11   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_A   , GPIO_PIN_ID_11  , GPIO_ALT_FUNC_7   ), /**< USART1 CTS pin connected to PA11 */
    USART_CTS_PIN_BUS1_PB4    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_B   , GPIO_PIN_ID_4   , GPIO_ALT_FUNC_7   ), /**< USART1 CTS pin connected to PB4 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    USART_CTS_PIN_BUS1_PG11   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_G   , GPIO_PIN_ID_11  , GPIO_ALT_FUNC_7   ), /**< USART1 CTS pin connected to PG11 */
#endif

    USART_CTS_PIN_BUS2_PA0    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2       , GPIO_PORT_A   , GPIO_PIN_ID_0   , GPIO_ALT_FUNC_7   ), /**< USART2 CTS pin connected to PA0 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L485xx)
    USART_CTS_PIN_BUS2_PD3    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2       , GPIO_PORT_D   , GPIO_PIN_ID_3   , GPIO_ALT_FUNC_7   ), /**< USART2 CTS pin connected to PD3 */
#endif

#if defined(USART3)
    USART_CTS_PIN_BUS3_PA6    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_A   , GPIO_PIN_ID_6   , GPIO_ALT_FUNC_7   ), /**< USART3 CTS pin connected to PA6 */
    USART_CTS_PIN_BUS3_PB13   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_B   , GPIO_PIN_ID_13  , GPIO_ALT_FUNC_7   ), /**< USART3 CTS pin connected to PB13 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L485xx)
    USART_CTS_PIN_BUS3_PD11   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_D   , GPIO_PIN_ID_11  , GPIO_ALT_FUNC_7   ), /**< USART3 CTS pin connected to PD11 */
#endif
#endif /* USART3 */

#if defined(UART4)
    USART_CTS_PIN_BUS4_PB7    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4       , GPIO_PORT_B   , GPIO_PIN_ID_7   , GPIO_ALT_FUNC_8   ), /**< UART4 CTS pin connected to PB7 */
#endif /* UART4 */

#if defined(UART5)
    USART_CTS_PIN_BUS5_PB5    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_5       , GPIO_PORT_B   , GPIO_PIN_ID_5   , GPIO_ALT_FUNC_8   ), /**< UART5 CTS pin connected to PB5 */
#endif /* UART5 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_CTS_PIN_LPBUS1_PA6  = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_A   , GPIO_PIN_ID_6   , GPIO_ALT_FUNC_8   ), /**< LPUART1 CTS pin connected to PA6 */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    USART_CTS_PIN_LPBUS1_PB13 = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_B   , GPIO_PIN_ID_13  , GPIO_ALT_FUNC_8   ), /**< LPUART1 CTS pin connected to PB13 */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    USART_CTS_PIN_LPBUS1_PG5  = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_G   , GPIO_PIN_ID_5   , GPIO_ALT_FUNC_8   ), /**< LPUART1 CTS pin connected to PG5 */
#endif

    USART_CTS_PIN_UNUSED      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_CNT     , GPIO_PORT_CNT , GPIO_PIN_ID_CNT , GPIO_ALT_FUNC_CNT ), /**< Identification of unused pin */
}   usart_CtsPin_t;


/**
 * \brief List of Request To Send (RTS) pins available for USART/UART peripherals (output of the hardware flow control)
 *
 * The pads and alternate functions are the same as of the Driver Enable pins (\ref usart_DePin_t).
 */
typedef enum
{
    USART_RTS_PIN_BUS1_PA12   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_A   , GPIO_PIN_ID_12  , GPIO_ALT_FUNC_7   ), /**< USART1 RTS pin connected to PA12 */
    USART_RTS_PIN_BUS1_PB3    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_B   , GPIO_PIN_ID_3   , GPIO_ALT_FUNC_7   ), /**< USART1 RTS pin connected to PB3 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx)
    USART_RTS_PIN_BUS1_PG12   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_1       , GPIO_PORT_G   , GPIO_PIN_ID_12  , GPIO_ALT_FUNC_7   ), /**< USART1 RTS pin connected to PG12 */
#endif

    USART_RTS_PIN_BUS2_PA1    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2       , GPIO_PORT_A   , GPIO_PIN_ID_1   , GPIO_ALT_FUNC_7   ), /**< USART2 RTS pin connected to PA1 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L485xx)
    USART_RTS_PIN_BUS2_PD4    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_2       , GPIO_PORT_D   , GPIO_PIN_ID_4   , GPIO_ALT_FUNC_7   ), /**< USART2 RTS pin connected to PD4 */
#endif

#if defined(USART3)
#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_RTS_PIN_BUS3_PA15   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_A   , GPIO_PIN_ID_15  , GPIO_ALT_FUNC_7   ), /**< USART3 RTS pin connected to PA15 */
#endif
    USART_RTS_PIN_BUS3_PB1    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_B   , GPIO_PIN_ID_1   , GPIO_ALT_FUNC_7   ), /**< USART3 RTS pin connected to PB1 */
    USART_RTS_PIN_BUS3_PB14   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_B   , GPIO_PIN_ID_14  , GPIO_ALT_FUNC_7   ), /**< USART3 RTS pin connected to PB14 */
    USART_RTS_PIN_BUS3_PD2    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_D   , GPIO_PIN_ID_2   , GPIO_ALT_FUNC_7   ), /**< USART3 RTS pin connected to PD2 */
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L485xx)
    USART_RTS_PIN_BUS3_PD12   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_3       , GPIO_PORT_D   , GPIO_PIN_ID_12  , GPIO_ALT_FUNC_7   ), /**< USART3 RTS pin connected to PD12 */
#endif
#endif /* USART3 */

#if defined(UART4)
    USART_RTS_PIN_BUS4_PA15   = USART_PIN_BIT_MASK_ENCODE( USART_BUS_4       , GPIO_PORT_A   , GPIO_PIN_ID_15  , GPIO_ALT_FUNC_8   ), /**< UART4 RTS pin connected to PA15 */
#endif /* UART4 */

#if defined(UART5)
    USART_RTS_PIN_BUS5_PB4    = USART_PIN_BIT_MASK_ENCODE( USART_BUS_5       , GPIO_PORT_B   , GPIO_PIN_ID_4   , GPIO_ALT_FUNC_8   ), /**< UART5 RTS pin connected to PB4 */
#endif /* UART5 */

#if !defined(STM32L471xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L476xx) && \
    !defined(STM32L485xx) && \
    !defined(STM32L486xx)
    USART_RTS_PIN_LPBUS1_PB1  = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_B   , GPIO_PIN_ID_1   , GPIO_ALT_FUNC_8   ), /**< LPUART1 RTS pin connected to PB1 */
#endif
#if !defined(STM32L432xx) && \
    !defined(STM32L442xx)
    USART_RTS_PIN_LPBUS1_PB12 = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_B   , GPIO_PIN_ID_12  , GPIO_ALT_FUNC_8   ), /**< LPUART1 RTS pin connected to PB12 */
#endif
#if !defined(STM32L412xx) && \
    !defined(STM32L422xx) && \
    !defined(STM32L431xx) && \
    !defined(STM32L432xx) && \
    !defined(STM32L433xx) && \
    !defined(STM32L442xx) && \
    !defined(STM32L443xx) && \
    !defined(STM32L451xx) && \
    !defined(STM32L452xx) && \
    !defined(STM32L462xx) && \
    !defined(STM32L475xx) && \
    !defined(STM32L485xx)
    USART_RTS_PIN_LPBUS1_PG6  = USART_PIN_BIT_MASK_ENCODE( USART_BUS_LPUART1 , GPIO_PORT_G   , GPIO_PIN_ID_6   , GPIO_ALT_FUNC_8   ), /**< LPUART1 RTS pin connected to PG6 */
#endif

    USART_RTS_PIN_UNUSED      = USART_PIN_BIT_MASK_ENCODE( USART_BUS_CNT     , GPIO_PORT_CNT , GPIO_PIN_ID_CNT , GPIO_ALT_FUNC_CNT ), /**< Identification of unused pin */
}   usart_RtsPin_t;


/** \brief USART data word width */
typedef enum
{
    USART_DATA_WIDTH_7 = LL_USART_DATAWIDTH_7B, /**< 7 bits word length : Start bit, 7 data bits, n stop bits */
    USART_DATA_WIDTH_8 = LL_USART_DATAWIDTH_8B, /**< 8 bits word length : Start bit, 8 data bits, n stop bits */
    USART_DATA_WIDTH_9 = LL_USART_DATAWIDTH_9B  /**< 9 bits word length : Start bit, 9 data bits, n stop bits */
}   usart_DataWidth_t;


/** \brief USART stop bits configuration */
typedef enum
{
    USART_STOP_BITS_0_5 = LL_USART_STOPBITS_0_5, /**< 0.5 stop bit  */
    USART_STOP_BITS_1   = LL_USART_STOPBITS_1,   /**< 1 stop bit    */
    USART_STOP_BITS_1_5 = LL_USART_STOPBITS_1_5, /**< 1.5 stop bits */
    USART_STOP_BITS_2   = LL_USART_STOPBITS_2    /**< 2 stop bits   */
}   usart_StopBits_t;


/** \brief USART parity options enumeration */
typedef enum
{
    USART_PARITY_NONE = LL_USART_PARITY_NONE, /**< Parity control disabled                            */
    USART_PARITY_EVEN = LL_USART_PARITY_EVEN, /**< Parity control enabled and Even Parity is selected */
    USART_PARITY_ODD  = LL_USART_PARITY_ODD   /**< Parity control enabled and Odd Parity is selected  */
}   usart_Parity_t;


/** \brief USART transfer mode enumeration */
typedef enum
{
    USART_TRANSFER_MODE_NONE  = LL_USART_DIRECTION_NONE, /**< Transmitter and Receiver are disabled           */
    USART_TRANSFER_MODE_RX    = LL_USART_DIRECTION_RX,   /**< Transmitter is disabled and Receiver is enabled */
    USART_TRANSFER_MODE_TX    = LL_USART_DIRECTION_TX,   /**< Transmitter is enabled and Receiver is disabled */
    USART_TRANSFER_MODE_TX_RX = LL_USART_DIRECTION_TX_RX /**< Transmitter and Receiver are enabled            */
}   usart_TransferMode_t;


/** \brief USART hardware flow control options enumeration */
typedef enum
{
    USART_FLOW_CONTROL_NONE    = LL_USART_HWCONTROL_NONE,   /**< CTS and RTS hardware flow control disabled                                             */
    USART_FLOW_CONTROL_RTS     = LL_USART_HWCONTROL_RTS,    /**< RTS output enabled, data is only requested when there is space in the receive buffer   */
    USART_FLOW_CONTROL_CTS     = LL_USART_HWCONTROL_CTS,    /**< CTS mode enabled, data is only transmitted when the nCTS input is asserted (tied to 0) */
    USART_FLOW_CONTROL_RTS_CTS = LL_USART_HWCONTROL_RTS_CTS /**< CTS and RTS hardware flow control enabled                                              */
}   usart_FlowControl_t;


typedef enum
{
    USART_OVERSAMPLING_16 = LL_USART_OVERSAMPLING_16, /**< Over-sampling by 16 */
    USART_OVERSAMPLING_8  = LL_USART_OVERSAMPLING_8   /**< Over-sampling by 8  */
}   usart_Oversampling_t;


typedef enum
{
    USART_HALF_DUPLEX_INACTIVE = 0u, /**< Single-Wire mode disabled */
    USART_HALF_DUPLEX_ACTIVE         /**< Single-Wire mode enabled  */
}   usart_HalfDuplex_t;


/** RX pin level configuration */
typedef enum
{
    USART_RX_PIN_STANDARD = LL_USART_RXPIN_LEVEL_STANDARD, /**< RX pin use standard logic levels */
    USART_RX_PIN_INVERTED = LL_USART_RXPIN_LEVEL_INVERTED  /**< RX pin use inverted logic levels */
}   usart_RxPinLevel_t;


/** TX pin level configuration */
typedef enum
{
    USART_TX_PIN_STANDARD = LL_USART_TXPIN_LEVEL_STANDARD, /**< TX pin use standard logic levels */
    USART_TX_PIN_INVERTED = LL_USART_TXPIN_LEVEL_INVERTED  /**< TX pin use inverted logic levels */
}   usart_TxPinLevel_t;


typedef enum
{
    USART_ERROR_NONE           = 0x0,              /**< No error detected                                                    */
    USART_ERROR_PARITY_ERROR   = LL_USART_ISR_PE,  /**< The number of bits in data does not match parity settings (odd/even) */
    USART_ERROR_FRAMING_ERROR  = LL_USART_ISR_FE,  /**< The stop bit is not recognized at the expected time                  */
    USART_ERROR_NOISE_DETECTED = LL_USART_ISR_NE,  /**< Noise detected in frame                                              */
    USART_ERROR_OVERRUN        = LL_USART_ISR_ORE, /**< New data available but the RXNE is not cleared yet                   */
}   usart_Error_t;

/** \brief USART/UART Driver Enable (DE) output activation state */
typedef enum
{
    USART_DE_DISABLED = 0u,/**< Driver Enable output disabled */
    USART_DE_ENABLED       /**< Driver Enable output enabled  */
}   usart_DeFeatureState_t;


/** \brief USART/UART Driver Enable (DE) polarity configuration */
typedef enum
{
    USART_DE_ACTIVE_HIGH = LL_USART_DE_POLARITY_HIGH, /**< Driver Enable pin is active with level HIGH */
    USART_DE_ACTIVE_LOW  = LL_USART_DE_POLARITY_LOW   /**< Driver Enable pin is active with level LOW  */
}   usart_DePolarity_t;


/** List of Interrupt Requests (IRQ) applicable for USART/UART bus */
typedef enum
{
    USART_IRQ_RX_NOT_EMPTY = 0u, /**< RX register not empty Interrupt Request (IRQ) */
    USART_IRQ_TX_EMPTY,          /**< TX register empty Interrupt Request (IRQ)     */
    USART_IRQ_TX_COMPLETE,       /**< Transmit complete Interrupt Request (IRQ)     */
    USART_IRQ_IDLE,              /**< Idle frame detected Interrupt Request (IRQ)   */
    USART_IRQ_RX_TIMEOUT,        /**< Receive timeout Interrupt Request (IRQ)       */
    USART_IRQ_ERROR,             /**< Error Interrupt Request (IRQ)                 */
    USART_IRQ_CNT
}   usart_IrqList_t;


/** \brief Encoded DMA channel (value of \ref usart_TxDma_t or \ref usart_RxDma_t) */
typedef uint32_t usart_DmaCode_t;


/** DMA peripherals enumeration list
 *
 * \note The DMA channels usable by the USART / UART / LPUART peripherals are given by the lists
 *       \ref usart_TxDma_t and \ref usart_RxDma_t. */
typedef enum
{
    USART_DMA_PERIPH_1 = DMA_PERIPH_1, /**< DMA peripheral 1 identification */
    USART_DMA_PERIPH_2 = DMA_PERIPH_2, /**< DMA peripheral 2 identification */
    USART_DMA_PERIPH_CNT
}   usart_DmaPeriphId_t;


/**
 * \brief Enumeration of available channels for all DMA peripherals
 *
 * STM32L4 / STM32L4+ DMA1 / DMA2 have 7 channels. The request of the USART is selected by the
 * module:
 * - STM32L4+: requests are routed by DMAMUX1 - any channel of DMA1 / DMA2 can serve the request.
 * - STM32L4: fixed request mapping (DMA_CSELR) - the channel has to serve the request, e.g.
 *   USART1 TX DMA1 channel 4 / DMA2 channel 6, USART2 TX DMA1 channel 7.
 *
 * The channels usable by the USART / UART / LPUART peripherals are given by the lists
 * \ref usart_TxDma_t and \ref usart_RxDma_t.
 */
typedef enum
{
    USART_DMA_CHANNEL_1 = DMA_CHANNEL_1, /**< DMA channel 1                   */
    USART_DMA_CHANNEL_2 = DMA_CHANNEL_2, /**< DMA channel 2                   */
    USART_DMA_CHANNEL_3 = DMA_CHANNEL_3, /**< DMA channel 3                   */
    USART_DMA_CHANNEL_4 = DMA_CHANNEL_4, /**< DMA channel 4                   */
    USART_DMA_CHANNEL_5 = DMA_CHANNEL_5, /**< DMA channel 5                   */
    USART_DMA_CHANNEL_6 = DMA_CHANNEL_6, /**< DMA channel 6                   */
#if defined(DMA1_Channel7)
    USART_DMA_CHANNEL_7 = DMA_CHANNEL_7, /**< DMA channel 7                   */
#endif /* DMA1_Channel7 */
#if defined(DMA1_Channel8)
    USART_DMA_CHANNEL_8 = DMA_CHANNEL_8, /**< DMA channel 8                   */
#endif /* DMA1_Channel8 */
    USART_DMA_CHANNEL_CNT                /**< Count of available DMA channels */
}   usart_DmaChannelId_t;


/**
 * \brief List of DMA channels able to serve the USART / UART / LPUART TX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the request selection (DMA_CSELR) of the channel is part of the value;
 *        STM32L4+ devices with DMAMUX1 route the request to every channel of DMA1 / DMA2)
 */
typedef enum
{
#if !defined(DMAMUX1)
    USART_TX_DMA_BUS1_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 2u ), /**< USART1 TX request on DMA1 channel 4 (request selection 2) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 2u ), /**< USART1 TX request on DMA2 channel 6 (request selection 2) */
#else
    USART_TX_DMA_BUS1_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART1 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART1 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART1 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART1 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART1 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART1 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART1 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART1 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART1 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART1 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART1 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART1 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART1 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS1_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART1 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if !defined(DMAMUX1)
    USART_TX_DMA_BUS2_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 2u ), /**< USART2 TX request on DMA1 channel 7 (request selection 2) */
#else
    USART_TX_DMA_BUS2_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART2 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART2 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART2 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART2 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART2 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART2 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART2 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART2 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART2 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART2 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART2 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART2 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART2 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS2_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART2 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(USART3)
#if !defined(DMAMUX1)
    USART_TX_DMA_BUS3_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 2u ), /**< USART3 TX request on DMA1 channel 2 (request selection 2) */
#else
    USART_TX_DMA_BUS3_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART3 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART3 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART3 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART3 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART3 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART3 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART3 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART3 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART3 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART3 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART3 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART3 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART3 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS3_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART3 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* USART3 */
#if defined(UART4)
#if !defined(DMAMUX1)
    USART_TX_DMA_BUS4_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 2u ), /**< UART4 TX request on DMA2 channel 3 (request selection 2) */
#else
    USART_TX_DMA_BUS4_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< UART4 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< UART4 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< UART4 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< UART4 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< UART4 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< UART4 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< UART4 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< UART4 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< UART4 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< UART4 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< UART4 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< UART4 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< UART4 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS4_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< UART4 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* UART4 */
#if defined(UART5)
#if !defined(DMAMUX1)
    USART_TX_DMA_BUS5_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 2u ), /**< UART5 TX request on DMA2 channel 1 (request selection 2) */
#else
    USART_TX_DMA_BUS5_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< UART5 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< UART5 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< UART5 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< UART5 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< UART5 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< UART5 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< UART5 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< UART5 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< UART5 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< UART5 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< UART5 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< UART5 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< UART5 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_BUS5_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< UART5 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* UART5 */
#if !defined(DMAMUX1)
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL6  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 4u ), /**< LPUART1 TX request on DMA2 channel 6 (request selection 4) */
#else
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL1  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< LPUART1 TX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL2  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< LPUART1 TX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL3  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< LPUART1 TX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL4  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< LPUART1 TX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL5  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< LPUART1 TX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL6  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< LPUART1 TX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA1_CHANNEL7  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< LPUART1 TX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL1  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< LPUART1 TX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL2  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< LPUART1 TX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL3  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< LPUART1 TX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL4  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< LPUART1 TX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL5  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< LPUART1 TX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL6  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< LPUART1 TX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_TX_DMA_LPBUS1_DMA2_CHANNEL7  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< LPUART1 TX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
    USART_TX_DMA_UNUSED                = USART_DMA_CODE_UNUSED  /**< DMA channel is not selected */
}   usart_TxDma_t;


/**
 * \brief List of DMA channels able to serve the USART / UART / LPUART RX request of the peripherals (STM32CubeMX database / reference
 *        manual DMA request mapping, the request selection (DMA_CSELR) of the channel is part of the value;
 *        STM32L4+ devices with DMAMUX1 route the request to every channel of DMA1 / DMA2)
 */
typedef enum
{
#if !defined(DMAMUX1)
    USART_RX_DMA_BUS1_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 2u ), /**< USART1 RX request on DMA1 channel 5 (request selection 2) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 2u ), /**< USART1 RX request on DMA2 channel 7 (request selection 2) */
#else
    USART_RX_DMA_BUS1_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART1 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART1 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART1 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART1 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART1 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART1 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART1 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART1 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART1 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART1 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART1 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART1 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART1 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS1_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART1 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if !defined(DMAMUX1)
    USART_RX_DMA_BUS2_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 2u ), /**< USART2 RX request on DMA1 channel 6 (request selection 2) */
#else
    USART_RX_DMA_BUS2_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART2 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART2 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART2 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART2 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART2 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART2 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART2 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART2 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART2 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART2 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART2 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART2 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART2 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS2_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_2, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART2 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#if defined(USART3)
#if !defined(DMAMUX1)
    USART_RX_DMA_BUS3_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 2u ), /**< USART3 RX request on DMA1 channel 3 (request selection 2) */
#else
    USART_RX_DMA_BUS3_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< USART3 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< USART3 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< USART3 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< USART3 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< USART3 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< USART3 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< USART3 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< USART3 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< USART3 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< USART3 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< USART3 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< USART3 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< USART3 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS3_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_3, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< USART3 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* USART3 */
#if defined(UART4)
#if !defined(DMAMUX1)
    USART_RX_DMA_BUS4_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 2u ), /**< UART4 RX request on DMA2 channel 5 (request selection 2) */
#else
    USART_RX_DMA_BUS4_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< UART4 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< UART4 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< UART4 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< UART4 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< UART4 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< UART4 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< UART4 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< UART4 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< UART4 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< UART4 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< UART4 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< UART4 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< UART4 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS4_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_4, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< UART4 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* UART4 */
#if defined(UART5)
#if !defined(DMAMUX1)
    USART_RX_DMA_BUS5_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 2u ), /**< UART5 RX request on DMA2 channel 2 (request selection 2) */
#else
    USART_RX_DMA_BUS5_DMA1_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< UART5 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< UART5 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< UART5 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< UART5 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< UART5 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< UART5 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA1_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< UART5 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL1    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< UART5 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL2    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< UART5 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL3    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< UART5 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL4    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< UART5 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL5    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< UART5 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL6    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< UART5 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_BUS5_DMA2_CHANNEL7    = USART_DMA_ENCODE( USART_BUS_5, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< UART5 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
#endif /* UART5 */
#if !defined(DMAMUX1)
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL7  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 4u ), /**< LPUART1 RX request on DMA2 channel 7 (request selection 4) */
#else
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL1  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_1, 0u ), /**< LPUART1 RX request on DMA1 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL2  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_2, 0u ), /**< LPUART1 RX request on DMA1 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL3  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_3, 0u ), /**< LPUART1 RX request on DMA1 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL4  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_4, 0u ), /**< LPUART1 RX request on DMA1 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL5  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_5, 0u ), /**< LPUART1 RX request on DMA1 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL6  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_6, 0u ), /**< LPUART1 RX request on DMA1 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA1_CHANNEL7  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_1, USART_DMA_CHANNEL_7, 0u ), /**< LPUART1 RX request on DMA1 channel 7 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL1  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_1, 0u ), /**< LPUART1 RX request on DMA2 channel 1 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL2  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_2, 0u ), /**< LPUART1 RX request on DMA2 channel 2 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL3  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_3, 0u ), /**< LPUART1 RX request on DMA2 channel 3 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL4  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_4, 0u ), /**< LPUART1 RX request on DMA2 channel 4 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL5  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_5, 0u ), /**< LPUART1 RX request on DMA2 channel 5 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL6  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_6, 0u ), /**< LPUART1 RX request on DMA2 channel 6 (routed by DMAMUX1) */
    USART_RX_DMA_LPBUS1_DMA2_CHANNEL7  = USART_DMA_ENCODE( USART_BUS_LPUART1, USART_DMA_PERIPH_2, USART_DMA_CHANNEL_7, 0u ), /**< LPUART1 RX request on DMA2 channel 7 (routed by DMAMUX1) */
#endif /* DMAMUX1 */
    USART_RX_DMA_UNUSED                = USART_DMA_CODE_UNUSED  /**< DMA channel is not selected */
}   usart_RxDma_t;


/** Channel priority options enumeration */
typedef enum
{
    USART_DMA_PRIORITY_LOW      = DMA_PRIORITY_LOW     , /**< Priority level : Low       */
    USART_DMA_PRIORITY_MEDIUM   = DMA_PRIORITY_MEDIUM  , /**< Priority level : Medium    */
    USART_DMA_PRIORITY_HIGH     = DMA_PRIORITY_HIGH    , /**< Priority level : High      */
    USART_DMA_PRIORITY_VERYHIGH = DMA_PRIORITY_VERYHIGH, /**< Priority level : Very_High */
}   usart_DmaPriority_t;


/* -------------------------------------------------------------------------- */
/* ---------------------- Data handling configuration ----------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief List of data transfer modes (selected separately for transmission and reception)
 *
 * All modes use the same buffers and report the same events through the same callbacks - they
 * differ only in the context moving the data:
 * - DMA:  DMA channel (callbacks from DMA / USART interrupt)
 * - ISR:  USART interrupt service routine (callbacks from USART interrupt)
 * - POLL: Usart_Task() polling USART flags (callbacks from Usart_Task() context)
 */
typedef enum
{
    USART_XFER_MODE_NONE = 0u, /**< Direction is not used by data handling                        */
    USART_XFER_MODE_DMA,       /**< Data are transferred by DMA                                   */
    USART_XFER_MODE_ISR,       /**< Data are transferred by USART interrupt service routine       */
    USART_XFER_MODE_POLL,      /**< Data are transferred by Usart_Task() (polling of USART flags) */
    USART_XFER_MODE_CNT        /**< Count of data transfer modes                                  */
}   usart_XferMode_t;


/** \brief List of receive buffer handling modes */
typedef enum
{
    USART_BUFFER_MODE_ONE_SHOT = 0u, /**< Reception stops when the buffer is full or the message ended */
    USART_BUFFER_MODE_CIRCULAR,      /**< Reception continues from the buffer start when it is full   */
    USART_BUFFER_MODE_CNT            /**< Count of buffer modes                                        */
}   usart_BufferMode_t;


/** \brief List of end of received message detection methods */
typedef enum
{
    USART_RX_END_NONE = 0u, /**< End of message is not detected (buffer size driven reception)      */
    USART_RX_END_IDLE,      /**< Idle line (one frame without activity) after received data          */
    USART_RX_END_TIMEOUT,   /**< Receiver timeout (RxTimeoutValue bits without activity) - RTO must be
                                 enabled by \ref usart_BusConfig_t RxTimeoutValue (not available
                                 on LPUART1)                                                      */
    USART_RX_END_CNT        /**< Count of end of message detection methods                           */
}   usart_RxEndMode_t;


/**
 * \brief List of data transfer errors reported through \ref usart_XferErrCallback_t
 *
 * \note  STM32L4 DMA reports only transfer errors (\ref USART_XFER_ERROR_DMA_TRANSFER), other DMA
 *        errors are kept for compatibility of the public interface.
 */
typedef enum
{
    USART_XFER_ERROR_PARITY = 0u,        /**< Parity error (PE)                                   */
    USART_XFER_ERROR_FRAMING,            /**< Framing error (FE)                                  */
    USART_XFER_ERROR_NOISE,              /**< Noise detected (NE)                                 */
    USART_XFER_ERROR_OVERRUN,            /**< Overrun - received data were not read in time (ORE) */
    USART_XFER_ERROR_DMA_TRANSFER,       /**< DMA transfer error (bus error during transfer)      */
    USART_XFER_ERROR_DMA_CONFIG,         /**< DMA configuration error                             */
    USART_XFER_ERROR_DMA_CONFIG_UPDATE,  /**< DMA configuration (linked list) update error        */
    USART_XFER_ERROR_DMA_TRIGGER_OVERRUN,/**< DMA trigger overrun                                 */
    USART_XFER_ERROR_CNT                 /**< Count of data transfer errors                       */
}   usart_XferErrorId_t;


/** \brief Data transfer event callback (transmission complete, receive buffer half / full) */
typedef void ( usart_XferCallback_t )( void );

/** \brief End of received message callback, count of received bytes in RxBuffer is given as parameter */
typedef void ( usart_RxEndCallback_t )( usart_RxDataCnt_t rxCnt );

/** \brief Data transfer error callback, error identification is given as parameter */
typedef void ( usart_XferErrCallback_t )( usart_XferErrorId_t errorId );


/**
 * \brief Data handling configuration (common for DMA, ISR and POLL mode)
 *
 * Transmission and reception use independent modes. Callback events (equal in all modes):
 * - TxCompleteCallback: all bytes given to Usart_Set_TxStart() were transmitted (last stop bit
 *                       sent - transmission complete flag)
 * - RxHalfCallback:     RxBufferSize / 2 bytes were stored into RxBuffer
 * - RxCompleteCallback: RxBufferSize bytes were stored into RxBuffer (in circular mode the next
 *                       byte is stored to RxBuffer[ 0 ])
 * - RxEndCallback:      end of message detected (RxEndMode), parameter is count of bytes stored in
 *                       RxBuffer from the reception start (one shot) / write position (circular)
 * - ErrorCallback:      reception error or DMA error (\ref usart_XferErrorId_t)
 *
 * In one shot buffer mode the reception stops when the buffer is full or the end of message is
 * detected and is restarted by Usart_Set_RxStart(). Unused callback shall be set to
 * USART_NULL_PTR. DMA channels / priorities are used only in USART_XFER_MODE_DMA of the given
 * direction (TxDma / RxDma are items of the lists \ref usart_TxDma_t / \ref usart_RxDma_t of the
 * configured USART / UART peripheral - channels of the STM32L4 request mapping, any DMA1 / DMA2
 * channel through DMAMUX1 on STM32L4+; USART_TX_DMA_UNUSED / USART_RX_DMA_UNUSED for the direction
 * without DMA; transmit and receive channel must differ), IrqPriority is used if any direction
 * uses DMA or ISR mode.
 *
 * \note  Data are handled as 8-bit values (usart_TxData_t / usart_RxData_t) - 9-bit frames
 *        without parity are not supported.
 */
typedef struct
{
    usart_XferMode_t          TxMode;             /**< Transmission mode (NONE / DMA / ISR / POLL)                    */
    usart_XferMode_t          RxMode;             /**< Reception mode (NONE / DMA / ISR / POLL)                       */
    usart_RxData_t           *RxBuffer;           /**< Receive buffer (reception used). Must stay valid.              */
    usart_RxDataCnt_t         RxBufferSize;       /**< Receive buffer size in bytes (> 0)                             */
    usart_BufferMode_t        RxBufferMode;       /**< One shot / circular receive buffer                             */
    usart_RxEndMode_t         RxEndMode;          /**< End of received message detection                              */
    usart_TxDma_t             TxDma;              /**< DMA channel (transmission in DMA mode)                         */
    usart_DmaPriority_t       TxDmaPriority;      /**< DMA channel priority (transmission in DMA mode)                */
    usart_RxDma_t             RxDma;              /**< DMA channel (reception in DMA mode)                            */
    usart_DmaPriority_t       RxDmaPriority;      /**< DMA channel priority (reception in DMA mode)                   */
    usart_IrqPrio_t           IrqPriority;        /**< USART interrupt priority (DMA / ISR mode)                      */
    usart_XferCallback_t     *TxCompleteCallback; /**< Transmission complete. USART_NULL_PTR if not used.             */
    usart_XferCallback_t     *RxHalfCallback;     /**< Receive buffer half filled. USART_NULL_PTR if not used.        */
    usart_XferCallback_t     *RxCompleteCallback; /**< Receive buffer filled. USART_NULL_PTR if not used.             */
    usart_RxEndCallback_t    *RxEndCallback;      /**< End of received message. USART_NULL_PTR if not used.          */
    usart_XferErrCallback_t  *ErrorCallback;      /**< Data transfer error. USART_NULL_PTR if not used.               */
}   usart_DataConfig_t;


/** \brief USART/UART bus configuration structure */
typedef struct
{
    usart_PeriphId_t              PeriphId;             /**< Specifies the USART peripheral ID. */
    usart_Baudrate_t              BaudRate;             /**< This field defines expected USART/UART communication baud rate. */
    usart_DataWidth_t             DataWidth;            /**< Specifies the number of data bits transmitted or received in a frame. */
    usart_StopBits_t              StopBits;             /**< Specifies the number of stop bits transmitted (LPUART1: 1 or 2 stop bits). */
    usart_Parity_t                Parity;               /**< Specifies the parity mode. */
    usart_TransferMode_t          TransferMode;         /**< Specifies whether the Receiver and/or Transmitter will be enabled or disabled after USART initialization. */
    usart_FlowControl_t           HwFlowControl;        /**< Specifies whether the hardware flow control mode is enabled or disabled.*/
    usart_DeFeatureState_t        DriverEnableMode;     /**< Driver Enable mode used by RS485 configuration */
    usart_DePolarity_t            DriverEnablePolarity; /**< Configuration of driver enable output pin active logic state */
    usart_Oversampling_t          Oversampling;         /**< Specifies whether USART over-sampling mode is 16 or 8 (LPUART1: 16 only). */
    usart_HalfDuplex_t            HalfDuplex;           /**< Specifies the Half-duplex state */
    usart_RxTimeout_t             RxTimeoutValue;       /**< Receiver timeout threshold value. If set to '0', feature will be disabled. Otherwise activated (shall be '0' on LPUART1) */
    usart_RxPinLevel_t            RxPinOperationLevels; /**< Receive pin operation mode. Can be normal or using inverted logical levels */
    usart_TxPinLevel_t            TxPinOperationLevels; /**< Transmit pin operation mode. Can be normal or using inverted logical levels */

    const usart_DataConfig_t     *DataConfig;           /**< Data handling configuration (copied). USART_NULL_PTR - data handling is not initialized */

    usart_RxPin_t                 BusRxPin;             /**< RX GPIO pin used by peripheral                 */
    usart_TxPin_t                 BusTxPin;             /**< TX GPIO pin used by peripheral                 */
    usart_DePin_t                 BusDePin;             /**< Driver Enable (DE) GPIO pin used by peripheral */
    usart_CtsPin_t                BusCtsPin;            /**< Clear To Send (CTS) GPIO pin of the hardware flow control used by peripheral  */
    usart_RtsPin_t                BusRtsPin;            /**< Request To Send (RTS) GPIO pin of the hardware flow control used by peripheral */
}   usart_BusConfig_t;


/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */

#ifdef __cplusplus
}
#endif

#endif /* USART_USART_TYPES_H */
