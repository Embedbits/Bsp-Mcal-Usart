/**
 * \author Mr.Nobody
 * \file ItTest_Usart.c
 * \ingroup Usart
 * \brief Integration tests of USART module on target.
 *
 * Usart module runs on the MCU together with real RCC, NVIC, GPIO and DMA
 * modules and hardware. Tests verify behavior which cannot be verified by unit
 * tests (emulated registers): baud rate generation, data transfer in polling,
 * interrupt and DMA mode, end of message (idle line, receiver timeout) detection,
 * circular reception buffer, parity, frame timing, the basic feature set of USART2
 * and the interrupt vector shared by USART3 and USART4.
 *
 * No external wiring: every bus works in single wire half-duplex mode, the receiver
 * receives every frame sent by the transmitter on the TX pin (pull-up of the line by
 * the GPIO).
 *
 * Used resources (pins see the pin configuration below):
 * - USART1 (full feature set), TX pin PA9
 * - USART2 (basic feature set), TX pin PA2 - receive line of the ST-LINK virtual COM port on
 *   the NUCLEO-C0 boards (the ST-LINK only listens)
 * - USART3 TX PB10 and USART4 TX PC10 (STM32C091 / C092 only, shared vector test)
 * - DMA1 channels 1 / 2 / 3 (DMA mode, requests routed by DMAMUX)
 * - SysTick (1 ms interrupt of the RCC module, Cortex-M0+ has no DWT cycle counter) -
 *   reference time base of the frame timing
 *
 * \note The tests are only compiled and linked for STM32C0 (no STM32C0 board in the
 *       inventory), they were never run on hardware.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Usart_Port.h"                     /* Module under test              */
#include "Gpio_Port.h"                      /* Pull-up of single wire line    */
#include "Rcc_Port.h"                       /* SysTick interval               */
#include "Nvic_Port.h"                      /* SysTick handler                */
/* ============================= TYPEDEFS =================================== */

/** \brief Bus of a test case with its single wire pin */
typedef struct
{
    usart_PeriphId_t     Bus;          /**< USART bus                             */
    usart_TxPin_t        TxPin;        /**< TX pin (single wire line)             */
    gpio_PortId_t        TxPort;       /**< Port of TX pin                        */
    gpio_PinId_t         TxPinId;      /**< Pin of TX pin                         */
}   it_UsartBus_t;

/** \brief Reference time [ms] */
typedef uint32_t it_UsartTime_ms_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void ItUsart_Set_Bus         ( usart_PeriphId_t bus,
                                      usart_TxPin_t txPin,
                                      gpio_PortId_t txPort,
                                      gpio_PinId_t txPinId );
static void ItUsart_Init            ( usart_XferMode_t xferMode,
                                      usart_RxDataCnt_t rxSize,
                                      usart_BufferMode_t bufferMode,
                                      usart_RxEndMode_t rxEndMode,
                                      usart_Parity_t parity,
                                      usart_DataWidth_t dataWidth );
static void ItUsart_Wait            ( volatile const uint32_t * const counter, uint32_t expectedCnt );
static void ItUsart_Transfer        ( usart_TxDataCnt_t txSize );
static void ItUsart_Clear_Results   ( void );
static void ItUsart_Init_RefTime    ( void );
static void ItUsart_SysTickHandler  ( void );
static void ItUsart_Delay_ms        ( it_UsartTime_ms_t delay );
static void ItUsart_Check_FrameTime ( void );

static void ItUsart_TxCompleteCallback ( void );
static void ItUsart_RxHalfCallback     ( void );
static void ItUsart_RxCompleteCallback ( void );
static void ItUsart_RxEndCallback      ( usart_RxDataCnt_t rxCnt );
static void ItUsart_ErrorCallback      ( usart_XferErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/*----------------------------- Pin configuration ----------------------------*/
/* The pins exist on all STM32C0 device lines (USART3 / USART4: STM32C091 / C092). No STM32C0 board is in the
 * inventory - the pins are a proposal for the NUCLEO-C0 boards, a board block follows with the first board. */

/** USART1 (full feature set), PA9 (USART1_TX) */
#define IT_USART_BUS                        ( USART_BUS_1 )
#define IT_USART_TX_PIN                     ( USART_TX_PIN_BUS1_PA9 )
#define IT_USART_TX_PORT                    ( GPIO_PORT_A )
#define IT_USART_TX_PIN_ID                  ( GPIO_PIN_ID_9 )

/** USART2 (basic feature set), PA2 (USART2_TX) */
#define IT_BASIC_BUS                        ( USART_BUS_2 )
#define IT_BASIC_TX_PIN                     ( USART_TX_PIN_BUS2_PA2 )
#define IT_BASIC_TX_PORT                    ( GPIO_PORT_A )
#define IT_BASIC_TX_PIN_ID                  ( GPIO_PIN_ID_2 )

#if defined(USART4)
/** USART3 PB10 (USART3_TX) and USART4 PC10 (USART4_TX) - shared interrupt vector */
#define IT_SHARED_A_BUS                     ( USART_BUS_3 )
#define IT_SHARED_A_TX_PIN                  ( USART_TX_PIN_BUS3_PB10 )
#define IT_SHARED_A_TX_PORT                 ( GPIO_PORT_B )
#define IT_SHARED_A_TX_PIN_ID               ( GPIO_PIN_ID_10 )
#define IT_SHARED_B_BUS                     ( USART_BUS_4 )
#define IT_SHARED_B_TX_PIN                  ( USART_TX_PIN_BUS4_PC10 )
#define IT_SHARED_B_TX_PORT                 ( GPIO_PORT_C )
#define IT_SHARED_B_TX_PIN_ID               ( GPIO_PIN_ID_10 )
#endif /* USART4 */

/*----------------------------- Test parameters ------------------------------*/

/** Baud rate [Bd] */
#define IT_USART_BAUDRATE                   ( 115200u )

/** Baud rate of the frame timing [Bd] - 50 frames take 52 ms, 1 ms resolution of the reference time is enough */
#define IT_USART_TIMING_BAUDRATE            ( 9600u )

/** Baud rate which needs the kernel clock prescaler: 48 MHz / 600 Bd = 80000 does not fit the 16-bit BRR */
#define IT_USART_PRESC_BAUDRATE             ( 600u )

/** Size of data buffers */
#define IT_USART_BUF_SIZE                   ( 64u )

/** Byte counts of the transfers (polling, interrupt, block of the repeated DMA transfer) */
#define IT_USART_POLL_SIZE                  ( 16u )
#define IT_USART_ISR_SIZE                   ( 32u )
#define IT_USART_BLOCK_SIZE                 ( 8u )

/** Messages ended by the idle line (interrupt / DMA mode) and by the receiver timeout */
#define IT_USART_IDLE_MSG                   ( 5u )
#define IT_USART_DMA_IDLE_MSG               ( 9u )
#define IT_USART_RTO_MSG                    ( 7u )

/** Circular reception: buffer of 8 bytes, 20 bytes received (half at 4 / 12 / 20, complete at 8 / 16) */
#define IT_USART_CIRC_SIZE                  ( 8u )
#define IT_USART_CIRC_BYTES                 ( 20u )
#define IT_USART_CIRC_HALF_CNT              ( 3u )
#define IT_USART_CIRC_COMPLETE_CNT          ( 2u )

/** Circular reception: buffer content after 20 bytes (bytes 16 - 19 at index 0 - 3, 12 - 15 at index 4 - 7) */
#define IT_USART_CIRC_LAST_TX_IDX           ( 16u )
#define IT_USART_CIRC_PREV_TX_IDX           ( 12u )
#define IT_USART_CIRC_HALF_SIZE             ( 4u )

/** Receive buffer of the pending byte test */
#define IT_USART_PENDING_SIZE               ( 4u )

/** Pattern of the transmitted data: byte = base + index x step */
#define IT_USART_PATTERN_BASE               ( 0x30u )
#define IT_USART_PATTERN_STEP               ( 7u )

/** Maximal count of wait loop iterations (~ hundreds of frames, Usart_Task called) */
#define IT_USART_WAIT_LOOPS                 ( 2000000u )

/** Wait loop iterations for pending events after the awaited callback (idle line, last byte) */
#define IT_USART_TAIL_LOOPS                 ( 20000u )

/** Count of DMA transmissions of the repeated DMA transfer */
#define IT_USART_DMA_BLOCK_CNT              ( 2u )

/** Count of bytes of frame timing measurement */
#define IT_USART_TIMING_BYTES               ( 50u )

/** Count of wait loop iterations of line settling after pull-up activation (several frames) */
#define IT_USART_LINE_SETTLE_LOOPS          ( 50000u )

/** Bits of one 8N1 frame (start + 8 data + stop) */
#define IT_USART_FRAME_BITS                 ( 10u )

/** Count of milliseconds in one second */
#define IT_USART_MS_IN_SECOND               ( 1000u )

/** Divider of the tolerance of the frame time (5 %) and of the read back baud rate (1 %) */
#define IT_USART_TIME_TOLERANCE_DIV         ( 20u )
#define IT_USART_BAUD_TOLERANCE_DIV         ( 100u )

/** Delay after the pending byte was sent [ms] - longer than 3 frames at 115200 Bd (0.26 ms) */
#define IT_USART_PENDING_DELAY_MS           ( 2u )

/** Receiver timeout of timeout end mode [bits] (two frames) */
#define IT_USART_RTO_BITS                   ( 22u )

/** Interrupt priority of the data handling (Cortex-M0+: 0 - 3) */
#define IT_USART_IRQ_PRIO                   ( 2u )

/** SysTick interval of the reference time base [ms] */
#define IT_USART_SYSTICK_INTERVAL_MS        ( 1u )

/** Bound of the busy wait of the reference time: SysTick 1 ms, one pass of the loop takes at least one core cycle */
#define IT_USART_DELAY_LOOPS                ( 0xFFFFFFFFu )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Transmitted data */
static usart_TxData_t           itUsart_TxBuf[ IT_USART_BUF_SIZE ];

/** Received data */
static usart_RxData_t           itUsart_RxBuf[ IT_USART_BUF_SIZE ];

/** Data handling configuration (copied by the module) */
static usart_DataConfig_t       itUsart_DataConfig;

/** Bus of the test case (USART1 by default) */
static it_UsartBus_t            itUsart_Bus;

/** Receiver timeout of the bus configuration [bits], 0 - inactive */
static usart_RxTimeout_t        itUsart_RxTimeout;

/** DMA channel of the reception */
static usart_DmaChannelId_t     itUsart_RxDmaChannel;

/** Counts of callback calls */
static volatile uint32_t        itUsart_TxCompleteCnt;
static volatile uint32_t        itUsart_RxHalfCnt;
static volatile uint32_t        itUsart_RxCompleteCnt;
static volatile uint32_t        itUsart_RxEndCnt;
static volatile uint32_t        itUsart_ErrorCnt;

/** Parameter of the last RxEnd callback */
static volatile usart_RxDataCnt_t   itUsart_RxEndBytes;

/** Parameter of the last error callback */
static volatile usart_XferErrorId_t itUsart_ErrorId;

/** Reference time, counted by the SysTick interrupt [ms] */
static volatile it_UsartTime_ms_t   itUsart_RefTime_ms;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    ItUsart_Clear_Results();

    itUsart_RxTimeout    = 0u;
    itUsart_RxDmaChannel = USART_DMA_CHANNEL_2;

    ItUsart_Set_Bus( IT_USART_BUS, IT_USART_TX_PIN, IT_USART_TX_PORT, IT_USART_TX_PIN_ID );

    for( uint32_t byteIdx = 0u; IT_USART_BUF_SIZE > byteIdx; byteIdx++ )
    {
        itUsart_TxBuf[ byteIdx ] = (usart_TxData_t)( IT_USART_PATTERN_BASE + ( byteIdx * IT_USART_PATTERN_STEP ) );
    }
}


void tearDown( void )
{
    /* Every test case runs after system reset */
}

/* =============================== TESTS ==================================== */

/*----------------------------- Configuration --------------------------------*/

/**
 * \brief   Usart_Init() on target configures half-duplex bus.
 *
 * \details Initializes USART1 in half-duplex mode (115200 Bd, 8N1, polling mode) and
 *          reads the configuration back.
 *
 * \par Expected results
 * - 8 data bits, 1 stop bit, no parity, half-duplex active, peripheral enabled.
 * - Baud rate reads back 115200 Bd +- 1 %.
 */
void It_Usart_Init_HalfDuplex_ConfigurationReadBack( void )
{
    usart_Baudrate_t     baudrate    = 0u;
    usart_DataWidth_t    dataWidth   = USART_DATA_WIDTH_7;
    usart_StopBits_t     stopBits    = USART_STOP_BITS_2;
    usart_Parity_t       parity      = USART_PARITY_ODD;
    usart_HalfDuplex_t   halfDuplex  = USART_HALF_DUPLEX_INACTIVE;
    usart_FlagState_t    periphState = USART_FLAG_INACTIVE;

    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DataWidth( IT_USART_BUS, &dataWidth ) );
    TEST_ASSERT_EQUAL( USART_DATA_WIDTH_8, dataWidth );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( IT_USART_BUS, &stopBits ) );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_1, stopBits );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Parity( IT_USART_BUS, &parity ) );
    TEST_ASSERT_EQUAL( USART_PARITY_NONE, parity );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_HalfDuplexState( IT_USART_BUS, &halfDuplex ) );
    TEST_ASSERT_EQUAL( USART_HALF_DUPLEX_ACTIVE, halfDuplex );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PeriphState( IT_USART_BUS, &periphState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, periphState );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( IT_USART_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( IT_USART_BAUDRATE / IT_USART_BAUD_TOLERANCE_DIV, IT_USART_BAUDRATE, baudrate );
}


/**
 * \brief   Usart_Deinit() on target disables the peripheral and data handling.
 *
 * \details Initializes USART1 in interrupt mode, deinitializes it, reads the
 *          peripheral state and starts transmission.
 *
 * \par Expected results
 * - USART_REQUEST_OK, peripheral state inactive.
 * - Transmission start: USART_REQUEST_ERROR.
 */
void It_Usart_Deinit_InitializedBus_PeripheralInactive( void )
{
    usart_FlagState_t periphState = USART_FLAG_ACTIVE;

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( IT_USART_BUS ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PeriphState( IT_USART_BUS, &periphState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_INACTIVE, periphState );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( IT_USART_BUS, itUsart_TxBuf, 1u ) );
}

/*----------------------------- Data transfer --------------------------------*/

/**
 * \brief   Data transfer in polling mode.
 *
 * \details Polling mode, one-shot RX buffer of 16 bytes. Starts reception and
 *          transmission of 16 bytes (single wire loopback), Usart_Task() is called
 *          during waiting.
 *
 * \par Expected results
 * - TX complete callback 1x, RX complete callback 1x, no error callback.
 * - Received data equal transmitted data.
 */
void It_Usart_Set_TxStart_PollMode_LoopbackDataReceived( void )
{
    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );
}


/**
 * \brief   Data transfer in interrupt mode.
 *
 * \details Interrupt mode, one-shot RX buffer of 32 bytes. Starts reception and
 *          transmission of 32 bytes (single wire loopback).
 *
 * \par Expected results
 * - TX complete callback 1x, RX half callback 1x, RX complete callback 1x, no error
 *   callback.
 * - Received data equal transmitted data.
 */
void It_Usart_Set_TxStart_IsrMode_LoopbackDataReceived( void )
{
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_ISR_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_ISR_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxHalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_ISR_SIZE );
}


/**
 * \brief   Data transfer in DMA mode.
 *
 * \details DMA mode (DMA1 channel 1 TX, channel 2 RX - requests routed by DMAMUX),
 *          one-shot RX buffer of 64 bytes. Starts reception and transmission of 64 bytes
 *          (single wire loopback).
 *
 * \par Expected results
 * - TX complete callback 1x, RX complete callback 1x, no error callback.
 * - Received data equal transmitted data.
 */
void It_Usart_Set_TxStart_DmaMode_LoopbackDataReceived( void )
{
    ItUsart_Init( USART_XFER_MODE_DMA, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_BUF_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_BUF_SIZE );
}


/**
 * \brief   Second DMA transmission after the first one completed.
 *
 * \details DMA mode, one-shot RX buffer of 16 bytes. Transfers 8 bytes, waits for TX
 *          complete, restarts reception and transfers the next 8 bytes.
 *
 * \par Expected results
 * - TX complete callback 2x, no error callback.
 * - Both blocks received (second block at RX buffer start after reception restart).
 */
void It_Usart_Set_TxStart_DmaModeTwice_BothBlocksReceived( void )
{
    ItUsart_Init( USART_XFER_MODE_DMA, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_BLOCK_SIZE );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_BLOCK_SIZE );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStop( IT_USART_BUS ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( IT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK,
                       Usart_Set_TxStart( IT_USART_BUS, &itUsart_TxBuf[ IT_USART_BLOCK_SIZE ], IT_USART_BLOCK_SIZE ) );
    ItUsart_Wait( &itUsart_TxCompleteCnt, IT_USART_DMA_BLOCK_CNT );

    TEST_ASSERT_EQUAL_UINT32( IT_USART_DMA_BLOCK_CNT, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &itUsart_TxBuf[ IT_USART_BLOCK_SIZE ], itUsart_RxBuf, IT_USART_BLOCK_SIZE );
}


/**
 * \brief   Transmission state is active until transmission complete.
 *
 * \details Interrupt mode. Starts reception and transmission of 8 bytes, reads TX
 *          state, starts second transmission, waits for TX complete and reads TX state.
 *
 * \par Expected results
 * - TX state active during transmission, second start: USART_REQUEST_ERROR.
 * - TX state inactive after TX complete callback.
 */
void It_Usart_Get_TxState_RunningTransmission_ActiveUntilComplete( void )
{
    usart_FunctionState_t txState = USART_FUNCTION_INACTIVE;

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( IT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( IT_USART_BUS, itUsart_TxBuf, IT_USART_BLOCK_SIZE ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( IT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_ACTIVE, txState );

    /* Second transmission while the first one is running */
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( IT_USART_BUS, itUsart_TxBuf, IT_USART_BLOCK_SIZE ) );

    ItUsart_Wait( &itUsart_TxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( IT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, txState );
}

/*------------------------- Reception modes ----------------------------------*/

/**
 * \brief   Idle line on target ends the received message.
 *
 * \details Interrupt mode, RX end mode idle, RX buffer of 64 bytes. Transfers 5 bytes
 *          and waits for RX end callback.
 *
 * \par Expected results
 * - RX end callback 1x with 5 bytes, no RX complete callback.
 * - RX count 5, received data equal transmitted data.
 */
void It_Usart_Set_RxStart_IdleEndMode_RxEndCallbackWithByteCount( void )
{
    usart_RxDataCnt_t rxCnt = 0u;

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_IDLE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_IDLE_MSG );
    ItUsart_Wait( &itUsart_RxEndCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( IT_USART_IDLE_MSG, itUsart_RxEndBytes );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_RxCompleteCnt );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxCount( IT_USART_BUS, &rxCnt ) );
    TEST_ASSERT_EQUAL_UINT16( IT_USART_IDLE_MSG, rxCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_IDLE_MSG );
}


/**
 * \brief   Receiver timeout on target ends the received message.
 *
 * \details USART1 (full feature set), interrupt mode, receiver timeout 22 bits, RX end
 *          mode timeout, RX buffer of 64 bytes. Transfers 7 bytes and waits for RX end
 *          callback.
 *
 * \par Expected results
 * - RX end callback 1x with 7 bytes, no RX complete / error callback.
 * - Received data equal transmitted data.
 */
void It_Usart_Set_RxStart_TimeoutEndMode_RxEndCallbackWithByteCount( void )
{
    itUsart_RxTimeout = IT_USART_RTO_BITS;

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_TIMEOUT,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_RTO_MSG );
    ItUsart_Wait( &itUsart_RxEndCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( IT_USART_RTO_MSG, itUsart_RxEndBytes );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_RTO_MSG );
}


/**
 * \brief   Idle line ends the message received by DMA - count from the DMA channel.
 *
 * \details DMA mode, RX end mode idle, RX buffer of 64 bytes. Transfers 9 bytes and waits
 *          for RX end callback.
 *
 * \par Expected results
 * - RX end callback 1x with 9 bytes (buffer size - remaining count of the channel), no RX
 *   complete callback.
 * - Received data equal transmitted data.
 */
void It_Usart_Set_RxStart_DmaIdleEndMode_RxEndCallbackWithByteCount( void )
{
    ItUsart_Init( USART_XFER_MODE_DMA, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_IDLE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_DMA_IDLE_MSG );
    ItUsart_Wait( &itUsart_RxEndCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( IT_USART_DMA_IDLE_MSG, itUsart_RxEndBytes );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_DMA_IDLE_MSG );
}


/**
 * \brief   Circular reception on target wraps around the buffer.
 *
 * \details Interrupt mode, circular RX buffer of 8 bytes. Transfers 20 bytes.
 *
 * \par Expected results
 * - RX half callback 3x (byte 4, 12, 20), RX complete callback 2x (byte 8, 16).
 * - Buffer contains bytes 16 - 19 at index 0 - 3 and bytes 12 - 15 at index 4 - 7.
 */
void It_Usart_Set_RxStart_CircularBuffer_WrapsAroundWithCallbacks( void )
{
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_CIRC_SIZE, USART_BUFFER_MODE_CIRCULAR, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_CIRC_BYTES );
    ItUsart_Wait( &itUsart_RxHalfCnt, IT_USART_CIRC_HALF_CNT );

    TEST_ASSERT_EQUAL_UINT32( IT_USART_CIRC_COMPLETE_CNT, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( IT_USART_CIRC_HALF_CNT, itUsart_RxHalfCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &itUsart_TxBuf[ IT_USART_CIRC_LAST_TX_IDX ],
                                  &itUsart_RxBuf[ 0u ],
                                  IT_USART_CIRC_HALF_SIZE );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &itUsart_TxBuf[ IT_USART_CIRC_PREV_TX_IDX ],
                                  &itUsart_RxBuf[ IT_USART_CIRC_HALF_SIZE ],
                                  IT_USART_CIRC_HALF_SIZE );
}


/**
 * \brief   Circular DMA reception on DMA1 channel 3 wraps around the buffer.
 *
 * \details DMA mode, TX DMA1 channel 1, RX DMA1 channel 3 (the last channel of the
 *          STM32C011 / C031), circular RX buffer of 8 bytes. Transfers 20 bytes.
 *
 * \par Expected results
 * - RX half callback 3x (byte 4, 12, 20), RX complete callback 2x (byte 8, 16).
 * - Buffer contains bytes 16 - 19 at index 0 - 3 and bytes 12 - 15 at index 4 - 7.
 */
void It_Usart_Set_RxStart_DmaCircularBufferChannel3_WrapsAroundWithCallbacks( void )
{
    itUsart_RxDmaChannel = USART_DMA_CHANNEL_3;

    ItUsart_Init( USART_XFER_MODE_DMA, IT_USART_CIRC_SIZE, USART_BUFFER_MODE_CIRCULAR, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_CIRC_BYTES );
    ItUsart_Wait( &itUsart_RxHalfCnt, IT_USART_CIRC_HALF_CNT );

    TEST_ASSERT_EQUAL_UINT32( IT_USART_CIRC_COMPLETE_CNT, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( IT_USART_CIRC_HALF_CNT, itUsart_RxHalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &itUsart_TxBuf[ IT_USART_CIRC_LAST_TX_IDX ],
                                  &itUsart_RxBuf[ 0u ],
                                  IT_USART_CIRC_HALF_SIZE );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( &itUsart_TxBuf[ IT_USART_CIRC_PREV_TX_IDX ],
                                  &itUsart_RxBuf[ IT_USART_CIRC_HALF_SIZE ],
                                  IT_USART_CIRC_HALF_SIZE );
}


/**
 * \brief   Data transfer with even parity.
 *
 * \details Interrupt mode, 9-bit frame (8 data bits + even parity bit). Reads parity
 *          and transfers 16 bytes.
 *
 * \par Expected results
 * - Parity reads back even.
 * - No error callback (no parity error), received data equal transmitted data.
 */
void It_Usart_Init_EvenParity9Bit_LoopbackDataReceived( void )
{
    usart_Parity_t parity = USART_PARITY_NONE;

    /* 8 data bits + parity bit */
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_EVEN, USART_DATA_WIDTH_9 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Parity( IT_USART_BUS, &parity ) );
    TEST_ASSERT_EQUAL( USART_PARITY_EVEN, parity );

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );
}


/**
 * \brief   Frame format of enabled peripheral on target is applied.
 *
 * \details Initializes USART1 (8N1, interrupt mode), then sets 9 data bits, 2 stop
 *          bits and odd parity while the peripheral is enabled (fields writable only
 *          with UE = 0). Reads the configuration back and transfers 16 bytes.
 *
 * \par Expected results
 * - 9 data bits, 2 stop bits, odd parity read back, peripheral stays enabled.
 * - No error callback, received data equal transmitted data.
 */
void It_Usart_Set_FrameFormat_EnabledPeripheral_AppliedAndStaysEnabled( void )
{
    usart_DataWidth_t dataWidth   = USART_DATA_WIDTH_8;
    usart_StopBits_t  stopBits    = USART_STOP_BITS_1;
    usart_Parity_t    parity      = USART_PARITY_NONE;
    usart_FlagState_t periphState = USART_FLAG_INACTIVE;

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    /* M, STOP and PCE / PS fields are writable only with UE = 0 - peripheral is enabled */
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataWidth( IT_USART_BUS, USART_DATA_WIDTH_9 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_StopBits( IT_USART_BUS, USART_STOP_BITS_2 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Parity( IT_USART_BUS, USART_PARITY_ODD ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DataWidth( IT_USART_BUS, &dataWidth ) );
    TEST_ASSERT_EQUAL( USART_DATA_WIDTH_9, dataWidth );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( IT_USART_BUS, &stopBits ) );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_2, stopBits );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Parity( IT_USART_BUS, &parity ) );
    TEST_ASSERT_EQUAL( USART_PARITY_ODD, parity );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PeriphState( IT_USART_BUS, &periphState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, periphState );

    /* Communication works with the new frame format */
    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );
}


/**
 * \brief   Deactivation of RXNE interrupt keeps a pending received byte.
 *
 * \details Polling mode, reception started. One byte is written to the data register
 *          (Usart_SendData, single wire loopback), after 2 ms (more than 3 frame times,
 *          byte received, Usart_Task not called) the RXNE interrupt is deactivated, then
 *          Usart_Task() runs.
 * \note    Bug AB#465 (STM32H5 implementation AB#973): Usart_Set_RxNotEmptyIrqInactive() read
 *          the receive data register - RXNE was cleared and the pending byte was lost. The
 *          test is an integration test because reads of emulated registers have no side
 *          effect in unit tests.
 *
 * \par Expected results
 * - Usart_Set_RxNotEmptyIrqInactive(): USART_REQUEST_OK.
 * - RX count 1, received byte equals the sent byte.
 */
void It_Usart_Set_RxNotEmptyIrqInactive_PendingByte_NotLost( void )
{
    usart_RxDataCnt_t rxCnt = 0u;

    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_PENDING_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );
    ItUsart_Init_RefTime();

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( IT_USART_BUS ) );

    Usart_SendData( IT_USART_BUS, itUsart_TxBuf[ 0u ] );
    ItUsart_Delay_ms( IT_USART_PENDING_DELAY_MS );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxNotEmptyIrqInactive( IT_USART_BUS ) );

    for( uint32_t loopIdx = 0u; IT_USART_TAIL_LOOPS > loopIdx; loopIdx++ )
    {
        Usart_Task();
    }

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxCount( IT_USART_BUS, &rxCnt ) );
    TEST_ASSERT_EQUAL_UINT16( 1u, rxCnt );
    TEST_ASSERT_EQUAL_HEX8( itUsart_TxBuf[ 0u ], itUsart_RxBuf[ 0u ] );
}

/*------------------------------ Frame timing --------------------------------*/

/**
 * \brief   Real baud rate of USART1 matches configured baud rate.
 *
 * \details USART1, interrupt mode, 8N1, baud rate changed to 9600 Bd after the
 *          initialization. Starts reception and transmission of 50 bytes and measures
 *          the time until TX complete callback by the SysTick reference time (1 ms).
 *
 * \par Expected results
 * - TX complete callback 1x.
 * - Transmission time = 50 x 10 bits / 9600 Bd (52 ms) +- 5 %.
 */
void It_Usart_Set_Baudrate_9600_FrameTimeMatchesBaudrate( void )
{
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Check_FrameTime();
}

/*--------------------------- Basic feature set -------------------------------*/

/**
 * \brief   USART2 (basic feature set) transfers data in polling and interrupt mode.
 *
 * \details USART2 half-duplex on PA2 (115200 Bd, kernel clock without prescaler), polling
 *          mode, 16 bytes transferred, then the bus is deinitialized and initialized in
 *          interrupt mode, 16 bytes transferred.
 *
 * \par Expected results
 * - Baud rate reads back 115200 Bd +- 1 %.
 * - Both modes: TX / RX complete callback, no error callback, received data equal
 *   transmitted data.
 */
void It_Usart_Basic_PollAndIsrMode_LoopbackDataReceived( void )
{
    usart_Baudrate_t baudrate = 0u;

    ItUsart_Set_Bus( IT_BASIC_BUS, IT_BASIC_TX_PIN, IT_BASIC_TX_PORT, IT_BASIC_TX_PIN_ID );

    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( IT_BASIC_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( IT_USART_BAUDRATE / IT_USART_BAUD_TOLERANCE_DIV, IT_USART_BAUDRATE, baudrate );

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( IT_BASIC_BUS ) );

    ItUsart_Clear_Results();

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );
}


/**
 * \brief   USART2 (basic feature set) transfers data in DMA mode with idle line end of
 *          message.
 *
 * \details USART2 half-duplex on PA2, DMA mode (DMA1 channel 1 TX, channel 2 RX, USART2
 *          requests routed by DMAMUX), RX end mode idle, 9 bytes transferred.
 *
 * \par Expected results
 * - RX end callback 1x with 9 bytes, no error callback, received data equal transmitted
 *   data.
 */
void It_Usart_Basic_DmaIdleEndMode_LoopbackDataReceived( void )
{
    ItUsart_Set_Bus( IT_BASIC_BUS, IT_BASIC_TX_PIN, IT_BASIC_TX_PORT, IT_BASIC_TX_PIN_ID );

    ItUsart_Init( USART_XFER_MODE_DMA, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_IDLE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_DMA_IDLE_MSG );
    ItUsart_Wait( &itUsart_RxEndCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( IT_USART_DMA_IDLE_MSG, itUsart_RxEndBytes );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_DMA_IDLE_MSG );
}


/**
 * \brief   Real baud rate of USART2 (no prescaler) matches configured baud rate.
 *
 * \details USART2 half-duplex on PA2, interrupt mode, 8N1, baud rate changed to 9600 Bd
 *          (48 MHz / 9600 Bd = 5000 fits the BRR without prescaler). Measures the time of
 *          50 bytes by the SysTick reference time.
 *
 * \par Expected results
 * - Transmission time = 50 x 10 bits / 9600 Bd (52 ms) +- 5 %.
 */
void It_Usart_Basic_Set_Baudrate_9600_FrameTimeMatchesBaudrate( void )
{
    ItUsart_Set_Bus( IT_BASIC_BUS, IT_BASIC_TX_PIN, IT_BASIC_TX_PORT, IT_BASIC_TX_PIN_ID );

    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Check_FrameTime();
}


/**
 * \brief   USART2 (basic feature set) refuses the receiver timeout and baud rates which need
 *          the prescaler, USART1 accepts them.
 *
 * \details USART2 and USART1 initialized (115200 Bd, polling mode). Activates the receiver
 *          timeout of USART2, sets 600 Bd on USART2 (48 MHz / 600 Bd does not fit the
 *          16-bit BRR) and on USART1.
 *
 * \par Expected results
 * - USART2: receiver timeout USART_REQUEST_ERROR, timeout state inactive; 600 Bd
 *   USART_REQUEST_ERROR, baud rate stays 115200 Bd +- 1 %.
 * - USART1: 600 Bd USART_REQUEST_OK (prescaler), reads back 600 Bd +- 1 %.
 */
void It_Usart_Basic_RxTimeoutAndPrescaler_Refused( void )
{
    usart_Baudrate_t  baudrate = 0u;
    usart_FlagState_t rtoState = USART_FLAG_ACTIVE;

    ItUsart_Set_Bus( IT_BASIC_BUS, IT_BASIC_TX_PIN, IT_BASIC_TX_PORT, IT_BASIC_TX_PIN_ID );
    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Set_Bus( IT_USART_BUS, IT_USART_TX_PIN, IT_USART_TX_PORT, IT_USART_TX_PIN_ID );
    ItUsart_Init( USART_XFER_MODE_POLL, IT_USART_BUF_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutActive( IT_BASIC_BUS, IT_USART_RTO_BITS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxTimeoutState( IT_BASIC_BUS, &rtoState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_INACTIVE, rtoState );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Baudrate( IT_BASIC_BUS, IT_USART_PRESC_BAUDRATE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( IT_BASIC_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( IT_USART_BAUDRATE / IT_USART_BAUD_TOLERANCE_DIV, IT_USART_BAUDRATE, baudrate );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( IT_USART_BUS, IT_USART_PRESC_BAUDRATE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( IT_USART_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( IT_USART_PRESC_BAUDRATE / IT_USART_BAUD_TOLERANCE_DIV,
                               IT_USART_PRESC_BAUDRATE,
                               baudrate );
}

/*------------------------ Shared vector USART3 / USART4 ----------------------*/

/**
 * \brief   The vector shared by USART3 and USART4 serves both and stays enabled while one
 *          of them uses it.
 *
 * \details STM32C091 / C092 only. USART3 (PB10) and USART4 (PC10) initialized in interrupt
 *          mode (both enable the shared vector). USART4 transfers 16 bytes, USART3 is
 *          deinitialized, USART4 transfers 16 bytes again.
 *
 * \par Expected results
 * - Both transfers of USART4: TX / RX complete callback 1x, no error callback, received
 *   data equal transmitted data (the vector stays enabled after the deinitialization of
 *   USART3).
 * - Other STM32C0 lines: test ignored (no USART3 / USART4).
 */
void It_Usart_SharedVector_Usart3And4_BothServed( void )
{
#if defined(USART4)
    ItUsart_Set_Bus( IT_SHARED_A_BUS, IT_SHARED_A_TX_PIN, IT_SHARED_A_TX_PORT, IT_SHARED_A_TX_PIN_ID );
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Set_Bus( IT_SHARED_B_BUS, IT_SHARED_B_TX_PIN, IT_SHARED_B_TX_PORT, IT_SHARED_B_TX_PIN_ID );
    ItUsart_Init( USART_XFER_MODE_ISR, IT_USART_POLL_SIZE, USART_BUFFER_MODE_ONE_SHOT, USART_RX_END_NONE,
                  USART_PARITY_NONE, USART_DATA_WIDTH_8 );

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );

    /* USART4 still uses the vector - it stays enabled */
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( IT_SHARED_A_BUS ) );

    ItUsart_Clear_Results();

    ItUsart_Transfer( IT_USART_POLL_SIZE );
    ItUsart_Wait( &itUsart_RxCompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itUsart_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX8_ARRAY( itUsart_TxBuf, itUsart_RxBuf, IT_USART_POLL_SIZE );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C091 / C092 have USART3 / USART4" );
#endif /* USART4 */
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Selects the bus of the test case and its single wire pin.
 *
 * \param bus     [in]: USART bus
 * \param txPin   [in]: TX pin (single wire line)
 * \param txPort  [in]: Port of the TX pin
 * \param txPinId [in]: Pin of the TX pin
 */
static void ItUsart_Set_Bus( usart_PeriphId_t bus,
                             usart_TxPin_t txPin,
                             gpio_PortId_t txPort,
                             gpio_PinId_t txPinId )
{
    itUsart_Bus.Bus     = bus;
    itUsart_Bus.TxPin   = txPin;
    itUsart_Bus.TxPort  = txPort;
    itUsart_Bus.TxPinId = txPinId;
}


/**
 * \brief Initializes the bus of the test case (\ref itUsart_Bus) in half-duplex mode with
 *        data handling of both directions.
 *
 * \param xferMode   [in]: Transmission and reception mode
 * \param rxSize     [in]: Reception buffer size
 * \param bufferMode [in]: Reception buffer mode
 * \param rxEndMode  [in]: End of message detection
 * \param parity     [in]: Parity
 * \param dataWidth  [in]: Data width (incl. parity bit)
 */
static void ItUsart_Init( usart_XferMode_t xferMode,
                          usart_RxDataCnt_t rxSize,
                          usart_BufferMode_t bufferMode,
                          usart_RxEndMode_t rxEndMode,
                          usart_Parity_t parity,
                          usart_DataWidth_t dataWidth )
{
    usart_BusConfig_t busConfig;

    itUsart_DataConfig.TxMode             = xferMode;
    itUsart_DataConfig.RxMode             = xferMode;
    itUsart_DataConfig.RxBuffer           = itUsart_RxBuf;
    itUsart_DataConfig.RxBufferSize       = rxSize;
    itUsart_DataConfig.RxBufferMode       = bufferMode;
    itUsart_DataConfig.RxEndMode          = rxEndMode;
    itUsart_DataConfig.TxDmaPeriphId      = USART_DMA_PERIPH_1;
    itUsart_DataConfig.TxDmaChannelId     = USART_DMA_CHANNEL_1;
    itUsart_DataConfig.TxDmaPriority      = USART_DMA_PRIORITY_LOW;
    itUsart_DataConfig.RxDmaPeriphId      = USART_DMA_PERIPH_1;
    itUsart_DataConfig.RxDmaChannelId     = itUsart_RxDmaChannel;
    itUsart_DataConfig.RxDmaPriority      = USART_DMA_PRIORITY_HIGH;
    itUsart_DataConfig.IrqPriority        = IT_USART_IRQ_PRIO;
    itUsart_DataConfig.TxCompleteCallback = ItUsart_TxCompleteCallback;
    itUsart_DataConfig.RxHalfCallback     = ItUsart_RxHalfCallback;
    itUsart_DataConfig.RxCompleteCallback = ItUsart_RxCompleteCallback;
    itUsart_DataConfig.RxEndCallback      = ItUsart_RxEndCallback;
    itUsart_DataConfig.ErrorCallback      = ItUsart_ErrorCallback;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DefaultConfig( &busConfig ) );
    busConfig.PeriphId       = itUsart_Bus.Bus;
    busConfig.BaudRate       = IT_USART_BAUDRATE;
    busConfig.DataWidth      = dataWidth;
    busConfig.Parity         = parity;
    busConfig.HalfDuplex     = USART_HALF_DUPLEX_ACTIVE;
    busConfig.RxTimeoutValue = itUsart_RxTimeout;
    busConfig.BusTxPin       = itUsart_Bus.TxPin;
    busConfig.DataConfig     = &itUsart_DataConfig;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &busConfig ) );

    /* Single wire line is released by USART when not transmitting - pull-up of the line
     * (external on the board in the application, RM0490 single-wire half-duplex mode) */
    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Set_PinPull( itUsart_Bus.TxPort, itUsart_Bus.TxPinId, GPIO_PIN_PULL_UP ) );

    /* Frame possibly started on the floating line before pull-up is finished before
     * the reception start (Usart_Set_RxStart discards stale data) */
    for( volatile uint32_t loopIdx = 0u; IT_USART_LINE_SETTLE_LOOPS > loopIdx; loopIdx++ )
    {
        /* Busy wait */
    }
}


/**
 * \brief Starts reception and transmission of the first bytes of the TX buffer
 *        and waits for the end of the transmission.
 *
 * \param txSize [in]: Count of transmitted bytes
 */
static void ItUsart_Transfer( usart_TxDataCnt_t txSize )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( itUsart_Bus.Bus ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( itUsart_Bus.Bus, itUsart_TxBuf, txSize ) );

    ItUsart_Wait( &itUsart_TxCompleteCnt, 1u );
}


/**
 * \brief Waits until counter reaches required value or timeout (Usart_Task is
 *        called - data handling in polling mode).
 *
 * \param counter     [in]: Callback call counter
 * \param expectedCnt [in]: Required count
 */
static void ItUsart_Wait( volatile const uint32_t * const counter, uint32_t expectedCnt )
{
    for( uint32_t loopIdx = 0u; IT_USART_WAIT_LOOPS > loopIdx; loopIdx++ )
    {
        if( expectedCnt <= *counter )
        {
            break;
        }
        else
        {
            Usart_Task();
        }
    }

    /* Few more frames for pending events (idle line, last byte) */
    for( uint32_t loopIdx = 0u; IT_USART_TAIL_LOOPS > loopIdx; loopIdx++ )
    {
        Usart_Task();
    }
}


/**
 * \brief Clears the callback counters, their parameters and the receive buffer.
 */
static void ItUsart_Clear_Results( void )
{
    itUsart_TxCompleteCnt = 0u;
    itUsart_RxHalfCnt     = 0u;
    itUsart_RxCompleteCnt = 0u;
    itUsart_RxEndCnt      = 0u;
    itUsart_ErrorCnt      = 0u;
    itUsart_RxEndBytes    = 0u;
    itUsart_ErrorId       = USART_XFER_ERROR_CNT;

    for( uint32_t byteIdx = 0u; IT_USART_BUF_SIZE > byteIdx; byteIdx++ )
    {
        itUsart_RxBuf[ byteIdx ] = 0u;
    }
}


/**
 * \brief Starts the reference time base: SysTick interrupt every 1 ms (RCC module), counted by
 *        \ref ItUsart_SysTickHandler.
 */
static void ItUsart_Init_RefTime( void )
{
    itUsart_RefTime_ms = 0u;

    TEST_ASSERT_EQUAL( NVIC_REQUEST_OK, Nvic_Set_CoreIrq_Handler( NVIC_CORE_IRQ_SYSTICK, ItUsart_SysTickHandler ) );
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_SysTickInterval( IT_USART_SYSTICK_INTERVAL_MS ) );
}


/** \brief SysTick interrupt - counts the reference time */
static void ItUsart_SysTickHandler( void )
{
    itUsart_RefTime_ms++;
}


/**
 * \brief Busy waits for at least the given time (\ref ItUsart_Init_RefTime() is required before).
 *
 * \param delay [in]: Minimal delay [ms] - one more tick is awaited, the first one may come at once
 */
static void ItUsart_Delay_ms( it_UsartTime_ms_t delay )
{
    const it_UsartTime_ms_t startTime = itUsart_RefTime_ms;

    for( uint32_t loopIdx = 0u;
         ( IT_USART_DELAY_LOOPS > loopIdx                        ) &&
         ( delay                >= ( itUsart_RefTime_ms - startTime ) );
         loopIdx++ )
    {
        /* Busy wait */
    }
}


/**
 * \brief Changes the baud rate of the bus of the test case to \ref IT_USART_TIMING_BAUDRATE, measures
 *        transmission time of \ref IT_USART_TIMING_BYTES bytes (8N1, back to back) by the reference time
 *        and compares it with the baud rate (+- 5 %).
 */
static void ItUsart_Check_FrameTime( void )
{
    /* Expected duration of the transmission [ms] */
    const it_UsartTime_ms_t expectedTime = ( IT_USART_TIMING_BYTES * IT_USART_FRAME_BITS * IT_USART_MS_IN_SECOND ) /
                                           IT_USART_TIMING_BAUDRATE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( itUsart_Bus.Bus, IT_USART_TIMING_BAUDRATE ) );

    ItUsart_Init_RefTime();

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( itUsart_Bus.Bus ) );

    const it_UsartTime_ms_t startTime = itUsart_RefTime_ms;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( itUsart_Bus.Bus, itUsart_TxBuf, IT_USART_TIMING_BYTES ) );

    /* Wait for transmission complete callback (interrupt mode), at most twice the expected time */
    for( uint32_t loopIdx = 0u;
         ( IT_USART_DELAY_LOOPS                 >  loopIdx                           ) &&
         ( 0u                                   == itUsart_TxCompleteCnt             ) &&
         ( ( expectedTime + expectedTime )      >  ( itUsart_RefTime_ms - startTime ) );
         loopIdx++ )
    {
        /* Busy wait */
    }

    const it_UsartTime_ms_t endTime = itUsart_RefTime_ms;

    TEST_ASSERT_EQUAL_UINT32( 1u, itUsart_TxCompleteCnt );
    TEST_ASSERT_UINT32_WITHIN( expectedTime / IT_USART_TIME_TOLERANCE_DIV, expectedTime, endTime - startTime );
}


/** \brief Transmission complete callback */
static void ItUsart_TxCompleteCallback( void )
{
    itUsart_TxCompleteCnt++;
}


/** \brief Reception buffer half filled callback */
static void ItUsart_RxHalfCallback( void )
{
    itUsart_RxHalfCnt++;
}


/** \brief Reception buffer filled callback */
static void ItUsart_RxCompleteCallback( void )
{
    itUsart_RxCompleteCnt++;
}


/**
 * \brief End of received message callback.
 *
 * \param rxCnt [in]: Count of received bytes
 */
static void ItUsart_RxEndCallback( usart_RxDataCnt_t rxCnt )
{
    itUsart_RxEndBytes = rxCnt;
    itUsart_RxEndCnt++;
}


/**
 * \brief Transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void ItUsart_ErrorCallback( usart_XferErrorId_t errorId )
{
    itUsart_ErrorId = errorId;
    itUsart_ErrorCnt++;
}
