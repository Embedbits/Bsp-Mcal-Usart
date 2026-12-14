/**
 * \author Mr.Nobody
 * \file Test_Usart.c
 * \ingroup Usart
 * \brief Unit tests of Universal Synchronous/Asynchronous Receiver-Transmitter (USART) module (STM32C0).
 *
 * Usart.c, Usart_Isr.c, Usart_Poll.c and Usart_Dma.c are compiled unchanged with
 * real LL drivers. USART registers are emulated by RegMem, RCC, NVIC, GPIO and
 * DMA modules are mocked by CMock (DMA functions are replaced by recording stubs in the
 * data handling tests). USART ISR registered in NVIC is captured by stub and called
 * directly to test interrupt data handling.
 *
 * \note Emulated registers are plain memory. ISR flags are not cleared by
 *       ICR writes and data register reads, tests preset the flags the module
 *       waits for and check the written clear bits.
 *
 * \note Data handling context of the module is static - setUp() releases the
 *       data handling of the previous test (Usart_Deinit of all peripherals with
 *       ignored mocks) and re-initializes the mocks.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "UtCommon.h"                       /* Common test helpers            */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Usart_Port.h"                     /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockDma_Port.h"                   /* DMA module mock                */
#include "Stm32_usart.h"                    /* USART registers definition     */
/* ============================= TYPEDEFS =================================== */

/** \brief Record of DMA calls of one channel */
typedef struct
{
    uint32_t         ActiveCnt;   /**< Count of Dma_Set_TransferActive() calls    */
    uint32_t         InactiveCnt; /**< Count of Dma_Set_TransferInactive() calls  */
    dma_MemoryAddr_t MemoryAddr;  /**< Last memory address                        */
    dma_DataCount_t  DataCount;   /**< Last data count                            */
    uint32_t         HtIrq;       /**< Half transfer interrupt state (1 enabled)  */
    uint32_t         TcIrq;       /**< Transfer complete interrupt state          */
    uint32_t         TeIrq;       /**< Transfer error interrupt state             */
    uint32_t         NvicIrq;     /**< Channel interrupt in NVIC state            */
}   ut_UsartDmaChannel_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static nvic_RequestState_t  UtUsart_NvicSetHandlerStub ( nvic_PeriphIrqList_t irqId,
                                                         const nvic_IsrCallback_t irqHandler,
                                                         int callCnt );
static rcc_RequestState_t   UtUsart_RccGetClkStub      ( rcc_PeriphId_t periphId,
                                                         rcc_FreqHz_t * const periphClk,
                                                         int callCnt );
static rcc_RequestState_t   UtUsart_RccGetStateStub    ( rcc_PeriphId_t periphId,
                                                         rcc_FunctionState_t * const funcState,
                                                         int callCnt );
static void                 UtUsart_Ignore_PeriphMocks ( void );
static void                 UtUsart_Release            ( void );
static usart_BusConfig_t    UtUsart_Get_BusConfig      ( void );
static usart_DataConfig_t   UtUsart_Get_DataConfig     ( usart_XferMode_t xferMode, usart_RxDataCnt_t rxSize );
static void                 UtUsart_Init               ( usart_BusConfig_t * const busConfig );
static void                 UtUsart_Call_Isr           ( uint32_t isrFlags );
static void                 UtUsart_Stub_DmaMocks      ( void );
static void                 UtUsart_Set_DataConfig     ( const usart_DataConfig_t * const dataConfig );

static nvic_RequestState_t  UtUsart_NvicAnyHandlerStub ( nvic_PeriphIrqList_t irqId,
                                                         const nvic_IsrCallback_t irqHandler,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaInitStub        ( dma_ConfigStruct_t * const dmaConfig, int callCnt );
static dma_RequestState_t   UtUsart_DmaActiveStub      ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaInactiveStub    ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaMemoryAddrStub  ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         dma_MemoryAddr_t memoryAddr,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaDataCountStub   ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         dma_DataCount_t dataCount,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaGetDataCountStub( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         dma_DataCount_t * const dataCount,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaHtIrqOnStub     ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaHtIrqOffStub    ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaTcIrqOnStub     ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaTcIrqOffStub    ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaTeIrqOnStub     ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaTeIrqOffStub    ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaNvicOnStub      ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static dma_RequestState_t   UtUsart_DmaNvicOffStub     ( dma_PeriphId_t dmaBus,
                                                         dma_ChannelId_t dmaChannel,
                                                         int callCnt );
static ut_UsartDmaChannel_t* UtUsart_Get_DmaChannel     ( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel );

static void                 UtUsart_TxCompleteCallback ( void );
static void                 UtUsart_RxHalfCallback     ( void );
static void                 UtUsart_RxCompleteCallback ( void );
static void                 UtUsart_RxEndCallback      ( usart_RxDataCnt_t rxCnt );
static void                 UtUsart_ErrorCallback      ( usart_XferErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** USART peripheral with the full feature set used by tests (available on all STM32C0 lines) */
#define UT_USART_BUS                        ( USART_BUS_1 )
#define UT_USART_REG                        ( USART1 )
#define UT_USART_RCC                        ( RCC_PERIPH_USART1_PCLK )
#define UT_USART_NVIC                       ( NVIC_PERIPH_IRQ_USART1 )

/** USART peripheral with the basic feature set used by tests (available on all STM32C0 lines) */
#define UT_BASIC_BUS                        ( USART_BUS_2 )
#define UT_BASIC_REG                        ( USART2 )
#define UT_BASIC_RCC                        ( RCC_PERIPH_USART2 )
#define UT_BASIC_NVIC                       ( NVIC_PERIPH_IRQ_USART2 )

/** DMA channels used by data handling tests (any channel - DMAMUX1 routes the request) */
#define UT_USART_DMA                        ( DMA_PERIPH_1 )
#define UT_USART_DMA_TX_CH                  ( DMA_CHANNEL_1 )
#define UT_USART_DMA_RX_CH                  ( DMA_CHANNEL_2 )

/** Maximal count of captured DMA configurations */
#define UT_USART_DMA_CFG_CNT                ( 4u )

/** Maximal count of DMA channels of one DMA peripheral (STM32C091 / C092) */
#define UT_USART_DMA_CHANNELS               ( 7u )

/** Count of DMA channels of the device line (CMSIS device header) */
#if defined(DMA1_Channel7)
#define UT_USART_DMA_LINE_CHANNELS          ( 7u )
#elif defined(DMA1_Channel5)
#define UT_USART_DMA_LINE_CHANNELS          ( 5u )
#else
#define UT_USART_DMA_LINE_CHANNELS          ( 3u )
#endif

/** Default kernel clock returned by RCC mock (maximal PCLK of STM32C0) [Hz] */
#define UT_USART_CLK_HZ                     ( 48000000u )

/** Baud rate of test configurations */
#define UT_USART_BAUDRATE                   ( 115200u )

/** Size of receive buffer */
#define UT_USART_RX_SIZE                    ( 8u )

/** Interrupt priority of test configurations (Cortex-M0+: 0 - 3) */
#define UT_USART_PRIO                       ( 2u )

/** Baud-rate register (USARTDIV) of 115200 Bd with oversampling 16: 48 MHz / 115200 = 416.7 */
#define UT_USART_BRR_115200                 ( 417u )

/** Tolerance of a calculated BRR value (rounding) */
#define UT_USART_BRR_TOLERANCE              ( 1u )

/** Divider giving 1 % of a baud-rate (tolerance of a read-back baud-rate) */
#define UT_USART_PERCENT_DIVIDER            ( 100u )

/** Low baud-rate: 48 MHz / 600 Bd = 80000 does not fit into the 16-bit BRR */
#define UT_USART_LOW_BAUDRATE               ( 600u )

/** BRR of the low baud-rate with the prescaler 2 (48 MHz / 2 / 600 Bd) */
#define UT_USART_BRR_LOW_PRESC2             ( 40000u )

/** Baud-rate above the maximum of oversampling 16 (48 MHz / 16 = 3 MBd) */
#define UT_USART_UNREACHABLE_BAUDRATE       ( 5000000u )

/** Register values preset by the tests that must stay unchanged */
#define UT_USART_PRESC_PRESET               ( 0x5u )
#define UT_USART_BRR_PRESET                 ( 0x1234u )

/** Mantissa field of BRR (USARTDIV[15:4]) and its minimum (USARTDIV >= 16) */
#define UT_USART_BRR_MANTISSA_MASK          ( 0xFFF0u )
#define UT_USART_BRR_MANTISSA_MIN           ( 0x10u )

/** Receiver timeouts of the tests [bits] */
#define UT_USART_RTO_BITS                   ( 100u )
#define UT_USART_RTO_READBACK_BITS          ( 0x1234u )

/** Bytes written to the transmit data register (valid and invalid peripheral) */
#define UT_USART_TX_BYTE                    ( 0xA5u )
#define UT_USART_TX_BYTE_IGNORED            ( 0x5Au )

/** Receive data register with 9-bit data and its lower byte returned by Usart_ReadData() */
#define UT_USART_RDR_9BIT                   ( 0x13Cu )
#define UT_USART_RDR_BYTE                   ( 0x3Cu )

/** Interrupt priority refused by the NVIC mock */
#define UT_USART_PRIO_REFUSED               ( 99u )

/** Size of the transmit test data and length of a short transmission */
#define UT_USART_TX_SIZE                    ( 4u )
#define UT_USART_TX_SHORT                   ( 2u )

/** Small receive buffer (one-shot ISR / DMA reception), its half and its first received byte */
#define UT_USART_RX_SMALL_SIZE              ( 4u )
#define UT_USART_RX_SMALL_HALF              ( 2u )
#define UT_USART_RX_PATTERN                 ( 0xA0u )

/** Circular receive buffer, count of received bytes (one more than the buffer) and first byte */
#define UT_USART_RX_CIRC_SIZE               ( 2u )
#define UT_USART_RX_CIRC_BYTES              ( 3u )
#define UT_USART_RX_CIRC_PATTERN            ( 0x10u )

/** Message ended by the idle line or the receiver timeout: length and its bytes */
#define UT_USART_RX_MSG_BYTES               ( 2u )
#define UT_USART_RX_MSG_BYTE_A              ( 0x55u )
#define UT_USART_RX_MSG_BYTE_B              ( 0x66u )

/** Bytes received in polling mode */
#define UT_USART_RX_POLL_BYTE_A             ( 0x77u )
#define UT_USART_RX_POLL_BYTE_B             ( 0x78u )

/** Count of DMA channels initialized by the data handling (TX and RX) */
#define UT_USART_DMA_DIR_CNT                ( 2u )

/** DMA reception ended by the idle line: remaining count of the channel and received bytes */
#define UT_USART_DMA_REMAINING              ( 5u )
#define UT_USART_DMA_RECEIVED               ( UT_USART_RX_SIZE - UT_USART_DMA_REMAINING )

/** Count of RX channel stops of a reception ended by the idle line (end of message and stop) */
#define UT_USART_DMA_RX_STOP_CNT            ( 2u )

/** Byte pending for DMA when a reception error is reported */
#define UT_USART_RX_ERROR_BYTE              ( 0x7Eu )

/** Count of errors reported by the error tests (two error sources) */
#define UT_USART_ERROR_CNT                  ( 2u )

/** Driver Enable assertion / de-assertion times of the tests [us] */
#define UT_USART_DE_ASSERT_US               ( 10u )
#define UT_USART_DE_DEASSERT_US             ( 5u )

/** DEAT of 10 us with over-sampling 8 at 115200 Bd (10 us x 921969 Hz / 999999) */
#define UT_USART_DEAT_OVER8                 ( 9u )

/** DEAT of 10 us / DEDT of 5 us with over-sampling 16 at 115200 Bd (time x 1841727 Hz / 999999) */
#define UT_USART_DEAT_OVER16                ( 18u )
#define UT_USART_DEDT_OVER16                ( 9u )

/** Driver Enable time above the DEAT / DEDT limit at the maximal baud-rate [us] */
#define UT_USART_DE_LONG_US                 ( 177u )

/** Maximal baud-rate of over-sampling 16 (48 MHz / 16) */
#define UT_USART_MAX_BAUDRATE               ( 3000000u )

/** CR1 bits of an initialized peripheral (enabled, transmitter and receiver) */
#define UT_USART_CR1_ENABLED                ( USART_CR1_UE | USART_CR1_TE | USART_CR1_RE )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** ISR registered in NVIC for the USART */
static nvic_IsrCallback_t       utUsart_Isr;

/** ISR registered in NVIC for any USART/UART peripheral */
static nvic_IsrCallback_t       utUsart_AnyIsr;

/** NVIC line expected by the handler registration stub */
static nvic_PeriphIrqList_t     utUsart_Nvic;

/** Kernel clock returned by RCC stub [Hz] */
static rcc_FreqHz_t             utUsart_ClkHz;

/** DMA configurations passed to Dma_Init() */
static dma_ConfigStruct_t       utUsart_DmaConfig[ UT_USART_DMA_CFG_CNT ];

/** Count of Dma_Init() calls */
static uint32_t                 utUsart_DmaInitCnt;

/** Return state of Dma_Init() stub */
static dma_RequestState_t       utUsart_DmaInitState;

/** Remaining count returned by Dma_Get_DataCount() stub */
static dma_DataCount_t          utUsart_DmaRemaining;

/** Records of DMA channel calls */
static ut_UsartDmaChannel_t     utUsart_DmaChannel[ DMA_PERIPH_CNT ][ UT_USART_DMA_CHANNELS ];

/** Receive buffer */
static usart_RxData_t           utUsart_RxBuf[ UT_USART_RX_SIZE ];

/** Transmit data */
static const usart_TxData_t     utUsart_TxBuf[ UT_USART_TX_SIZE ] = { 0x11u, 0x22u, 0x33u, 0x44u };

/** Counts of callback calls */
static uint32_t                 utUsart_TxCompleteCnt;
static uint32_t                 utUsart_RxHalfCnt;
static uint32_t                 utUsart_RxCompleteCnt;
static uint32_t                 utUsart_RxEndCnt;
static uint32_t                 utUsart_ErrorCnt;

/** Parameters of the last callback calls */
static usart_RxDataCnt_t        utUsart_RxEndBytes;
static usart_XferErrorId_t      utUsart_LastError;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    UtUsart_Release();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utUsart_Isr           = USART_NULL_PTR;
    utUsart_TxCompleteCnt = 0u;
    utUsart_RxHalfCnt     = 0u;
    utUsart_RxCompleteCnt = 0u;
    utUsart_RxEndCnt      = 0u;
    utUsart_ErrorCnt      = 0u;
    utUsart_RxEndBytes    = 0u;
    utUsart_LastError     = USART_XFER_ERROR_CNT;
    utUsart_AnyIsr        = USART_NULL_PTR;
    utUsart_Nvic          = UT_USART_NVIC;
    utUsart_ClkHz         = UT_USART_CLK_HZ;
    utUsart_DmaInitCnt    = 0u;
    utUsart_DmaInitState  = DMA_REQUEST_OK;
    utUsart_DmaRemaining  = 0u;

    for( uint32_t byteIdx = 0u; UT_USART_RX_SIZE > byteIdx; byteIdx++ )
    {
        utUsart_RxBuf[ byteIdx ] = 0u;
    }

    for( uint32_t dmaIdx = 0u; DMA_PERIPH_CNT > dmaIdx; dmaIdx++ )
    {
        for( uint32_t chIdx = 0u; UT_USART_DMA_CHANNELS > chIdx; chIdx++ )
        {
            utUsart_DmaChannel[ dmaIdx ][ chIdx ] = (ut_UsartDmaChannel_t){ 0u };
        }
    }
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Usart_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure.
 *
 * \par Expected results
 * - Version is 1.0.0 (Major 1, Minor 0, Patch 0).
 */
void Ut_Usart_Get_ModuleVersion_ReturnsVersion( void )
{
    const usart_ModuleVersion_t version = Usart_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   Usart_Get_DefaultConfig() fills default configuration.
 *
 * \details Reads default configuration.
 *
 * \par Expected results
 * - USART_REQUEST_OK, USART1, 115200 Bd, 8 data bits, 1 stop bit, no parity, TX + RX.
 * - No flow control, driver enable disabled, oversampling 8, half-duplex inactive,
 *   receive timeout 0.
 * - No data handling configuration, RX / TX / DE pins unused.
 */
void Ut_Usart_Get_DefaultConfig_ReturnsDefaults( void )
{
    usart_BusConfig_t config;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( USART_BUS_1,                config.PeriphId );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_BAUDRATE,   config.BaudRate );
    TEST_ASSERT_EQUAL( USART_DATA_WIDTH_8,         config.DataWidth );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_1,          config.StopBits );
    TEST_ASSERT_EQUAL( USART_PARITY_NONE,          config.Parity );
    TEST_ASSERT_EQUAL( USART_TRANSFER_MODE_TX_RX,  config.TransferMode );
    TEST_ASSERT_EQUAL( USART_FLOW_CONTROL_NONE,    config.HwFlowControl );
    TEST_ASSERT_EQUAL( USART_DE_DISABLED,          config.DriverEnableMode );
    TEST_ASSERT_EQUAL( USART_OVERSAMPLING_8,       config.Oversampling );
    TEST_ASSERT_EQUAL( USART_HALF_DUPLEX_INACTIVE, config.HalfDuplex );
    TEST_ASSERT_EQUAL_UINT32( 0u,                  config.RxTimeoutValue );
    TEST_ASSERT_NULL( config.DataConfig );
    TEST_ASSERT_EQUAL( USART_RX_PIN_UNUSED,        config.BusRxPin );
    TEST_ASSERT_EQUAL( USART_TX_PIN_UNUSED,        config.BusTxPin );
    TEST_ASSERT_EQUAL( USART_DE_PIN_UNUSED,        config.BusDePin );
    TEST_ASSERT_EQUAL( USART_CTS_PIN_UNUSED,       config.BusCtsPin );
    TEST_ASSERT_EQUAL( USART_RTS_PIN_UNUSED,       config.BusRtsPin );
}


/**
 * \brief   Usart_Get_DefaultConfig() rejects USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR.
 */
void Ut_Usart_Get_DefaultConfig_NullPtr_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DefaultConfig( USART_NULL_PTR ) );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   Usart_Init() rejects USART_NULL_PTR configuration.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, no RCC / GPIO / NVIC call (strict mocks).
 */
void Ut_Usart_Init_NullConfig_ReturnsErrorWithoutAccess( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( USART_NULL_PTR ) );
}


/**
 * \brief   Usart_Init() rejects peripheral out of range.
 *
 * \details Initializes configuration with USART_BUS_CNT.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, no RCC / GPIO / NVIC call (strict mocks).
 */
void Ut_Usart_Init_InvalidPeriph_ReturnsErrorWithoutAccess( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.PeriphId = USART_BUS_CNT;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
}


/**
 * \brief   Usart_Init() enables clock, resets and configures the peripheral.
 *
 * \details Initializes USART1 with default configuration, RCC mock reports inactive
 *          clock and 48 MHz kernel clock.
 *
 * \par Expected results
 * - Clock enabled, peripheral reset activated and released (in this order).
 * - USART_REQUEST_OK, CR1: UE, TE, RE, OVER8 set, 8 data bits, no parity.
 * - 1 stop bit, no half-duplex / driver enable / flow control, BRR is not 0.
 */
void Ut_Usart_Init_DefaultConfig_ClockResetAndRegisters( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );

    const uint32_t cr1Expected = UT_USART_CR1_ENABLED | USART_CR1_OVER8;
    const uint32_t cr1Checked  = cr1Expected | USART_CR1_M | USART_CR1_PCE;
    const uint32_t cr3Checked  = USART_CR3_HDSEL | USART_CR3_DEM | USART_CR3_RTSE | USART_CR3_CTSE;

    /* Enabled, transmitter and receiver, 8 data bits, no parity, 1 stop bit, oversampling 8 */
    TEST_ASSERT_EQUAL_HEX32( cr1Expected, UT_USART_REG->CR1 & cr1Checked );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR2 & USART_CR2_STOP );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & cr3Checked );
    TEST_ASSERT_NOT_EQUAL( 0u, UT_USART_REG->BRR );
}


/**
 * \brief   Usart_Init() does not enable already active clock.
 *
 * \details RCC mock reports active clock of USART1, the module is initialized with
 *          default configuration.
 *
 * \par Expected results
 * - Rcc_Set_PeriphActive() is not called, peripheral reset activated and released.
 * - USART_REQUEST_OK.
 */
void Ut_Usart_Init_ClockAlreadyActive_ClockNotActivatedAgain( void )
{
    static rcc_FunctionState_t clockState = RCC_FUNCTION_ACTIVE;
    usart_BusConfig_t          config     = UtUsart_Get_BusConfig();

    Rcc_Get_PeriphState_ExpectAndReturn( UT_USART_RCC, USART_NULL_PTR, RCC_REQUEST_OK );
    Rcc_Get_PeriphState_IgnoreArg_funcState();
    Rcc_Get_PeriphState_ReturnThruPtr_funcState( &clockState );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );
}


/**
 * \brief   Usart_Init() stops on peripheral reset error.
 *
 * \details RCC mock returns error on reset activation.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, peripheral is not enabled (CR1.UE = 0).
 */
void Ut_Usart_Init_ResetError_ReturnsErrorPeripheralNotEnabled( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Init() reports GPIO pin initialization error.
 *
 * \details Gpio_Init() mock returns error for the RX pin, then the clock activation
 *          fails before the pins are configured.
 * \note    Bug AB#631: result of the pin initialization was ignored - OK was returned
 *          and the peripheral enabled without working pins.
 *
 * \par Expected results
 * - GPIO error: USART_REQUEST_ERROR, TX pin and peripheral reset not processed,
 *   peripheral not enabled.
 * - Clock error: USART_REQUEST_ERROR, Gpio_Init() not called.
 */
void Ut_Usart_Init_GpioError_ReturnsErrorPeripheralNotEnabled( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.BusTxPin = USART_TX_PIN_BUS1_PA9;
    config.BusRxPin = USART_RX_PIN_BUS1_PA10;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Init() configures TX and RX pins.
 *
 * \details Initializes USART1 with TX pin PA9 and RX pin PA10.
 *
 * \par Expected results
 * - Gpio_Init() called twice (after clock enabling, before peripheral reset).
 * - USART_REQUEST_OK.
 */
void Ut_Usart_Init_TxRxPins_GpioConfigured( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.BusTxPin = USART_TX_PIN_BUS1_PA9;
    config.BusRxPin = USART_RX_PIN_BUS1_PA10;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );
}


/**
 * \brief   Clear To Send (CTS) pin is configured in alternate function mode.
 *
 * \details Initializes the CTS pin PA11 of USART1 (AF1), then Gpio_Init() returns error.
 *
 * \par Expected results
 * - Gpio_Init() called for PA11 with alternate function 1, push-pull, no pull, medium speed.
 * - USART_REQUEST_OK, then USART_REQUEST_ERROR on the GPIO error.
 */
void Ut_Usart_InitCtsGpio_ConfiguresAlternateFunction( void )
{
    static gpio_Config_t expected;

    expected                = (gpio_Config_t){ 0 };
    expected.PortId         = GPIO_PORT_A;
    expected.PinId          = GPIO_PIN_ID_11;
    expected.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_MEDIUM;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_1;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_InitCtsGpio( USART_CTS_PIN_BUS1_PA11 ) );

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_InitCtsGpio( USART_CTS_PIN_BUS1_PA11 ) );
}


/**
 * \brief   Request To Send (RTS) pin is configured in alternate function mode.
 *
 * \details Initializes the RTS pin PA12 of USART1 (AF1), then Gpio_Init() returns error.
 *
 * \par Expected results
 * - Gpio_Init() called for PA12 with alternate function 1, push-pull, no pull, medium speed.
 * - USART_REQUEST_OK, then USART_REQUEST_ERROR on the GPIO error.
 */
void Ut_Usart_InitRtsGpio_ConfiguresAlternateFunction( void )
{
    static gpio_Config_t expected;

    expected                = (gpio_Config_t){ 0 };
    expected.PortId         = GPIO_PORT_A;
    expected.PinId          = GPIO_PIN_ID_12;
    expected.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_MEDIUM;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_1;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_InitRtsGpio( USART_RTS_PIN_BUS1_PA12 ) );

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_InitRtsGpio( USART_RTS_PIN_BUS1_PA12 ) );
}


/**
 * \brief   Usart_Init() configures the CTS and RTS pins of the hardware flow control.
 *
 * \details Initializes USART1 with the CTS pin PA11 and the RTS pin PA12.
 *
 * \par Expected results
 * - Gpio_Init() called for the CTS pin and for the RTS pin (after clock enabling, before peripheral reset).
 * - USART_REQUEST_OK.
 */
void Ut_Usart_Init_FlowControlPins_GpioConfigured( void )
{
    static gpio_Config_t expectedCts;
    static gpio_Config_t expectedRts;
    usart_BusConfig_t    config = UtUsart_Get_BusConfig();

    expectedCts                = (gpio_Config_t){ 0 };
    expectedCts.PortId         = GPIO_PORT_A;
    expectedCts.PinId          = GPIO_PIN_ID_11;
    expectedCts.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expectedCts.PinPull        = GPIO_PIN_PULL_NONE;
    expectedCts.PinSpeed       = GPIO_PIN_SPEED_MEDIUM;
    expectedCts.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expectedCts.PinAltFunction = GPIO_ALT_FUNC_1;

    expectedRts                = (gpio_Config_t){ 0 };
    expectedRts.PortId         = GPIO_PORT_A;
    expectedRts.PinId          = GPIO_PIN_ID_12;
    expectedRts.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expectedRts.PinPull        = GPIO_PIN_PULL_NONE;
    expectedRts.PinSpeed       = GPIO_PIN_SPEED_MEDIUM;
    expectedRts.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expectedRts.PinAltFunction = GPIO_ALT_FUNC_1;

    config.BusCtsPin = USART_CTS_PIN_BUS1_PA11;
    config.BusRtsPin = USART_RTS_PIN_BUS1_PA12;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAndReturn( &expectedCts, GPIO_REQUEST_OK );
    Gpio_Init_ExpectAndReturn( &expectedRts, GPIO_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );
}


/**
 * \brief   Usart_Init() ignores the CTS and RTS pins of another peripheral.
 *
 * \details Initializes USART1 with the CTS pin PA0 and the RTS pin PA1 of USART2.
 *
 * \par Expected results
 * - Gpio_Init() not called (the mock would report an unexpected call).
 * - USART_REQUEST_OK.
 */
void Ut_Usart_Init_FlowControlPinsOfOtherPeriph_GpioNotConfigured( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.BusCtsPin = USART_CTS_PIN_BUS2_PA0;
    config.BusRtsPin = USART_RTS_PIN_BUS2_PA1;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );
}


/**
 * \brief   Usart_Init() reports GPIO error of the flow control pins.
 *
 * \details Gpio_Init() mock returns error for the CTS pin, then for the RTS pin.
 *
 * \par Expected results
 * - CTS pin error: USART_REQUEST_ERROR, RTS pin and peripheral reset not processed, peripheral not enabled.
 * - RTS pin error: USART_REQUEST_ERROR, peripheral reset not processed, peripheral not enabled.
 */
void Ut_Usart_Init_FlowControlPinGpioError_ReturnsErrorPeripheralNotEnabled( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.BusCtsPin = USART_CTS_PIN_BUS1_PA11;
    config.BusRtsPin = USART_RTS_PIN_BUS1_PA12;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );

    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Init() configures all frame and line options.
 *
 * \details Initializes USART1 with half-duplex, odd parity, 9 data bits, 2 stop bits,
 *          driver enable active low and receive timeout 100 bits.
 *
 * \par Expected results
 * - CR3: HDSEL, DEM and DEP set.
 * - CR1: PCE and PS set, M = 9 data bits.
 * - CR2: STOP = 2 stop bits, RTOEN set, RTOR.RTO = 100.
 */
void Ut_Usart_Init_HalfDuplexParityDriverEnable_RegistersConfigured( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.HalfDuplex           = USART_HALF_DUPLEX_ACTIVE;
    config.Parity               = USART_PARITY_ODD;
    config.DataWidth            = USART_DATA_WIDTH_9;
    config.StopBits             = USART_STOP_BITS_2;
    config.DriverEnableMode     = USART_DE_ENABLED;
    config.DriverEnablePolarity = USART_DE_ACTIVE_LOW;
    config.RxTimeoutValue       = UT_USART_RTO_BITS;

    UtUsart_Init( &config );

    TEST_ASSERT_EQUAL_HEX32( USART_CR3_HDSEL, UT_USART_REG->CR3 & USART_CR3_HDSEL );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_DEM | USART_CR3_DEP, UT_USART_REG->CR3 & ( USART_CR3_DEM | USART_CR3_DEP ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_PCE | USART_CR1_PS, UT_USART_REG->CR1 & ( USART_CR1_PCE | USART_CR1_PS ) );
    TEST_ASSERT_EQUAL_HEX32( LL_USART_DATAWIDTH_9B, UT_USART_REG->CR1 & USART_CR1_M );
    TEST_ASSERT_EQUAL_HEX32( LL_USART_STOPBITS_2, UT_USART_REG->CR2 & USART_CR2_STOP );
    TEST_ASSERT_EQUAL_HEX32( USART_CR2_RTOEN, UT_USART_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_RTO_BITS, UT_USART_REG->RTOR & USART_RTOR_RTO );
}

/* =========================== DEINITIALIZATION ============================= */

/**
 * \brief   Usart_Deinit() disables interrupts, resets the peripheral and disables
 *          its clock.
 *
 * \details Initializes USART1 and deinitializes it.
 *
 * \par Expected results
 * - NVIC line disabled, peripheral reset activated and released, clock disabled.
 * - USART_REQUEST_OK, peripheral is not enabled (CR1.UE = 0).
 */
void Ut_Usart_Deinit_InitializedBus_PeripheralResetAndClockDisabled( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    UtUsart_Init( &config );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_OK );
    Rcc_Set_ResetActive_StopIgnore();
    Rcc_Set_ResetInactive_StopIgnore();
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Deinit() rejects peripheral out of range.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR.
 */
void Ut_Usart_Deinit_InvalidPeriph_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Deinit( USART_BUS_CNT ) );
}

/* =========================== PERIPHERAL STATE ============================= */

/**
 * \brief   Peripheral is enabled, disabled and the state is reported.
 *
 * \details Enables USART1, reads the state, disables USART1 and reads the state.
 *
 * \par Expected results
 * - CR1.UE set, state USART_FLAG_ACTIVE.
 * - CR1.UE cleared, state USART_FLAG_INACTIVE.
 */
void Ut_Usart_Set_PeriphActive_PeripheralEnabledAndReported( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_PeriphActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_UE, UT_USART_REG->CR1 & USART_CR1_UE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PeriphState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_PeriphInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PeriphState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_INACTIVE, state );
}


/**
 * \brief   Peripheral state functions reject invalid arguments.
 *
 * \details Calls enable, disable and state functions with peripheral out of range and
 *          state getter with USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases.
 */
void Ut_Usart_Set_PeriphActive_InvalidArgs_ReturnsError( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_PeriphActive( USART_BUS_CNT ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_PeriphInactive( USART_BUS_CNT ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_PeriphState( USART_BUS_CNT, &state ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_PeriphState( UT_USART_BUS, USART_NULL_PTR ) );
}

/* ============================== BAUD RATE ================================= */

/**
 * \brief   Baud rate with oversampling 16 is calculated and read back.
 *
 * \details Kernel clock 48 MHz, oversampling 16. Sets 115200 Bd and reads it back.
 *
 * \par Expected results
 * - PRESC = /1, BRR = 417 +- 1 (48 MHz / 115200).
 * - Baud rate reads back 115200 Bd +- 1 %.
 */
void Ut_Usart_Set_Baudrate_Oversampling16_PrescalerOneAndBrr( void )
{
    usart_Baudrate_t baudrate = 0u;

    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_BAUDRATE ) );

    TEST_ASSERT_EQUAL_HEX32( LL_USART_PRESCALER_DIV1, UT_USART_REG->PRESC );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_115200, UT_USART_REG->BRR );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( UT_USART_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BAUDRATE / UT_USART_PERCENT_DIVIDER, UT_USART_BAUDRATE, baudrate );
}


/**
 * \brief   Baud rate with oversampling 8 keeps USARTDIV at least 16.
 *
 * \details Kernel clock 48 MHz, oversampling 8. Sets 115200 Bd.
 *
 * \par Expected results
 * - BRR[15:4] >= 1 (USARTDIV >= 16 - reference manual requirement).
 */
void Ut_Usart_Set_Baudrate_Oversampling8_UsartDivAtLeast16( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_8 ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_BAUDRATE ) );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( UT_USART_BRR_MANTISSA_MIN, UT_USART_REG->BRR & UT_USART_BRR_MANTISSA_MASK );
}


/**
 * \brief   Usart_Set_Baudrate() rejects peripheral out of range.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, no RCC call (strict mock).
 */
void Ut_Usart_Set_Baudrate_InvalidPeriph_ReturnsErrorWithoutAccess( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Baudrate( USART_BUS_CNT, UT_USART_BAUDRATE ) );
}


/**
 * \brief   Usart_Set_Baudrate() rejects baud rate 0.
 *
 * \details PRESC preset to 5, sets baud rate 0.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, PRESC unchanged.
 */
void Ut_Usart_Set_Baudrate_ZeroBaudrate_ReturnsErrorWithoutWrite( void )
{
    UT_USART_REG->PRESC = UT_USART_PRESC_PRESET;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Baudrate( UT_USART_BUS, 0u ) );

    TEST_ASSERT_EQUAL_HEX32( UT_USART_PRESC_PRESET, UT_USART_REG->PRESC );
}


/**
 * \brief   Low baud rate selects prescaler to keep BRR in range.
 *
 * \details Kernel clock 48 MHz, oversampling 16. Sets 600 Bd (divider 80000 above
 *          16-bit BRR) and reads it back.
 *
 * \par Expected results
 * - PRESC = /2, BRR = 40000 +- 1.
 * - Baud rate reads back 600 Bd +- 1 %.
 */
void Ut_Usart_Set_Baudrate_LowBaudrate_PrescalerKeepsDividerInRange( void )
{
    usart_Baudrate_t baudrate = 0u;

    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_LOW_BAUDRATE ) );

    TEST_ASSERT_EQUAL_HEX32( LL_USART_PRESCALER_DIV2, UT_USART_REG->PRESC );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_LOW_PRESC2, UT_USART_REG->BRR );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Baudrate( UT_USART_BUS, &baudrate ) );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_LOW_BAUDRATE / UT_USART_PERCENT_DIVIDER, UT_USART_LOW_BAUDRATE, baudrate );
}


/**
 * \brief   Usart_Set_Baudrate() rejects baud rate above maximum.
 *
 * \details Kernel clock 48 MHz, oversampling 16 (maximum 3 MBd), PRESC and BRR preset.
 *          Sets 5 MBd.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, PRESC and BRR unchanged.
 */
void Ut_Usart_Set_Baudrate_UnreachableBaudrate_ReturnsErrorWithoutWrite( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );

    UT_USART_REG->PRESC = UT_USART_PRESC_PRESET;
    UT_USART_REG->BRR   = UT_USART_BRR_PRESET;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_UNREACHABLE_BAUDRATE ) );

    TEST_ASSERT_EQUAL_HEX32( UT_USART_PRESC_PRESET, UT_USART_REG->PRESC );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_BRR_PRESET, UT_USART_REG->BRR );
}


/**
 * \brief   Baud rate of enabled peripheral is written and peripheral stays enabled.
 *
 * \details CR1.UE and PRESC preset, sets 115200 Bd (PRESC / BRR are writable only
 *          with disabled peripheral).
 *
 * \par Expected results
 * - USART_REQUEST_OK, PRESC = /1, BRR = 417 +- 1.
 * - Peripheral is enabled again (CR1.UE set).
 */
void Ut_Usart_Set_Baudrate_EnabledPeripheral_ConfiguredAndEnabledAgain( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    UT_USART_REG->CR1   = USART_CR1_UE;
    UT_USART_REG->PRESC = UT_USART_PRESC_PRESET;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_BAUDRATE ) );

    TEST_ASSERT_EQUAL_HEX32( LL_USART_PRESCALER_DIV1, UT_USART_REG->PRESC );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_115200, UT_USART_REG->BRR );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_UE, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Get_Baudrate() rejects invalid arguments.
 *
 * \details Calls the function with peripheral out of range and with USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in both cases.
 */
void Ut_Usart_Get_Baudrate_InvalidArgs_ReturnsError( void )
{
    usart_Baudrate_t baudrate = 0u;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Baudrate( USART_BUS_CNT, &baudrate ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Baudrate( UT_USART_BUS, USART_NULL_PTR ) );
}

/* ============================ FRAME FORMAT ================================ */

/**
 * \brief   All data widths are written and read back.
 *
 * \details Sets data width 7, 8 and 9 bits and reads it back.
 *
 * \par Expected results
 * - CR1.M corresponds to the width, width reads back.
 */
void Ut_Usart_Set_DataWidth_AllWidths_RegisterAndReadBack( void )
{
    const usart_DataWidth_t widths[] = { USART_DATA_WIDTH_7, USART_DATA_WIDTH_8, USART_DATA_WIDTH_9 };
    usart_DataWidth_t       width    = USART_DATA_WIDTH_8;

    for( uint32_t idx = 0u; ( sizeof( widths ) / sizeof( widths[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataWidth( UT_USART_BUS, widths[ idx ] ) );
        TEST_ASSERT_EQUAL_HEX32( widths[ idx ], UT_USART_REG->CR1 & USART_CR1_M );

        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DataWidth( UT_USART_BUS, &width ) );
        TEST_ASSERT_EQUAL( widths[ idx ], width );
    }
}


/**
 * \brief   All stop bit options are written and read back.
 *
 * \details Sets 0.5, 1, 1.5 and 2 stop bits and reads them back.
 *
 * \par Expected results
 * - CR2.STOP corresponds to the option, option reads back.
 */
void Ut_Usart_Set_StopBits_AllOptions_RegisterAndReadBack( void )
{
    const usart_StopBits_t stopBits[] = { USART_STOP_BITS_0_5,
                                          USART_STOP_BITS_1,
                                          USART_STOP_BITS_1_5,
                                          USART_STOP_BITS_2 };
    usart_StopBits_t       stop       = USART_STOP_BITS_1;

    for( uint32_t idx = 0u; ( sizeof( stopBits ) / sizeof( stopBits[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_StopBits( UT_USART_BUS, stopBits[ idx ] ) );
        TEST_ASSERT_EQUAL_HEX32( stopBits[ idx ], UT_USART_REG->CR2 & USART_CR2_STOP );

        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( UT_USART_BUS, &stop ) );
        TEST_ASSERT_EQUAL( stopBits[ idx ], stop );
    }
}


/**
 * \brief   All parity options are written and read back.
 *
 * \details Sets no, even and odd parity and reads it back.
 *
 * \par Expected results
 * - CR1.PCE / PS correspond to the option, option reads back.
 */
void Ut_Usart_Set_Parity_AllOptions_RegisterAndReadBack( void )
{
    const usart_Parity_t parities[] = { USART_PARITY_NONE, USART_PARITY_EVEN, USART_PARITY_ODD };
    usart_Parity_t       parity     = USART_PARITY_NONE;

    for( uint32_t idx = 0u; ( sizeof( parities ) / sizeof( parities[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Parity( UT_USART_BUS, parities[ idx ] ) );
        TEST_ASSERT_EQUAL_HEX32( parities[ idx ], UT_USART_REG->CR1 & ( USART_CR1_PCE | USART_CR1_PS ) );

        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Parity( UT_USART_BUS, &parity ) );
        TEST_ASSERT_EQUAL( parities[ idx ], parity );
    }
}


/**
 * \brief   Data width of enabled peripheral is written and peripheral stays enabled.
 *
 * \details CR1.UE preset, sets 9 data bits.
 *
 * \par Expected results
 * - USART_REQUEST_OK, CR1.M = 9 data bits, CR1.UE set.
 */
void Ut_Usart_Set_DataWidth_EnabledPeripheral_StaysEnabled( void )
{
    UT_USART_REG->CR1 = USART_CR1_UE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataWidth( UT_USART_BUS, USART_DATA_WIDTH_9 ) );

    TEST_ASSERT_EQUAL_HEX32( USART_CR1_UE, UT_USART_REG->CR1 & USART_CR1_UE );
    TEST_ASSERT_EQUAL_HEX32( LL_USART_DATAWIDTH_9B, UT_USART_REG->CR1 & USART_CR1_M );
}


/**
 * \brief   Frame format functions reject invalid arguments.
 *
 * \details Calls data width, stop bits and parity setters / getters with peripheral
 *          out of range and data width getter with USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases.
 */
void Ut_Usart_Set_FrameFormat_InvalidPeriph_ReturnsError( void )
{
    usart_DataWidth_t width  = USART_DATA_WIDTH_8;
    usart_StopBits_t  stop   = USART_STOP_BITS_1;
    usart_Parity_t    parity = USART_PARITY_NONE;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataWidth( USART_BUS_CNT, USART_DATA_WIDTH_8 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_StopBits( USART_BUS_CNT, USART_STOP_BITS_1 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Parity( USART_BUS_CNT, USART_PARITY_NONE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DataWidth( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_StopBits( USART_BUS_CNT, &stop ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Parity( USART_BUS_CNT, &parity ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DataWidth( USART_BUS_CNT, &width ) );
}

/* ======================= TRANSFER MODE / FEATURES ========================= */

/**
 * \brief   All transfer modes are written and read back.
 *
 * \details Sets transfer mode none, RX, TX and TX + RX and reads it back.
 *
 * \par Expected results
 * - CR1.TE / RE correspond to the mode, mode reads back.
 */
void Ut_Usart_Set_TransferMode_AllModes_RegisterAndReadBack( void )
{
    const usart_TransferMode_t modes[] = { USART_TRANSFER_MODE_NONE,
                                           USART_TRANSFER_MODE_RX,
                                           USART_TRANSFER_MODE_TX,
                                           USART_TRANSFER_MODE_TX_RX };
    usart_TransferMode_t       mode    = USART_TRANSFER_MODE_NONE;

    for( uint32_t idx = 0u; ( sizeof( modes ) / sizeof( modes[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TransferMode( UT_USART_BUS, modes[ idx ] ) );
        TEST_ASSERT_EQUAL_HEX32( modes[ idx ], UT_USART_REG->CR1 & ( USART_CR1_TE | USART_CR1_RE ) );

        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TransferMode( UT_USART_BUS, &mode ) );
        TEST_ASSERT_EQUAL( modes[ idx ], mode );
    }
}


/**
 * \brief   RTS / CTS flow control is written and read back.
 *
 * \details Sets flow control RTS + CTS and reads it back.
 *
 * \par Expected results
 * - CR3.RTSE and CTSE set, flow control reads back RTS + CTS.
 */
void Ut_Usart_Set_FlowControl_RtsCts_RegisterAndReadBack( void )
{
    usart_FlowControl_t flowControl = USART_FLOW_CONTROL_NONE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_FlowControl( UT_USART_BUS, USART_FLOW_CONTROL_RTS_CTS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_RTSE | USART_CR3_CTSE, UT_USART_REG->CR3 & ( USART_CR3_RTSE | USART_CR3_CTSE ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_FlowControl( UT_USART_BUS, &flowControl ) );
    TEST_ASSERT_EQUAL( USART_FLOW_CONTROL_RTS_CTS, flowControl );
}


/**
 * \brief   Driver enable state and polarity are written and read back.
 *
 * \details Enables driver enable with active low polarity, reads both back, then
 *          disables driver enable.
 *
 * \par Expected results
 * - CR3.DEM and DEP set, state enabled and polarity active low read back.
 * - CR3.DEM cleared after disabling.
 */
void Ut_Usart_Set_DriverEnable_StateAndPolarity_RegisterAndReadBack( void )
{
    usart_DeFeatureState_t deState    = USART_DE_DISABLED;
    usart_DePolarity_t     dePolarity = USART_DE_ACTIVE_HIGH;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DriverEnableState( UT_USART_BUS, USART_DE_ENABLED ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DriverEnablePolarity( UT_USART_BUS, USART_DE_ACTIVE_LOW ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_DEM | USART_CR3_DEP, UT_USART_REG->CR3 & ( USART_CR3_DEM | USART_CR3_DEP ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DriverEnableState( UT_USART_BUS, &deState ) );
    TEST_ASSERT_EQUAL( USART_DE_ENABLED, deState );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DriverEnablePolarity( UT_USART_BUS, &dePolarity ) );
    TEST_ASSERT_EQUAL( USART_DE_ACTIVE_LOW, dePolarity );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DriverEnableState( UT_USART_BUS, USART_DE_DISABLED ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_DEM );
}


/**
 * \brief   Both oversampling options are written and read back.
 *
 * \details Sets oversampling 8 and 16 and reads it back.
 *
 * \par Expected results
 * - Oversampling 8: CR1.OVER8 set, reads back 8.
 * - Oversampling 16: CR1.OVER8 cleared, reads back 16.
 */
void Ut_Usart_Set_Oversampling_Both_RegisterAndReadBack( void )
{
    usart_Oversampling_t oversampling = USART_OVERSAMPLING_16;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_8 ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_OVER8, UT_USART_REG->CR1 & USART_CR1_OVER8 );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Oversampling( UT_USART_BUS, &oversampling ) );
    TEST_ASSERT_EQUAL( USART_OVERSAMPLING_8, oversampling );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_OVER8 );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_Oversampling( UT_USART_BUS, &oversampling ) );
    TEST_ASSERT_EQUAL( USART_OVERSAMPLING_16, oversampling );
}


/**
 * \brief   Half-duplex mode is enabled and disabled.
 *
 * \details Activates and deactivates half-duplex mode.
 *
 * \par Expected results
 * - CR3.HDSEL set, then cleared.
 */
void Ut_Usart_Set_HalfDuplexState_ActiveInactive_Register( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_HalfDuplexState( UT_USART_BUS, USART_HALF_DUPLEX_ACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_HDSEL, UT_USART_REG->CR3 & USART_CR3_HDSEL );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_HalfDuplexState( UT_USART_BUS, USART_HALF_DUPLEX_INACTIVE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_HDSEL );
}


/**
 * \brief   Half-duplex state is read from HDSEL independently of oversampling.
 *
 * \details CR1 = 0 (oversampling 16), CR3.HDSEL set. Reads half-duplex state.
 *
 * \par Expected results
 * - USART_REQUEST_OK, state USART_HALF_DUPLEX_ACTIVE.
 */
void Ut_Usart_Get_HalfDuplexState_Oversampling16HalfDuplex_ReturnsActive( void )
{
    usart_HalfDuplex_t halfDuplex = USART_HALF_DUPLEX_INACTIVE;

    UT_USART_REG->CR1 = 0u;                 /* Oversampling 16 */
    UT_USART_REG->CR3 = USART_CR3_HDSEL;    /* Half-duplex */

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_HalfDuplexState( UT_USART_BUS, &halfDuplex ) );
    TEST_ASSERT_EQUAL( USART_HALF_DUPLEX_ACTIVE, halfDuplex );
}


/**
 * \brief   Receive timeout is enabled with value and disabled.
 *
 * \details Activates receive timeout 0x1234 bits, reads the state, deactivates it and
 *          reads the state.
 *
 * \par Expected results
 * - CR2.RTOEN set, RTOR.RTO = 0x1234, state active.
 * - CR2.RTOEN cleared, state inactive.
 */
void Ut_Usart_Set_RxTimeoutActive_ValueEnabledAndReadBack( void )
{
    usart_FlagState_t rtoState = USART_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutActive( UT_USART_BUS, UT_USART_RTO_READBACK_BITS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR2_RTOEN, UT_USART_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_RTO_READBACK_BITS, UT_USART_REG->RTOR & USART_RTOR_RTO );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxTimeoutState( UT_USART_BUS, &rtoState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, rtoState );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxTimeoutState( UT_USART_BUS, &rtoState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_INACTIVE, rtoState );
}


/**
 * \brief   Receive timeout rejects value above 24-bit range.
 *
 * \details Activates receive timeout with value RTO mask + 1.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, CR2.RTOEN and RTOR stay 0.
 */
void Ut_Usart_Set_RxTimeoutActive_ValueAboveRange_ReturnsErrorWithoutWrite( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutActive( UT_USART_BUS, USART_RTOR_RTO + 1u ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->RTOR );
}


/**
 * \brief   Inverted pin levels are written and read back.
 *
 * \details Sets inverted RX and TX pin levels and reads them back.
 *
 * \par Expected results
 * - CR2.RXINV and TXINV set, both levels read back inverted.
 */
void Ut_Usart_Set_PinLevels_Inverted_RegisterAndReadBack( void )
{
    usart_RxPinLevel_t rxLevel = USART_RX_PIN_STANDARD;
    usart_TxPinLevel_t txLevel = USART_TX_PIN_STANDARD;

    const uint32_t invBits = USART_CR2_RXINV | USART_CR2_TXINV;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK,
                       Usart_Set_PinLevels( UT_USART_BUS, USART_RX_PIN_INVERTED, USART_TX_PIN_INVERTED ) );
    TEST_ASSERT_EQUAL_HEX32( invBits, UT_USART_REG->CR2 & invBits );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_PinLevels( UT_USART_BUS, &rxLevel, &txLevel ) );
    TEST_ASSERT_EQUAL( USART_RX_PIN_INVERTED, rxLevel );
    TEST_ASSERT_EQUAL( USART_TX_PIN_INVERTED, txLevel );
}

/* ======================= DATA REGISTERS / ADDRESSES ======================= */

/**
 * \brief   Usart_SendData() writes byte to transmit data register.
 *
 * \details Sends 0xA5 by USART1, then 0x5A by peripheral out of range.
 *
 * \par Expected results
 * - TDR = 0xA5, invalid peripheral is ignored (TDR unchanged).
 */
void Ut_Usart_SendData_ByteWrittenToTdr( void )
{
    Usart_SendData( UT_USART_BUS, UT_USART_TX_BYTE );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_TX_BYTE, UT_USART_REG->TDR );

    /* Invalid peripheral is ignored */
    Usart_SendData( USART_BUS_CNT, UT_USART_TX_BYTE_IGNORED );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_TX_BYTE, UT_USART_REG->TDR );
}


/**
 * \brief   Usart_ReadData() reads byte from receive data register.
 *
 * \details RDR = 0x13C, reads data of USART1 and of peripheral out of range.
 *
 * \par Expected results
 * - USART1: 0x3C (lower 8 bits).
 * - Invalid peripheral: 0x00.
 */
void Ut_Usart_ReadData_ByteReadFromRdr( void )
{
    UT_USART_REG->RDR = UT_USART_RDR_9BIT;

    TEST_ASSERT_EQUAL_HEX8( UT_USART_RDR_BYTE, Usart_ReadData( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX8( 0u, Usart_ReadData( USART_BUS_CNT ) );
}


/**
 * \brief   Data register addresses are returned for DMA.
 *
 * \details Reads TX and RX register address of USART1, then calls the getters with
 *          peripheral out of range and with USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - TX address = &TDR, RX address = &RDR.
 * - Invalid arguments: USART_REQUEST_ERROR.
 */
void Ut_Usart_Get_RegisterAddr_TdrAndRdrAddresses( void )
{
    usart_RxRegAddr_t regAddr = 0u;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxRegisterAddr( UT_USART_BUS, &regAddr ) );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_USART_REG->TDR, regAddr );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxRegisterAddr( UT_USART_BUS, &regAddr ) );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_USART_REG->RDR, regAddr );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TxRegisterAddr( USART_BUS_CNT, &regAddr ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxRegisterAddr( UT_USART_BUS, USART_NULL_PTR ) );
}

/* ====================== INTERRUPTS / DMA REQUESTS ========================= */

/**
 * \brief   Usart_Set_IrqPriority() forwards priority to NVIC.
 *
 * \details Sets priority 2 (NVIC OK), 99 (NVIC error) and priority of peripheral out
 *          of range.
 *
 * \par Expected results
 * - Priority 2: Nvic_Set_PeriphIrq_Prio() called for USART1 line, USART_REQUEST_OK.
 * - Priority 99: NVIC error returned as USART_REQUEST_ERROR.
 * - Invalid peripheral: USART_REQUEST_ERROR without NVIC call.
 */
void Ut_Usart_Set_IrqPriority_ForwardedToNvic( void )
{
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_USART_NVIC, UT_USART_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_IrqPriority( UT_USART_BUS, UT_USART_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_USART_NVIC, UT_USART_PRIO_REFUSED, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_IrqPriority( UT_USART_BUS, UT_USART_PRIO_REFUSED ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_IrqPriority( USART_BUS_CNT, UT_USART_PRIO ) );
}


/**
 * \brief   Usart_Get_IrqPriority() reads priority from NVIC.
 *
 * \details NVIC mock returns priority 6, then the getter is called with USART_NULL_PTR pointer.
 *
 * \par Expected results
 * - USART_REQUEST_OK, priority 6.
 * - USART_NULL_PTR pointer: USART_REQUEST_ERROR.
 */
void Ut_Usart_Get_IrqPriority_ReadFromNvic( void )
{
    static nvic_IrqPrio_t prio = UT_USART_PRIO;
    usart_IrqPrio_t       read = 0u;

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( UT_USART_NVIC, USART_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &prio );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_IrqPriority( UT_USART_BUS, &read ) );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_PRIO, read );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_IrqPriority( UT_USART_BUS, USART_NULL_PTR ) );
}


/**
 * \brief   Interrupts of the USART are enabled and disabled in NVIC.
 *
 * \details Activates and deactivates interrupts of USART1.
 *
 * \par Expected results
 * - Activation: ISR registered in NVIC, NVIC line enabled, USART_REQUEST_OK.
 * - Deactivation: NVIC line disabled, USART_REQUEST_OK.
 */
void Ut_Usart_Set_InterruptsActive_HandlerRegisteredAndLineEnabled( void )
{
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsActive( UT_USART_BUS ) );
    TEST_ASSERT_NOT_NULL( utUsart_Isr );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsInactive( UT_USART_BUS ) );
}


/**
 * \brief   NVIC error of interrupt activation is reported.
 *
 * \details NVIC mock returns error on line enabling.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR.
 */
void Ut_Usart_Set_InterruptsActive_NvicError_ReturnsError( void )
{
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_InterruptsActive( UT_USART_BUS ) );
}


/**
 * \brief   DMA TX and RX requests are enabled, reported and disabled.
 *
 * \details Activates TX and RX DMA requests, reads their states and deactivates them.
 *
 * \par Expected results
 * - CR3.DMAT and DMAR set, both states active.
 * - CR3.DMAT and DMAR cleared after deactivation.
 */
void Ut_Usart_Set_DmaRequests_TxRx_RegisterAndState( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DmaTxRequestActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DmaRxRequestActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_DMAT | USART_CR3_DMAR, UT_USART_REG->CR3 & ( USART_CR3_DMAT | USART_CR3_DMAR ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DmaTxReqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DmaRxReqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DmaTxRequestInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DmaRxRequestInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & ( USART_CR3_DMAT | USART_CR3_DMAR ) );
}


/**
 * \brief   RX not empty interrupt is enabled, reported and disabled.
 *
 * \details Activates RXNE interrupt, reads its state and deactivates it.
 *
 * \par Expected results
 * - ISR registered and NVIC line enabled, CR1.RXNEIE set, state active.
 * - CR1.RXNEIE cleared after deactivation.
 */
void Ut_Usart_Set_RxNotEmptyIrqActive_EnableBitAndNvicLine( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxNotEmptyIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_RXNEIE_RXFNEIE, UT_USART_REG->CR1 & USART_CR1_RXNEIE_RXFNEIE );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxNotEmptyIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxNotEmptyIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_RXNEIE_RXFNEIE );
}


/**
 * \brief   TX empty and TX complete interrupts are enabled, reported and disabled.
 *
 * \details Activates TXE and TC interrupts, reads their states and deactivates them.
 *
 * \par Expected results
 * - CR1.TXEIE and TCIE set, both states active.
 * - CR1.TXEIE and TCIE cleared after deactivation.
 */
void Ut_Usart_Set_TxIrqs_TxEmptyAndComplete_EnableBits( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxEmptyIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxCompleteIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE,
                             UT_USART_REG->CR1 & ( USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxEmptyIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxCompleteIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxEmptyIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxCompleteIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & ( USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE ) );
}


/**
 * \brief   Idle, receive timeout and error interrupts are enabled, reported and
 *          disabled.
 *
 * \details Activates IDLE, RTO and error interrupts, reads their states and
 *          deactivates them.
 *
 * \par Expected results
 * - CR1.IDLEIE, CR1.RTOIE and CR3.EIE set, all states active.
 * - All enable bits cleared after deactivation.
 */
void Ut_Usart_Set_RxEventIrqs_IdleTimeoutError_EnableBits( void )
{
    usart_FlagState_t state = USART_FLAG_INACTIVE;

    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_IdleIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_ErrorIrqActive( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_HEX32( USART_CR1_IDLEIE | USART_CR1_RTOIE,
                             UT_USART_REG->CR1 & ( USART_CR1_IDLEIE | USART_CR1_RTOIE ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_EIE, UT_USART_REG->CR3 & USART_CR3_EIE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_IdleIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxTimeoutIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_ErrorIrqState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FLAG_ACTIVE, state );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_IdleIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_ErrorIrqInactive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & ( USART_CR1_IDLEIE | USART_CR1_RTOIE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_EIE );
}

/* ============================ DATA HANDLING =============================== */

/**
 * \brief   Usart_Set_DataConfig() rejects invalid configurations.
 *
 * \details Calls the function with USART_NULL_PTR configuration, peripheral out of range, USART_NULL_PTR
 *          RX buffer, RX buffer size 0, TX mode out of range and RX buffer mode out
 *          of range.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases, no NVIC / DMA call (strict mocks).
 */
void Ut_Usart_Set_DataConfig_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( USART_BUS_CNT, &dataConfig ) );

    dataConfig.RxBuffer = USART_NULL_PTR;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, 0u );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    dataConfig.TxMode = USART_XFER_MODE_CNT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    dataConfig.RxBufferMode = USART_BUFFER_MODE_CNT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
}


/**
 * \brief   Usart_Set_DataConfig() rejects timeout end mode without receive timeout.
 *
 * \details RX end mode timeout, receive timeout of the peripheral is not enabled.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR.
 */
void Ut_Usart_Set_DataConfig_TimeoutEndWithoutRto_ReturnsError( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    dataConfig.RxEndMode = USART_RX_END_TIMEOUT;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
}


/**
 * \brief   Usart_Set_DataConfig() rejects invalid DMA channels.
 *
 * \details DMA mode with the same TX and RX channel, then with TX channel out of range.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in both cases.
 */
void Ut_Usart_Set_DataConfig_DmaSameChannel_ReturnsError( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    dataConfig.RxDmaChannelId = dataConfig.TxDmaChannelId;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    dataConfig.TxDmaChannelId = USART_DMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
}


/**
 * \brief   Usart_Set_DataConfig() in interrupt mode configures NVIC.
 *
 * \details Sets data handling in interrupt mode (RX buffer 8 bytes, priority 6) and
 *          reads the configuration back.
 *
 * \par Expected results
 * - NVIC priority 6 set, ISR registered, NVIC line enabled, USART_REQUEST_OK.
 * - Configuration reads back interrupt TX mode and the RX buffer.
 */
void Ut_Usart_Set_DataConfig_IsrMode_PriorityAndInterruptConfigured( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    usart_DataConfig_t readConfig;

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_USART_NVIC, UT_USART_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_USART_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_NOT_NULL( utUsart_Isr );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DataConfig( UT_USART_BUS, &readConfig ) );
    TEST_ASSERT_EQUAL( USART_XFER_MODE_ISR, readConfig.TxMode );
    TEST_ASSERT_EQUAL_PTR( utUsart_RxBuf, readConfig.RxBuffer );
}


/**
 * \brief   Usart_Get_DataConfig() reports not configured data handling.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR.
 */
void Ut_Usart_Get_DataConfig_NotInitialized_ReturnsError( void )
{
    usart_DataConfig_t readConfig;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DataConfig( UT_USART_BUS, &readConfig ) );
}


/**
 * \brief   Transmission / reception start rejects invalid state and arguments.
 *
 * \details Without data handling configuration starts transmission (valid data, USART_NULL_PTR
 *          data, size 0, peripheral out of range) and reception.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases.
 */
void Ut_Usart_Set_TxStart_InvalidArgsOrNotInitialized_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SIZE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( UT_USART_BUS, USART_NULL_PTR, UT_USART_TX_SIZE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, 0u ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( USART_BUS_CNT, utUsart_TxBuf, UT_USART_TX_SIZE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxStart( UT_USART_BUS ) );
}

/* ---------------------------- Interrupt mode ------------------------------ */

/**
 * \brief   Transmission in interrupt mode writes bytes and calls complete callback.
 *
 * \details
 * 1. Starts transmission of 2 bytes, reads TX state, starts second transmission.
 * 2. Calls ISR with TXE 2x.
 * 3. Calls ISR with TXE (all bytes written).
 * 4. Calls ISR with TC.
 *
 * \par Expected results
 * 1. CR1.TXEIE set, TX state active, second start: USART_REQUEST_ERROR.
 * 2. TDR = 0x11, then 0x22.
 * 3. TXE interrupt disabled, TC interrupt enabled, no complete callback yet.
 * 4. ICR.TCCF written, TC interrupt disabled, complete callback 1x, TX state inactive.
 */
void Ut_Usart_Isr_Transmission_BytesWrittenAndCompleteCallback( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    usart_FunctionState_t txState    = USART_FUNCTION_INACTIVE;

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SHORT ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_TXEIE_TXFNFIE, UT_USART_REG->CR1 & USART_CR1_TXEIE_TXFNFIE );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( UT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_ACTIVE, txState );

    /* Second transmission while the first one is running */
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SHORT ) );

    UtUsart_Call_Isr( USART_ISR_TXE_TXFNF );
    TEST_ASSERT_EQUAL_HEX32( utUsart_TxBuf[ 0u ], UT_USART_REG->TDR );
    UtUsart_Call_Isr( USART_ISR_TXE_TXFNF );
    TEST_ASSERT_EQUAL_HEX32( utUsart_TxBuf[ 1u ], UT_USART_REG->TDR );

    /* All bytes written - TXE interrupt replaced by TC interrupt */
    UtUsart_Call_Isr( USART_ISR_TXE_TXFNF );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_TXEIE_TXFNFIE );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_TCIE, UT_USART_REG->CR1 & USART_CR1_TCIE );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_TxCompleteCnt );

    UtUsart_Call_Isr( USART_ISR_TC );
    TEST_ASSERT_EQUAL_HEX32( USART_ICR_TCCF, UT_USART_REG->ICR & USART_ICR_TCCF );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_TCIE );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_TxCompleteCnt );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( UT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, txState );
}


/**
 * \brief   Reception in interrupt mode fills one-shot buffer.
 *
 * \details Interrupt mode, one-shot RX buffer of 4 bytes. Starts reception and calls
 *          ISR with RXNE for 4 bytes 0xA0 - 0xA3.
 *
 * \par Expected results
 * - After start: CR1.RXNEIE, CR1.PEIE and CR3.EIE set.
 * - After 2nd byte: half callback 1x, RX count 2.
 * - Complete callback 1x, buffer contains 0xA0 ... 0xA3.
 * - Reception stopped (RX state inactive, RXNE interrupt disabled).
 */
void Ut_Usart_Isr_Reception_BufferFilledHalfAndCompleteCallbacks( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SMALL_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_INACTIVE;
    usart_RxDataCnt_t     rxCnt      = 0u;
    const uint32_t        rxIrqBits  = USART_CR1_RXNEIE_RXFNEIE | USART_CR1_PEIE;

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( rxIrqBits, UT_USART_REG->CR1 & rxIrqBits );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_EIE, UT_USART_REG->CR3 & USART_CR3_EIE );

    for( uint32_t byteIdx = 0u; UT_USART_RX_SMALL_SIZE > byteIdx; byteIdx++ )
    {
        UT_USART_REG->RDR = UT_USART_RX_PATTERN + byteIdx;
        UtUsart_Call_Isr( USART_ISR_RXNE_RXFNE );

        if( ( UT_USART_RX_SMALL_HALF - 1u ) == byteIdx )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxHalfCnt );
            TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxCount( UT_USART_BUS, &rxCnt ) );
            TEST_ASSERT_EQUAL_UINT16( UT_USART_RX_SMALL_HALF, rxCnt );
        }
        else
        {
            /* Half of the buffer not reached in this step */
        }
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_PATTERN, utUsart_RxBuf[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_PATTERN + UT_USART_RX_SMALL_SIZE - 1u,
                            utUsart_RxBuf[ UT_USART_RX_SMALL_SIZE - 1u ] );

    /* One shot buffer - reception stopped */
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, rxState );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_RXNEIE_RXFNEIE );
}


/**
 * \brief   Circular reception in interrupt mode wraps to buffer start.
 *
 * \details Interrupt mode, circular RX buffer of 2 bytes. Starts reception and calls
 *          ISR with RXNE for 3 bytes 0x10 - 0x12.
 *
 * \par Expected results
 * - Complete callback 1x, buffer = { 0x12, 0x11 } (3rd byte at buffer start).
 * - Reception keeps running (RX state active).
 */
void Ut_Usart_Isr_CircularReception_WrapsToBufferStart( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_CIRC_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_INACTIVE;

    dataConfig.RxBufferMode = USART_BUFFER_MODE_CIRCULAR;

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    for( uint32_t byteIdx = 0u; UT_USART_RX_CIRC_BYTES > byteIdx; byteIdx++ )
    {
        UT_USART_REG->RDR = UT_USART_RX_CIRC_PATTERN + byteIdx;
        UtUsart_Call_Isr( USART_ISR_RXNE_RXFNE );
    }

    /* The byte after the full buffer is stored at the buffer start */
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_CIRC_PATTERN + UT_USART_RX_CIRC_SIZE, utUsart_RxBuf[ 0u ] );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_CIRC_PATTERN + 1u, utUsart_RxBuf[ 1u ] );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_ACTIVE, rxState );
}


/**
 * \brief   Idle line ends the message in interrupt mode.
 *
 * \details Interrupt mode, RX end mode idle, buffer 8 bytes. Starts reception,
 *          receives 2 bytes and calls ISR with IDLE.
 *
 * \par Expected results
 * - CR1.IDLEIE set after start.
 * - ICR.IDLECF written, RX end callback 1x with 2 bytes, no complete callback.
 */
void Ut_Usart_Isr_IdleLine_RxEndCallbackWithCount( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    dataConfig.RxEndMode = USART_RX_END_IDLE;

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_IDLEIE, UT_USART_REG->CR1 & USART_CR1_IDLEIE );

    UT_USART_REG->RDR = UT_USART_RX_MSG_BYTE_A;
    UtUsart_Call_Isr( USART_ISR_RXNE_RXFNE );
    UT_USART_REG->RDR = UT_USART_RX_MSG_BYTE_B;
    UtUsart_Call_Isr( USART_ISR_RXNE_RXFNE );

    UtUsart_Call_Isr( USART_ISR_IDLE );

    TEST_ASSERT_EQUAL_HEX32( USART_ICR_IDLECF, UT_USART_REG->ICR & USART_ICR_IDLECF );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( UT_USART_RX_MSG_BYTES, utUsart_RxEndBytes );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_RxCompleteCnt );
}


/**
 * \brief   Framing error calls error callback in interrupt mode.
 *
 * \details Interrupt mode, reception started. Calls ISR with FE flag.
 *
 * \par Expected results
 * - Error flags cleared by ICR writes (emulated ICR holds the last write ORECF).
 * - Error callback 1x with USART_XFER_ERROR_FRAMING.
 */
void Ut_Usart_Isr_FramingError_ErrorCallbackAndFlagCleared( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    UT_USART_REG->ICR = 0u;
    UtUsart_Call_Isr( USART_ISR_FE );

    /* Error flags are cleared by separate ICR writes, emulated ICR holds the last one (ORECF) */
    TEST_ASSERT_EQUAL_HEX32( USART_ICR_ORECF, UT_USART_REG->ICR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_ErrorCnt );
    TEST_ASSERT_EQUAL( USART_XFER_ERROR_FRAMING, utUsart_LastError );
}


/**
 * \brief   Usart_Set_RxStop() stops running reception.
 *
 * \details Interrupt mode. Starts reception, stops it and
 *          stops it again without running reception.
 *
 * \par Expected results
 * - CR1.RXNEIE, PEIE, IDLEIE and CR3.EIE cleared, RX state inactive.
 * - Second stop: USART_REQUEST_OK.
 */
void Ut_Usart_Set_RxStop_RunningReception_InterruptsDisabled( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_ACTIVE;

    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStop( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & ( USART_CR1_RXNEIE_RXFNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_EIE );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, rxState );

    /* Stop without running reception */
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStop( UT_USART_BUS ) );
}

/* ---------------------------- Polling mode -------------------------------- */

/**
 * \brief   Usart_Task() transmits and receives in polling mode.
 *
 * \details Polling mode, RX buffer 2 bytes. Starts reception and transmission of 1
 *          byte, then calls Usart_Task() with ISR flags:
 * 1. TXE.
 * 2. TXE + TC + RXNE (RDR = 0x77).
 * 3. RXNE (RDR = 0x78).
 *
 * \par Expected results
 * 1. TDR = 0x11.
 * 2. TX complete callback 1x, RX buffer[ 0 ] = 0x77.
 * 3. RX complete callback 1x, RX buffer[ 1 ] = 0x78.
 */
void Ut_Usart_Task_PollMode_TransmitsAndReceives( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_POLL, UT_USART_RX_CIRC_SIZE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, 1u ) );

    /* TXE: first byte written */
    UT_USART_REG->ISR = USART_ISR_TXE_TXFNF;
    Usart_Task();
    TEST_ASSERT_EQUAL_HEX32( utUsart_TxBuf[ 0u ], UT_USART_REG->TDR );

    /* Byte received, TXE + TC: transmission complete */
    UT_USART_REG->RDR = UT_USART_RX_POLL_BYTE_A;
    UT_USART_REG->ISR = USART_ISR_TXE_TXFNF | USART_ISR_TC | USART_ISR_RXNE_RXFNE;
    Usart_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_POLL_BYTE_A, utUsart_RxBuf[ 0u ] );

    UT_USART_REG->RDR = UT_USART_RX_POLL_BYTE_B;
    UT_USART_REG->ISR = USART_ISR_RXNE_RXFNE;
    Usart_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX8( UT_USART_RX_POLL_BYTE_B, utUsart_RxBuf[ 1u ] );
}


/**
 * \brief   Polling transmission is not complete before TC flag.
 *
 * \details Polling mode, transmission of 1 byte started. Usart_Task() is called 2x
 *          with TXE flag only.
 *
 * \par Expected results
 * - TX complete callback is not called (last frame not finished).
 */
void Ut_Usart_Task_PollModeTxInProgress_NoCompleteBeforeTc( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_POLL, UT_USART_RX_CIRC_SIZE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, 1u ) );

    UT_USART_REG->ISR = USART_ISR_TXE_TXFNF;
    Usart_Task();
    Usart_Task();

    /* All bytes written, last frame not finished (TC not set) */
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_TxCompleteCnt );
}

/* ====================== DATA HANDLING - DMA MODE ========================== */

/**
 * \brief   Usart_Set_DataConfig() in DMA mode initializes channels with USART1 requests.
 *
 * \details DMA mode, TX DMA1 channel 1 (low priority), RX DMA1 channel 2 (high priority),
 *          one shot RX buffer of 8 bytes with half callback.
 *
 * \par Expected results
 * - TX channel: DMAMUX1 request USART1_TX, memory to peripheral, normal mode, TDR as
 *   peripheral address, 8-bit, memory increment, TC and TE callbacks, no HT callback.
 * - RX channel: DMAMUX1 request USART1_RX, peripheral to memory, normal mode, RDR as
 *   peripheral address, RX buffer and size, TC, HT and TE callbacks.
 * - TC / TE interrupts of both channels, HT of RX channel and NVIC lines enabled, USART
 *   interrupt enabled.
 */
void Ut_Usart_Dma_SetDataConfig_ChannelsInitialized( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    UtUsart_Set_DataConfig( &dataConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_USART_DMA_DIR_CNT, utUsart_DmaInitCnt );

    TEST_ASSERT_EQUAL( DMA_PERIPH_1,                 utUsart_DmaConfig[ 0u ].DmaPeriphId );
    TEST_ASSERT_EQUAL( UT_USART_DMA_TX_CH,           utUsart_DmaConfig[ 0u ].DmaChannel );
    TEST_ASSERT_EQUAL( DMA_REQ_USART1_TX,            utUsart_DmaConfig[ 0u ].PeripheralReqId );
    TEST_ASSERT_EQUAL( DMA_DIR_MEMORY_TO_PERIPH,     utUsart_DmaConfig[ 0u ].Direction );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_NORMAL,     utUsart_DmaConfig[ 0u ].TransferMode );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_USART_REG->TDR, utUsart_DmaConfig[ 0u ].PeriphAddress );
    TEST_ASSERT_EQUAL( DMA_PERIPH_ADDR_STATIC,       utUsart_DmaConfig[ 0u ].PeriphAddrIncrement );
    TEST_ASSERT_EQUAL( DMA_MEMORY_ADDR_INCREMENT,    utUsart_DmaConfig[ 0u ].MemoryAddrIncrement );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_SIZE_8BIT,       utUsart_DmaConfig[ 0u ].PeriphTransferSize );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_SIZE_8BIT,       utUsart_DmaConfig[ 0u ].MemoryTransferSize );
    TEST_ASSERT_EQUAL( DMA_PRIORITY_LOW,             utUsart_DmaConfig[ 0u ].Priority );
    TEST_ASSERT_NOT_NULL( utUsart_DmaConfig[ 0u ].TransferCompleteCallback );
    TEST_ASSERT_NOT_NULL( utUsart_DmaConfig[ 0u ].TransferErrorCallback );
    TEST_ASSERT_NULL( utUsart_DmaConfig[ 0u ].HalfTransferCallback );

    TEST_ASSERT_EQUAL( DMA_PERIPH_1,                 utUsart_DmaConfig[ 1u ].DmaPeriphId );
    TEST_ASSERT_EQUAL( UT_USART_DMA_RX_CH,           utUsart_DmaConfig[ 1u ].DmaChannel );
    TEST_ASSERT_EQUAL( DMA_REQ_USART1_RX,            utUsart_DmaConfig[ 1u ].PeripheralReqId );
    TEST_ASSERT_EQUAL( DMA_DIR_PERIPH_TO_MEMORY,     utUsart_DmaConfig[ 1u ].Direction );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_NORMAL,     utUsart_DmaConfig[ 1u ].TransferMode );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_USART_REG->RDR, utUsart_DmaConfig[ 1u ].PeriphAddress );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utUsart_RxBuf, utUsart_DmaConfig[ 1u ].MemoryAddress );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_RX_SIZE,      utUsart_DmaConfig[ 1u ].DataCount );
    TEST_ASSERT_EQUAL( DMA_PRIORITY_HIGH,            utUsart_DmaConfig[ 1u ].Priority );
    TEST_ASSERT_NOT_NULL( utUsart_DmaConfig[ 1u ].TransferCompleteCallback );
    TEST_ASSERT_NOT_NULL( utUsart_DmaConfig[ 1u ].HalfTransferCallback );
    TEST_ASSERT_NOT_NULL( utUsart_DmaConfig[ 1u ].TransferErrorCallback );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ].TcIrq );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ].TeIrq );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ].HtIrq );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ].NvicIrq );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ].HtIrq );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ].NvicIrq );
    TEST_ASSERT_NOT_NULL( utUsart_Isr );
}


/**
 * \brief   Count of DMA channels corresponds to the device (DMAMUX1 routes the requests to
 *          any channel).
 *
 * \details Compares USART_DMA_CHANNEL_CNT with the channel count of DMA1 of the device line, then
 *          configures DMA mode with TX on the last channel and with TX channel
 *          USART_DMA_CHANNEL_CNT.
 *
 * \par Expected results
 * - 7 channels (STM32C091 / C092), 5 channels (STM32C051 / C071), 3 channels (STM32C011 / C031).
 * - Last channel: USART_REQUEST_OK, Dma_Init() with DMA1 and the last channel.
 * - Channel USART_DMA_CHANNEL_CNT: USART_REQUEST_ERROR without DMA call (strict mocks).
 */
void Ut_Usart_Dma_ChannelCount_DeviceChannelsAccepted( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    TEST_ASSERT_EQUAL_UINT32( UT_USART_DMA_LINE_CHANNELS, USART_DMA_CHANNEL_CNT );

    dataConfig.TxDmaPeriphId  = USART_DMA_PERIPH_1;
    dataConfig.TxDmaChannelId = (usart_DmaChannelId_t)( USART_DMA_CHANNEL_CNT - 1u );

    UtUsart_Set_DataConfig( &dataConfig );

    TEST_ASSERT_EQUAL( DMA_PERIPH_1, utUsart_DmaConfig[ 0u ].DmaPeriphId );
    TEST_ASSERT_EQUAL( (dma_ChannelId_t)( USART_DMA_CHANNEL_CNT - 1u ), utUsart_DmaConfig[ 0u ].DmaChannel );

    UtUsart_Release();

    dataConfig.TxDmaChannelId = USART_DMA_CHANNEL_CNT;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
}


/**
 * \brief   Usart_Set_DataConfig() rejects DMA peripheral and priority out of range.
 *
 * \details DMA mode with RX DMA peripheral USART_DMA_PERIPH_CNT, then with TX priority out of
 *          range.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in both cases, no DMA call (strict mocks).
 */
void Ut_Usart_Dma_SetDataConfig_InvalidPeriphOrPriority_ReturnsError( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    dataConfig.RxDmaPeriphId = USART_DMA_PERIPH_CNT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );

    dataConfig               = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    dataConfig.TxDmaPriority = (usart_DmaPriority_t)DMA_PRIORITY_CNT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
}


/**
 * \brief   Circular receive buffer uses circular DMA mode, USART2 uses its own requests.
 *
 * \details USART2 (basic feature set, DMA channel 3 for RX), circular buffer without half callback,
 *          TX direction not used.
 *
 * \par Expected results
 * - One channel initialized: DMA1 channel 3, DMAMUX1 request USART2_RX, USART2 RDR,
 *   circular mode, no HT callback / interrupt.
 * - Usart_Deinit() of USART2 disables the channel.
 */
void Ut_Usart_Dma_CircularBufferUsart2_CircularChannel( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    dataConfig.TxMode         = USART_XFER_MODE_NONE;
    dataConfig.RxBufferMode   = USART_BUFFER_MODE_CIRCULAR;
    dataConfig.RxHalfCallback = USART_NULL_PTR;
    dataConfig.RxDmaPeriphId  = USART_DMA_PERIPH_1;
    dataConfig.RxDmaChannelId = USART_DMA_CHANNEL_3;

    utUsart_Nvic = UT_BASIC_NVIC;

    UtUsart_Stub_DmaMocks();
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_BASIC_NVIC, UT_USART_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_ExpectAndReturn( UT_BASIC_NVIC, USART_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_IgnoreArg_irqHandler();
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_BASIC_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_BASIC_BUS, &dataConfig ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaInitCnt );
    TEST_ASSERT_EQUAL( DMA_PERIPH_1,               utUsart_DmaConfig[ 0u ].DmaPeriphId );
    TEST_ASSERT_EQUAL( DMA_CHANNEL_3,              utUsart_DmaConfig[ 0u ].DmaChannel );
    TEST_ASSERT_EQUAL( DMA_REQ_USART2_RX,          utUsart_DmaConfig[ 0u ].PeripheralReqId );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_BASIC_REG->RDR, utUsart_DmaConfig[ 0u ].PeriphAddress );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_CIRCULAR, utUsart_DmaConfig[ 0u ].TransferMode );
    TEST_ASSERT_NULL( utUsart_DmaConfig[ 0u ].HalfTransferCallback );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_DmaChannel[ DMA_PERIPH_1 ][ DMA_CHANNEL_3 ].HtIrq );

    /* Release of USART2 data handling */
    UtUsart_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( UT_BASIC_BUS ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_DmaChannel[ DMA_PERIPH_1 ][ DMA_CHANNEL_3 ].InactiveCnt );
}


/**
 * \brief   Usart_Set_DataConfig() reports DMA initialization failure.
 *
 * \details Dma_Init() returns error.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, no DMA interrupt enabled.
 */
void Ut_Usart_Dma_InitFailure_ReturnsError( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    utUsart_DmaInitState = DMA_REQUEST_ERROR;

    UtUsart_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ].TcIrq );
}


/**
 * \brief   DMA transmission arms TX channel, end of transmission is detected by USART TC.
 *
 * \details DMA mode. Transmission of 4 bytes started, TX channel transfer complete callback
 *          is called, then ISR with TC.
 *
 * \par Expected results
 * - ICR.TCCF written before the transmission, TX channel armed with buffer address and 4
 *   bytes, CR3.DMAT set.
 * - DMA transfer complete: USART TC interrupt enabled, no complete callback.
 * - TC interrupt: complete callback 1x, TCIE cleared, TX state inactive.
 */
void Ut_Usart_Dma_Transmission_CompletedByUsartTc( void )
{
    usart_DataConfig_t           dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t        txState    = USART_FUNCTION_ACTIVE;
    const ut_UsartDmaChannel_t * txChannel  = &utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ];

    UtUsart_Set_DataConfig( &dataConfig );

    UT_USART_REG->ICR = 0u;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SIZE ) );

    TEST_ASSERT_EQUAL_HEX32( USART_ICR_TCCF, UT_USART_REG->ICR & USART_ICR_TCCF );
    TEST_ASSERT_EQUAL_UINT32( 1u, txChannel->ActiveCnt );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utUsart_TxBuf, txChannel->MemoryAddr );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_TX_SIZE, txChannel->DataCount );
    TEST_ASSERT_EQUAL_HEX32( USART_CR3_DMAT, UT_USART_REG->CR3 & USART_CR3_DMAT );

    /* DMA transfer complete - last byte written to TDR */
    utUsart_DmaConfig[ 0u ].TransferCompleteCallback();
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_TCIE, UT_USART_REG->CR1 & USART_CR1_TCIE );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_TxCompleteCnt );

    UtUsart_Call_Isr( USART_ISR_TC | USART_ISR_TXE_TXFNF );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_TxCompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_TCIE );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( UT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, txState );

    /* Stop without running transmission */
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStop( UT_USART_BUS ) );
}


/**
 * \brief   Usart_Set_TxStop() stops running DMA transmission.
 *
 * \par Expected results
 * - TX channel disabled, CR3.DMAT and CR1.TCIE cleared, no complete callback.
 */
void Ut_Usart_Dma_TxStop_ChannelAndRequestDisabled( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    uint32_t           stopCnt    = 0u;

    const ut_UsartDmaChannel_t * txChannel = &utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ];

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SIZE ) );

    stopCnt = txChannel->InactiveCnt;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStop( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_UINT32( stopCnt + 1u, txChannel->InactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_DMAT );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_TCIE );
    TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_TxCompleteCnt );
}


/**
 * \brief   DMA reception with idle line end reports count from the channel.
 *
 * \details DMA mode, RX end mode idle, one shot buffer 8 bytes. Reception started, DMA
 *          remaining count 5 (3 bytes received), ISR with IDLE.
 *
 * \par Expected results
 * - Start: RX channel armed with buffer and 8 bytes, CR3.DMAR / EIE, CR1.PEIE / IDLEIE set,
 *   RXNEIE not set (data are read by DMA).
 * - RX count 3, ICR.IDLECF written, end callback 1x with 3 bytes, reception stopped (channel
 *   disabled, DMAR cleared, interrupts disabled).
 */
void Ut_Usart_Dma_ReceptionIdleEnd_CountFromChannel( void )
{
    usart_DataConfig_t           dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_RxDataCnt_t            rxCnt      = 0u;
    usart_FunctionState_t        rxState    = USART_FUNCTION_ACTIVE;
    const ut_UsartDmaChannel_t * rxChannel  = &utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ];

    dataConfig.RxEndMode = USART_RX_END_IDLE;

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    const uint32_t               cr3Bits    = USART_CR3_DMAR | USART_CR3_EIE;
    const uint32_t               cr1Bits    = USART_CR1_PEIE | USART_CR1_IDLEIE;

    TEST_ASSERT_EQUAL_UINT32( 1u, rxChannel->ActiveCnt );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utUsart_RxBuf, rxChannel->MemoryAddr );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_RX_SIZE, rxChannel->DataCount );
    TEST_ASSERT_EQUAL_HEX32( cr3Bits, UT_USART_REG->CR3 & cr3Bits );
    TEST_ASSERT_EQUAL_HEX32( cr1Bits, UT_USART_REG->CR1 & ( cr1Bits | USART_CR1_RXNEIE_RXFNEIE ) );

    utUsart_DmaRemaining = UT_USART_DMA_REMAINING;
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxCount( UT_USART_BUS, &rxCnt ) );
    TEST_ASSERT_EQUAL_UINT16( UT_USART_DMA_RECEIVED, rxCnt );

    UT_USART_REG->ICR = 0u;
    UtUsart_Call_Isr( USART_ISR_IDLE );

    TEST_ASSERT_EQUAL_HEX32( USART_ICR_IDLECF, UT_USART_REG->ICR & USART_ICR_IDLECF );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxEndCnt );
    TEST_ASSERT_EQUAL_UINT16( UT_USART_DMA_RECEIVED, utUsart_RxEndBytes );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, rxState );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_DMA_RX_STOP_CNT, rxChannel->InactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & ( USART_CR3_DMAR | USART_CR3_EIE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & ( USART_CR1_PEIE | USART_CR1_IDLEIE ) );
}


/**
 * \brief   DMA reception reports half / full buffer from DMA callbacks.
 *
 * \details DMA mode, one shot buffer. DMA half transfer and transfer complete callbacks.
 *
 * \par Expected results
 * - Half callback 1x, complete callback 1x, reception stopped.
 */
void Ut_Usart_Dma_ReceptionHalfAndComplete_Callbacks( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_ACTIVE;

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    utUsart_DmaConfig[ 1u ].HalfTransferCallback();
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxHalfCnt );

    utUsart_DmaConfig[ 1u ].TransferCompleteCallback();
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, rxState );
}


/**
 * \brief   Circular DMA reception keeps running after full buffer.
 *
 * \details DMA mode, circular buffer. DMA transfer complete callback.
 *
 * \par Expected results
 * - Complete callback 1x, reception active, channel not stopped.
 */
void Ut_Usart_Dma_CircularReception_KeepsRunning( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_INACTIVE;
    uint32_t              stopCnt    = 0u;

    dataConfig.RxBufferMode = USART_BUFFER_MODE_CIRCULAR;

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_CIRCULAR, utUsart_DmaConfig[ 1u ].TransferMode );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    stopCnt = utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ].InactiveCnt;

    utUsart_DmaConfig[ 1u ].TransferCompleteCallback();

    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_ACTIVE, rxState );
    TEST_ASSERT_EQUAL_UINT32( stopCnt, utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ].InactiveCnt );
}


/**
 * \brief   Reception errors in DMA mode are reported from USART interrupt, DMA keeps the data.
 *
 * \details DMA mode, reception running. ISR with RXNE + FE (byte pending for DMA), then
 *          with ORE.
 *
 * \par Expected results
 * - Framing error and overrun reported, no byte stored by CPU (buffer unchanged).
 */
void Ut_Usart_Dma_ReceptionErrors_ReportedFromUsartIsr( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    UT_USART_REG->RDR = UT_USART_RX_ERROR_BYTE;
    UtUsart_Call_Isr( USART_ISR_RXNE_RXFNE | USART_ISR_FE );
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_ErrorCnt );
    TEST_ASSERT_EQUAL( USART_XFER_ERROR_FRAMING, utUsart_LastError );

    UtUsart_Call_Isr( USART_ISR_ORE );
    TEST_ASSERT_EQUAL_UINT32( UT_USART_ERROR_CNT, utUsart_ErrorCnt );
    TEST_ASSERT_EQUAL( USART_XFER_ERROR_OVERRUN, utUsart_LastError );

    TEST_ASSERT_EQUAL_HEX8( 0u, utUsart_RxBuf[ 0u ] );
}


/**
 * \brief   DMA transfer errors stop the direction and are reported.
 *
 * \details DMA mode, transmission and reception running. TX channel error callback, RX
 *          channel error callback.
 *
 * \par Expected results
 * - Error callback with USART_XFER_ERROR_DMA_TRANSFER 2x, TX and RX state inactive.
 */
void Ut_Usart_Dma_TransferError_DirectionStoppedAndReported( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t state      = USART_FUNCTION_ACTIVE;

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SHORT ) );

    utUsart_DmaConfig[ 0u ].TransferErrorCallback();
    TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_ErrorCnt );
    TEST_ASSERT_EQUAL( USART_XFER_ERROR_DMA_TRANSFER, utUsart_LastError );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, state );

    utUsart_DmaConfig[ 1u ].TransferErrorCallback();
    TEST_ASSERT_EQUAL_UINT32( UT_USART_ERROR_CNT, utUsart_ErrorCnt );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &state ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, state );
}


/**
 * \brief   DMA channel failure during transmission start is reported.
 *
 * \details DMA mode. Dma_Set_TransferActive() of TX channel fails.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, TX state inactive, DMAT not set.
 */
void Ut_Usart_Dma_TxStartChannelError_ReturnsError( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t txState    = USART_FUNCTION_ACTIVE;

    UtUsart_Set_DataConfig( &dataConfig );

    Dma_Set_TransferActive_Stub( USART_NULL_PTR );
    Dma_Set_TransferActive_ExpectAndReturn( UT_USART_DMA, UT_USART_DMA_TX_CH, DMA_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStart( UT_USART_BUS, utUsart_TxBuf, UT_USART_TX_SHORT ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_TxState( UT_USART_BUS, &txState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, txState );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & USART_CR3_DMAT );
}


/**
 * \brief   DMA channel failure during reception start is reported.
 *
 * \details DMA mode. Dma_Set_TransferActive() of RX channel fails.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, RX state inactive, DMAR and reception interrupts not enabled.
 */
void Ut_Usart_Dma_RxStartChannelError_ReturnsError( void )
{
    usart_DataConfig_t    dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    usart_FunctionState_t rxState    = USART_FUNCTION_ACTIVE;

    UtUsart_Set_DataConfig( &dataConfig );

    Dma_Set_TransferActive_Stub( USART_NULL_PTR );
    Dma_Set_TransferActive_ExpectAndReturn( UT_USART_DMA, UT_USART_DMA_RX_CH, DMA_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxState( UT_USART_BUS, &rxState ) );
    TEST_ASSERT_EQUAL( USART_FUNCTION_INACTIVE, rxState );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & ( USART_CR3_DMAR | USART_CR3_EIE ) );
}


/**
 * \brief   Usart_Deinit() releases DMA channels of the data handling.
 *
 * \par Expected results
 * - Both channels disabled, their interrupts and NVIC lines disabled, DMAT / DMAR cleared.
 */
void Ut_Usart_Dma_Deinit_ChannelsReleased( void )
{
    usart_DataConfig_t           dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
    const ut_UsartDmaChannel_t * txChannel  = &utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_TX_CH ];
    const ut_UsartDmaChannel_t * rxChannel  = &utUsart_DmaChannel[ UT_USART_DMA ][ UT_USART_DMA_RX_CH ];

    UtUsart_Set_DataConfig( &dataConfig );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );

    UtUsart_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, txChannel->TcIrq + txChannel->TeIrq + txChannel->NvicIrq );
    TEST_ASSERT_EQUAL_UINT32( 0u, rxChannel->TcIrq + rxChannel->TeIrq + rxChannel->HtIrq + rxChannel->NvicIrq );
    TEST_ASSERT_TRUE( 0u < txChannel->InactiveCnt );
    TEST_ASSERT_TRUE( 0u < rxChannel->InactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR3 & ( USART_CR3_DMAT | USART_CR3_DMAR ) );
}


/**
 * \brief   Other USART peripherals use their own interrupt, DMAMUX1 requests and DMA
 *          callbacks.
 *
 * \details Every USART of the device line except USART1 in DMA mode (TX DMA1 channel 2, RX
 *          DMA1 channel 3, one shot buffer). Captured USART interrupt without flags, then DMA
 *          callbacks captured from Dma_Init() are called: RX half / complete / error, TX
 *          complete / error.
 *
 * \par Expected results
 * - TX / RX channel with the DMAMUX1 requests of the peripheral, TDR / RDR of the peripheral.
 * - Interrupt without flags: no callback.
 * - RX half: RxHalfCallback, RX complete: RxCompleteCallback, RX / TX error: ErrorCallback with
 *   USART_XFER_ERROR_DMA_TRANSFER, TX complete: TC interrupt enabled in CR1 of the peripheral.
 * - Usart_Deinit(): USART_REQUEST_OK.
 */
void Ut_Usart_Dma_OtherPeriphCallbacks_OwnPeripheralReported( void )
{
    const struct
    {
        usart_PeriphId_t      UsartId;
        USART_TypeDef *       PeriphReg;
        dma_PeriphReqId_t     TxRequest;
        dma_PeriphReqId_t     RxRequest;
    }   periphLut[] =
    {
        { USART_BUS_2, USART2, DMA_REQ_USART2_TX, DMA_REQ_USART2_RX },
#ifdef USART3
        { USART_BUS_3, USART3, DMA_REQ_USART3_TX, DMA_REQ_USART3_RX },
#endif /* USART3 */
#ifdef USART4
        { USART_BUS_4, USART4, DMA_REQ_USART4_TX, DMA_REQ_USART4_RX },
#endif /* USART4 */
    };

    for( uint32_t idx = 0u; ( sizeof( periphLut ) / sizeof( periphLut[ 0u ] ) ) > idx; idx++ )
    {
        usart_DataConfig_t         dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_DMA, UT_USART_RX_SIZE );
        const dma_ConfigStruct_t * txConfig   = USART_NULL_PTR;
        const dma_ConfigStruct_t * rxConfig   = USART_NULL_PTR;

        dataConfig.TxDmaPeriphId  = USART_DMA_PERIPH_1;
        dataConfig.TxDmaChannelId = USART_DMA_CHANNEL_2;
        dataConfig.RxDmaPeriphId  = USART_DMA_PERIPH_1;
        dataConfig.RxDmaChannelId = USART_DMA_CHANNEL_3;

        UtUsart_Ignore_PeriphMocks();
        Nvic_Set_PeriphIrq_Handler_Stub( UtUsart_NvicAnyHandlerStub );
        utUsart_AnyIsr        = USART_NULL_PTR;
        utUsart_DmaInitCnt    = 0u;
        utUsart_RxHalfCnt     = 0u;
        utUsart_RxCompleteCnt = 0u;
        utUsart_ErrorCnt      = 0u;

        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( periphLut[ idx ].UsartId, &dataConfig ) );
        TEST_ASSERT_EQUAL_UINT32( UT_USART_DMA_DIR_CNT, utUsart_DmaInitCnt );
        TEST_ASSERT_NOT_NULL( utUsart_AnyIsr );

        for( uint32_t cfgIdx = 0u; UT_USART_DMA_DIR_CNT > cfgIdx; cfgIdx++ )
        {
            if( DMA_DIR_MEMORY_TO_PERIPH == utUsart_DmaConfig[ cfgIdx ].Direction )
            {
                txConfig = &utUsart_DmaConfig[ cfgIdx ];
            }
            else
            {
                rxConfig = &utUsart_DmaConfig[ cfgIdx ];
            }
        }

        TEST_ASSERT_NOT_NULL( txConfig );
        TEST_ASSERT_NOT_NULL( rxConfig );
        TEST_ASSERT_EQUAL( DMA_CHANNEL_2, txConfig->DmaChannel );
        TEST_ASSERT_EQUAL( DMA_CHANNEL_3, rxConfig->DmaChannel );
        TEST_ASSERT_EQUAL( periphLut[ idx ].TxRequest, txConfig->PeripheralReqId );
        TEST_ASSERT_EQUAL( periphLut[ idx ].RxRequest, rxConfig->PeripheralReqId );
        TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&periphLut[ idx ].PeriphReg->TDR, txConfig->PeriphAddress );
        TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&periphLut[ idx ].PeriphReg->RDR, rxConfig->PeriphAddress );

        periphLut[ idx ].PeriphReg->ISR = 0u;
        utUsart_AnyIsr();
        TEST_ASSERT_EQUAL_UINT32( 0u, utUsart_RxHalfCnt + utUsart_RxCompleteCnt + utUsart_ErrorCnt );

        rxConfig->HalfTransferCallback();
        TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxHalfCnt );
        rxConfig->TransferCompleteCallback();
        TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_RxCompleteCnt );
        rxConfig->TransferErrorCallback();
        TEST_ASSERT_EQUAL_UINT32( 1u, utUsart_ErrorCnt );
        TEST_ASSERT_EQUAL( USART_XFER_ERROR_DMA_TRANSFER, utUsart_LastError );

        periphLut[ idx ].PeriphReg->CR1 &= ~USART_CR1_TCIE;
        txConfig->TransferCompleteCallback();
        TEST_ASSERT_EQUAL_HEX32( USART_CR1_TCIE, periphLut[ idx ].PeriphReg->CR1 & USART_CR1_TCIE );
        txConfig->TransferErrorCallback();
        TEST_ASSERT_EQUAL_UINT32( UT_USART_ERROR_CNT, utUsart_ErrorCnt );

        UtUsart_Ignore_PeriphMocks();
        TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Deinit( periphLut[ idx ].UsartId ) );
    }
}

/* ========================== BASIC FEATURE SET ============================= */

/**
 * \brief   USART2 (basic feature set) has no prescaler: the baud rate uses the undivided kernel
 *          clock, a divider above the 16-bit BRR is refused.
 *
 * \details Kernel clock 48 MHz, oversampling 16, PRESC preset (reserved register of USART2). Sets
 *          115200 Bd, then 600 Bd (divider 80000 needs the prescaler 2 on USART1).
 *
 * \par Expected results
 * - 115200 Bd: USART_REQUEST_OK, BRR = 417 +- 1, PRESC not written.
 * - 600 Bd: USART_REQUEST_ERROR, BRR unchanged.
 */
void Ut_Usart_Basic_Set_Baudrate_NoPrescaler( void )
{
    Rcc_Get_PeriphClk_Stub( UtUsart_RccGetClkStub );

    UT_BASIC_REG->PRESC = UT_USART_PRESC_PRESET;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_BASIC_BUS, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_BASIC_BUS, UT_USART_BAUDRATE ) );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_115200, UT_BASIC_REG->BRR );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_PRESC_PRESET, UT_BASIC_REG->PRESC );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Baudrate( UT_BASIC_BUS, UT_USART_LOW_BAUDRATE ) );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_115200, UT_BASIC_REG->BRR );
}


/**
 * \brief   USART2 (basic feature set) accepts both over-sampling modes and every stop bits option.
 *
 * \details Sets over-sampling 8 and 16, sets 0.5, 1.5 and 2 stop bits and reads them back.
 *
 * \par Expected results
 * - USART_REQUEST_OK for every option, CR1.OVER8 / CR2.STOP read back as written.
 */
void Ut_Usart_Basic_OversamplingAndStopBits_AllOptions( void )
{
    usart_StopBits_t stopBits = USART_STOP_BITS_1;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_BASIC_BUS, USART_OVERSAMPLING_8 ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_OVER8, UT_BASIC_REG->CR1 & USART_CR1_OVER8 );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_BASIC_BUS, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_BASIC_REG->CR1 & USART_CR1_OVER8 );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_StopBits( UT_BASIC_BUS, USART_STOP_BITS_0_5 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( UT_BASIC_BUS, &stopBits ) );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_0_5, stopBits );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_StopBits( UT_BASIC_BUS, USART_STOP_BITS_1_5 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( UT_BASIC_BUS, &stopBits ) );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_1_5, stopBits );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_StopBits( UT_BASIC_BUS, USART_STOP_BITS_2 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_StopBits( UT_BASIC_BUS, &stopBits ) );
    TEST_ASSERT_EQUAL( USART_STOP_BITS_2, stopBits );
}


/**
 * \brief   The vector shared by USART3 and USART4 (STM32C091 / C092) stays enabled while the other
 *          instance uses it.
 *
 * \details Activates the interrupts of USART3 and USART4, deactivates USART3, then USART4.
 *
 * \par Expected results
 * - Both activations: handler registered and NVIC_PERIPH_IRQ_USART3_4 enabled.
 * - Deactivation of USART3: USART_REQUEST_OK without the NVIC disable (strict mock).
 * - Deactivation of USART4: NVIC_PERIPH_IRQ_USART3_4 disabled.
 * - Other lines: test ignored (no USART3 / USART4).
 */
void Ut_Usart_SharedIrq_Usart3And4_VectorDisabledByLastUser( void )
{
#if defined(USART4)
    Nvic_Set_PeriphIrq_Handler_Stub( UtUsart_NvicAnyHandlerStub );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_USART3_4, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_USART3_4, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsActive( USART_BUS_3 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsActive( USART_BUS_4 ) );
    TEST_ASSERT_NOT_NULL( utUsart_AnyIsr );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsInactive( USART_BUS_3 ) );

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_USART3_4, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_InterruptsInactive( USART_BUS_4 ) );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C091 / C092 have USART3 / USART4" );
#endif /* USART4 */
}


/**
 * \brief   The handler of the shared vector USART3_4 serves the instance that raised the interrupt.
 *
 * \details Interrupt data handling of USART3 and USART4, transmission of one byte started on
 *          USART4, the TXE flag set on USART4 only, the captured handler is called.
 *
 * \par Expected results
 * - The byte is written to TDR of USART4, TDR of USART3 stays 0.
 * - Other lines: test ignored (no USART3 / USART4).
 */
void Ut_Usart_Isr_SharedVector_RaisingInstanceServed( void )
{
#if defined(USART4)
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    UtUsart_Ignore_PeriphMocks();
    Nvic_Set_PeriphIrq_Handler_Stub( UtUsart_NvicAnyHandlerStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( USART_BUS_3, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( USART_BUS_4, &dataConfig ) );
    TEST_ASSERT_NOT_NULL( utUsart_AnyIsr );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_TxStart( USART_BUS_4, utUsart_TxBuf, 1u ) );

    USART3->ISR = 0u;
    USART4->ISR = USART_ISR_TXE_TXFNF;
    utUsart_AnyIsr();

    TEST_ASSERT_EQUAL_HEX32( utUsart_TxBuf[ 0u ], USART4->TDR );
    TEST_ASSERT_EQUAL_HEX32( 0u, USART3->TDR );
#else
    TEST_IGNORE_MESSAGE( "Only STM32C091 / C092 have USART3 / USART4" );
#endif /* USART4 */
}


/**
 * \brief   USART2 (basic feature set) has no receiver timeout.
 *
 * \details Activates receiver timeout and its interrupt, reads the timeout state, configures
 *          ISR data handling with end of message by receiver timeout.
 *
 * \par Expected results
 * - Activation of timeout and its interrupt: USART_REQUEST_ERROR, CR2.RTOEN and CR1.RTOIE stay
 *   0 (reserved bits of the basic feature set), timeout state inactive.
 * - Deactivation: USART_REQUEST_OK.
 * - Data handling with USART_RX_END_TIMEOUT: USART_REQUEST_ERROR.
 */
void Ut_Usart_Basic_RxTimeout_NotAvailable( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );
    usart_FlagState_t  rtoState   = USART_FLAG_ACTIVE;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutActive( UT_BASIC_BUS, UT_USART_RTO_BITS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutIrqActive( UT_BASIC_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_BASIC_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_BASIC_REG->CR1 & USART_CR1_RTOIE );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_RxTimeoutState( UT_BASIC_BUS, &rtoState ) );
    TEST_ASSERT_EQUAL( USART_FLAG_INACTIVE, rtoState );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutInactive( UT_BASIC_BUS ) );

    dataConfig.RxEndMode = USART_RX_END_TIMEOUT;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DataConfig( UT_BASIC_BUS, &dataConfig ) );
}


/**
 * \brief   Reception start of USART2 (basic feature set) does not write the reserved receiver timeout
 *          clear bit.
 *
 * \details ISR data handling of USART2 and of USART1, reception started (stale data and
 *          flags are cleared by ICR writes, emulated ICR holds the last write).
 *
 * \par Expected results
 * - USART2: last ICR write IDLECF (RTOCF not written).
 * - USART1: last ICR write RTOCF.
 */
void Ut_Usart_Basic_RxStart_RtoClearNotWritten( void )
{
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_ISR, UT_USART_RX_SIZE );

    utUsart_Nvic = UT_BASIC_NVIC;
    UtUsart_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_BASIC_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_BASIC_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_ICR_IDLECF, UT_BASIC_REG->ICR );

    utUsart_Nvic = UT_USART_NVIC;
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, &dataConfig ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxStart( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( USART_ICR_RTOCF, UT_USART_REG->ICR );
}


/**
 * \brief   USART2 (basic feature set) is initialized with its own clock and reset.
 *
 * \details Initializes USART2 with the default configuration and TX pin PA2.
 *
 * \par Expected results
 * - USART_REQUEST_OK, RCC_PERIPH_USART2 used for the clock and the reset, CR1.UE / TE / RE set,
 *   BRR of 115200 Bd at 48 MHz with the over-sampling of the default configuration.
 */
void Ut_Usart_Basic_Init_DefaultConfig_Initialized( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    config.PeriphId     = UT_BASIC_BUS;
    config.BusTxPin     = USART_TX_PIN_BUS2_PA2;
    config.Oversampling = USART_OVERSAMPLING_16;

    Rcc_Get_PeriphState_Stub( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_BASIC_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_BASIC_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_BASIC_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_Stub( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UT_USART_CR1_ENABLED, UT_BASIC_REG->CR1 & UT_USART_CR1_ENABLED );
    TEST_ASSERT_UINT32_WITHIN( UT_USART_BRR_TOLERANCE, UT_USART_BRR_115200, UT_BASIC_REG->BRR );
}

/* ======================== ADDITIONAL CONFIGURATIONS ======================= */

/**
 * \brief   Usart_Init() configures Driver Enable pin and data handling.
 *
 * \details Initializes USART1 with DE pin PA12, over-sampling 16 and data handling in
 *          polling mode.
 *
 * \par Expected results
 * - Gpio_Init() with PA12, alternate function 1, push-pull.
 * - USART_REQUEST_OK, data handling configuration reads back polling mode.
 */
void Ut_Usart_Init_DePinAndDataConfig_Configured( void )
{
    usart_BusConfig_t  config     = UtUsart_Get_BusConfig();
    usart_DataConfig_t dataConfig = UtUsart_Get_DataConfig( USART_XFER_MODE_POLL, UT_USART_RX_SIZE );
    usart_DataConfig_t readConfig;
    gpio_Config_t      pinConfig  = { 0u };

    config.BusDePin     = USART_DE_PIN_BUS1_PA12;
    config.Oversampling = USART_OVERSAMPLING_16;
    config.DataConfig   = &dataConfig;

    pinConfig.PortId         = GPIO_PORT_A;
    pinConfig.PinId          = GPIO_PIN_ID_12;
    pinConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    pinConfig.PinPull        = GPIO_PIN_PULL_NONE;
    pinConfig.PinSpeed       = GPIO_PIN_SPEED_MEDIUM;
    pinConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    pinConfig.PinAltFunction = GPIO_ALT_FUNC_1;

    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Gpio_Init_ExpectAndReturn( &pinConfig, GPIO_REQUEST_OK );
    Rcc_Set_ResetActive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( &config ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DataConfig( UT_USART_BUS, &readConfig ) );
    TEST_ASSERT_EQUAL( USART_XFER_MODE_POLL, readConfig.RxMode );
}


/**
 * \brief   Usart_Init() reports error of clock state read.
 *
 * \details Rcc_Get_PeriphState() returns error.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, clock not enabled (strict mock), peripheral not enabled.
 */
void Ut_Usart_Init_ClockStateError_ReturnsError( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    Rcc_Get_PeriphState_ExpectAnyArgsAndReturn( RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Usart_Deinit() executes all steps and reports a failed step.
 *
 * \details Initialized USART1, Rcc_Set_PeriphInactive() returns error.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR, peripheral disabled (CR1.UE = 0).
 */
void Ut_Usart_Deinit_ClockError_ReturnsError( void )
{
    usart_BusConfig_t config = UtUsart_Get_BusConfig();

    UtUsart_Init( &config );

    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( UT_USART_RCC, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Deinit( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_USART_REG->CR1 & USART_CR1_UE );
}


/**
 * \brief   Driver Enable times with over-sampling 8 are calculated in 1/8 bit units.
 *
 * \details Kernel clock 48 MHz, over-sampling 8, 115200 Bd (read back 115246 Bd, sample clock
 *          921969 Hz). Sets assertion time 10 us and reads it back.
 *
 * \par Expected results
 * - DEAT = 9 (10 us x 921969 Hz / 999999), read back (9 + 1) / 921969 Hz = 10 us.
 */
void Ut_Usart_AssertDeassertTimes_Oversampling8_HalfBitUnits( void )
{
    usart_AssertTime_us_t   assertTime   = 0u;
    usart_DeassertTime_us_t deassertTime = 0u;

    Rcc_Get_PeriphClk_Stub( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_8 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_BAUDRATE ) );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_AssertDeassertTimes( UT_USART_BUS, UT_USART_DE_ASSERT_US, 0u ) );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_DEAT_OVER8 << USART_CR1_DEAT_Pos, UT_USART_REG->CR1 & USART_CR1_DEAT );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_AssertDeassertTimes( UT_USART_BUS, &assertTime, &deassertTime ) );
    TEST_ASSERT_EQUAL_UINT8( UT_USART_DE_ASSERT_US, assertTime );
}


/**
 * \brief   Functions with peripheral identification reject peripheral out of range and USART_NULL_PTR
 *          output pointers.
 *
 * \details Calls setters / getters of the public interface not covered by other tests with
 *          USART_BUS_CNT and getters of USART1 with USART_NULL_PTR output pointer. Reads RX count
 *          without data handling.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases, no RCC / NVIC / GPIO / DMA call (strict mocks).
 */
void Ut_Usart_AllFunctions_InvalidArgs_ReturnsError( void )
{
    const usart_PeriphId_t  inv       = USART_BUS_CNT;
    usart_FlagState_t       flag      = USART_FLAG_INACTIVE;
    usart_FunctionState_t   func      = USART_FUNCTION_INACTIVE;
    usart_TransferMode_t    mode      = USART_TRANSFER_MODE_NONE;
    usart_FlowControl_t     flow      = USART_FLOW_CONTROL_NONE;
    usart_DeFeatureState_t  deState   = USART_DE_DISABLED;
    usart_DePolarity_t      dePol     = USART_DE_ACTIVE_HIGH;
    usart_AssertTime_us_t   assertT   = 0u;
    usart_DeassertTime_us_t deassertT = 0u;
    usart_HalfDuplex_t      half      = USART_HALF_DUPLEX_INACTIVE;
    usart_RxDataCnt_t       rxCnt     = 0u;
    usart_DataConfig_t      dataCfg;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TransferMode( inv, USART_TRANSFER_MODE_TX ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TransferMode( inv, &mode ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TransferMode( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_FlowControl( inv, USART_FLOW_CONTROL_NONE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_FlowControl( inv, &flow ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DriverEnableState( inv, USART_DE_DISABLED ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DriverEnableState( inv, &deState ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DriverEnablePolarity( inv, USART_DE_ACTIVE_HIGH ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DriverEnablePolarity( inv, &dePol ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_AssertDeassertTimes( inv, 1u, 1u ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_AssertDeassertTimes( inv, &assertT, &deassertT ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_AssertDeassertTimes( UT_USART_BUS, USART_NULL_PTR, &deassertT ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_Oversampling( inv, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_HalfDuplexState( inv, USART_HALF_DUPLEX_ACTIVE ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_HalfDuplexState( inv, &half ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutActive( inv, 1u ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxTimeoutState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_PinLevels( inv, USART_RX_PIN_STANDARD, USART_TX_PIN_STANDARD ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DataConfig( inv, &dataCfg ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DataConfig( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxStop( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TxState( inv, &func ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxStart( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxStop( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxState( inv, &func ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxCount( inv, &rxCnt ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxCount( UT_USART_BUS, &rxCnt ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_InterruptsActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_InterruptsInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DmaTxRequestActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DmaTxRequestInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DmaTxReqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DmaRxRequestActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_DmaRxRequestInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_DmaRxReqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxNotEmptyIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxNotEmptyIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxNotEmptyIrqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxEmptyIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxEmptyIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TxEmptyIrqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxCompleteIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxCompleteIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_TxCompleteIrqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_IdleIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_IdleIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_IdleIrqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxTimeoutIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxTimeoutIrqState( inv, &flag ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_ErrorIrqActive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_ErrorIrqInactive( inv ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_ErrorIrqState( inv, &flag ) );
}

/* ============================ FIXED DEFECTS =============================== */

/**
 * \brief   Getters reject USART_NULL_PTR output pointer.
 *
 * \details Calls Usart_Get_Oversampling(), Usart_Get_RxTimeoutState() and
 *          Usart_Get_PinLevels() (each pointer) with USART_NULL_PTR output pointer.
 * \note    Bug AB#968: STM32H5 implementation dereferences the output pointers without
 *          USART_NULL_PTR check (write to address 0) - fixed in the STM32G4 implementation.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR in all cases.
 */
void Ut_Usart_Getters_NullPtr_ReturnsError( void )
{
    usart_RxPinLevel_t rxLevel = USART_RX_PIN_STANDARD;
    usart_TxPinLevel_t txLevel = USART_TX_PIN_STANDARD;

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Oversampling( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Oversampling( UT_BASIC_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_RxTimeoutState( UT_USART_BUS, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_PinLevels( UT_USART_BUS, USART_NULL_PTR, &txLevel ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_PinLevels( UT_USART_BUS, &rxLevel, USART_NULL_PTR ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_Oversampling( USART_BUS_CNT, USART_NULL_PTR ) );
}


/**
 * \brief   Idle interrupt is deactivated independently of the transmission complete
 *          interrupt.
 *
 * \details CR1: TCIE and IDLEIE set (idle interrupt enabled during running transmission).
 *          Deactivates the idle interrupt.
 * \note    Bug AB#464 (STM32H5 implementation AB#972): the deactivation read back TCIE
 *          instead of IDLEIE - error after the read-back timeout while TCIE is set.
 *
 * \par Expected results
 * - USART_REQUEST_OK, CR1.IDLEIE cleared, CR1.TCIE unchanged.
 */
void Ut_Usart_Set_IdleIrqInactive_TcIrqEnabled_IdleDisabled( void )
{
    UT_USART_REG->CR1 = USART_CR1_TCIE | USART_CR1_IDLEIE;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_IdleIrqInactive( UT_USART_BUS ) );

    TEST_ASSERT_EQUAL_HEX32( USART_CR1_TCIE, UT_USART_REG->CR1 & ( USART_CR1_TCIE | USART_CR1_IDLEIE ) );
}


/**
 * \brief   Interrupt source activation reports failed NVIC activation.
 *
 * \details Nvic_Set_PeriphIrq_Active() returns error. Activates RXNE, TXE, TC, IDLE and
 *          error interrupt.
 * \note    Bug AB#974 (STM32H5 implementation): the result of the NVIC activation was
 *          ignored - USART_REQUEST_OK returned although the interrupt can not be serviced.
 *
 * \par Expected results
 * - USART_REQUEST_ERROR for every interrupt source (enable bits are set).
 */
void Ut_Usart_Set_IrqActive_NvicError_ReturnsError( void )
{
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_RxNotEmptyIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxEmptyIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_TxCompleteIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_IdleIrqActive( UT_USART_BUS ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_ErrorIrqActive( UT_USART_BUS ) );

    const uint32_t irqBits = USART_CR1_RXNEIE_RXFNEIE |
                             USART_CR1_TXEIE_TXFNFIE  |
                             USART_CR1_TCIE           |
                             USART_CR1_IDLEIE         |
                             USART_CR1_PEIE;

    TEST_ASSERT_EQUAL_HEX32( irqBits, UT_USART_REG->CR1 & irqBits );
}


/**
 * \brief   Maximal receiver timeout is accepted.
 *
 * \details Activates receiver timeout USART_RX_TIMEOUT_MAX (0xFFFFFF).
 * \note    Bug AB#971: STM32H5 implementation refuses USART_RX_TIMEOUT_MAX - fixed in the
 *          STM32G4 implementation.
 *
 * \par Expected results
 * - USART_REQUEST_OK, CR2.RTOEN set, RTOR.RTO = 0xFFFFFF.
 */
void Ut_Usart_Set_RxTimeoutActive_MaximalValue_Accepted( void )
{
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_RxTimeoutActive( UT_USART_BUS, USART_RX_TIMEOUT_MAX ) );

    TEST_ASSERT_EQUAL_HEX32( USART_CR2_RTOEN, UT_USART_REG->CR2 & USART_CR2_RTOEN );
    TEST_ASSERT_EQUAL_HEX32( USART_RTOR_RTO, UT_USART_REG->RTOR & USART_RTOR_RTO );
}


/**
 * \brief   Driver Enable times of USART are calculated in sample time units without overflow.
 *
 * \details Kernel clock 48 MHz, over-sampling 16, 3 MBd (sample clock 48 MHz). Sets
 *          assertion / de-assertion time 177 us, then 1 us / 0 us and reads them back. Clears
 *          BRR and reads the times.
 * \note    Bug AB#970: STM32H5 implementation calculates time x baud rate x over-sampling in
 *          32 bits (177 x 170 MHz wraps to DEAT = 25) and divides by zero without configured
 *          baud rate - fixed in the STM32G4 implementation.
 *
 * \par Expected results
 * - 177 us: DEAT = DEDT = 31 (limit).
 * - 1 us / 0 us: DEAT = 31 (48 limited), DEDT = 0; read back 0 us / 0 us ((DEAT + 1) / 48 MHz
 *   and (DEDT + 1) / 48 MHz are below 1 us).
 * - BRR = 0: Usart_Get_AssertDeassertTimes() / Usart_Set_AssertDeassertTimes() return
 *   USART_REQUEST_ERROR.
 */
void Ut_Usart_AssertDeassertTimes_HighBaudrate_NoOverflow( void )
{
    usart_AssertTime_us_t   assertTime   = UINT8_MAX;
    usart_DeassertTime_us_t deassertTime = UINT8_MAX;
    const uint32_t          deBits       = USART_CR1_DEAT | USART_CR1_DEDT;

    Rcc_Get_PeriphClk_Stub( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_MAX_BAUDRATE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_USART_BRR_MANTISSA_MIN, UT_USART_REG->BRR );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK,
                       Usart_Set_AssertDeassertTimes( UT_USART_BUS, UT_USART_DE_LONG_US, UT_USART_DE_LONG_US ) );
    TEST_ASSERT_EQUAL_HEX32( deBits, UT_USART_REG->CR1 & deBits );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_AssertDeassertTimes( UT_USART_BUS, 1u, 0u ) );
    TEST_ASSERT_EQUAL_HEX32( USART_CR1_DEAT, UT_USART_REG->CR1 & deBits );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_AssertDeassertTimes( UT_USART_BUS, &assertTime, &deassertTime ) );
    TEST_ASSERT_EQUAL_UINT8( 0u, assertTime );
    TEST_ASSERT_EQUAL_UINT8( 0u, deassertTime );

    UT_USART_REG->BRR = 0u;
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Get_AssertDeassertTimes( UT_USART_BUS, &assertTime, &deassertTime ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_ERROR, Usart_Set_AssertDeassertTimes( UT_USART_BUS, 1u, 1u ) );
}


/**
 * \brief   Driver Enable times of USART with usual baud rate are written and read back.
 *
 * \details Kernel clock 48 MHz, over-sampling 16, 115200 Bd (read back 115108 Bd, sample clock
 *          1.8417 MHz). Sets assertion time 10 us and de-assertion time 5 us and reads them back.
 *
 * \par Expected results
 * - DEAT = 18, DEDT = 9 (time x 1.8417 MHz / 999999).
 * - Read back (DEAT + 1) / 1.8417 MHz = 10 us, (DEDT + 1) / 1.8417 MHz = 5 us.
 */
void Ut_Usart_AssertDeassertTimes_115200Bd_RegisterAndReadBack( void )
{
    usart_AssertTime_us_t   assertTime   = 0u;
    usart_DeassertTime_us_t deassertTime = 0u;

    Rcc_Get_PeriphClk_Stub( UtUsart_RccGetClkStub );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Oversampling( UT_USART_BUS, USART_OVERSAMPLING_16 ) );
    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_Baudrate( UT_USART_BUS, UT_USART_BAUDRATE ) );

    const uint32_t deBits = USART_CR1_DEAT | USART_CR1_DEDT;
    const uint32_t deRegs = ( UT_USART_DEAT_OVER16 << USART_CR1_DEAT_Pos ) |
                            ( UT_USART_DEDT_OVER16 << USART_CR1_DEDT_Pos );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK,
                       Usart_Set_AssertDeassertTimes( UT_USART_BUS, UT_USART_DE_ASSERT_US, UT_USART_DE_DEASSERT_US ) );
    TEST_ASSERT_EQUAL_HEX32( deRegs, UT_USART_REG->CR1 & deBits );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_AssertDeassertTimes( UT_USART_BUS, &assertTime, &deassertTime ) );
    TEST_ASSERT_EQUAL_UINT8( UT_USART_DE_ASSERT_US, assertTime );
    TEST_ASSERT_EQUAL_UINT8( UT_USART_DE_DEASSERT_US, deassertTime );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief NVIC handler registration stub - stores ISR of the USART.
 */
static nvic_RequestState_t UtUsart_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                       const nvic_IsrCallback_t irqHandler,
                                                       int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( utUsart_Nvic, irqId );
    TEST_ASSERT_NOT_NULL( irqHandler );

    utUsart_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief RCC kernel clock stub of USART1 / USART2 - returns \ref utUsart_ClkHz.
 */
static rcc_RequestState_t UtUsart_RccGetClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    (void)callCnt;

    if( ( UT_USART_RCC != periphId ) &&
        ( UT_BASIC_RCC != periphId )    )
    {
        TEST_FAIL_MESSAGE( "Kernel clock of unexpected peripheral" );
    }
    else
    {
        /* Clock of tested peripheral */
    }

    *periphClk = utUsart_ClkHz;

    return ( RCC_REQUEST_OK );
}


/**
 * \brief RCC clock state stub - returns inactive clock.
 */
static rcc_RequestState_t UtUsart_RccGetStateStub( rcc_PeriphId_t periphId,
                                                   rcc_FunctionState_t * const funcState,
                                                   int callCnt )
{
    (void)callCnt;
    (void)periphId;

    *funcState = RCC_FUNCTION_INACTIVE;

    return ( RCC_REQUEST_OK );
}


/**
 * \brief Ignores all calls of RCC / NVIC / GPIO functions used by peripheral configuration
 *        and data handling, DMA functions are replaced by recording stubs.
 */
static void UtUsart_Ignore_PeriphMocks( void )
{
    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    Gpio_Init_IgnoreAndReturn( GPIO_REQUEST_OK );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtUsart_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
    UtUsart_Stub_DmaMocks();
}


/**
 * \brief Releases data handling of the previous test (static module context) and
 *        re-initializes the mocks.
 */
static void UtUsart_Release( void )
{
    UtUsart_Ignore_PeriphMocks();

    for( usart_PeriphId_t usartId = (usart_PeriphId_t)0u; USART_BUS_CNT > usartId; usartId++ )
    {
        (void)Usart_Deinit( usartId );
    }

    MockRcc_Port_Destroy();
    MockNvic_Port_Destroy();
    MockGpio_Port_Destroy();
    MockDma_Port_Destroy();
    MockRcc_Port_Init();
    MockNvic_Port_Init();
    MockGpio_Port_Init();
    MockDma_Port_Init();
}


/**
 * \brief Returns bus configuration of USART1 (defaults, oversampling 16).
 */
static usart_BusConfig_t UtUsart_Get_BusConfig( void )
{
    usart_BusConfig_t config;

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Get_DefaultConfig( &config ) );
    config.PeriphId = UT_USART_BUS;

    return ( config );
}


/**
 * \brief Returns data handling configuration of both directions in the same mode (DMA: TX
 *        DMA1 channel 1, RX DMA1 channel 2).
 *
 * \param xferMode [in]: Transmission and reception mode
 * \param rxSize   [in]: Reception buffer size
 */
static usart_DataConfig_t UtUsart_Get_DataConfig( usart_XferMode_t xferMode, usart_RxDataCnt_t rxSize )
{
    usart_DataConfig_t dataConfig;

    dataConfig.TxMode             = xferMode;
    dataConfig.RxMode             = xferMode;
    dataConfig.RxBuffer           = utUsart_RxBuf;
    dataConfig.RxBufferSize       = rxSize;
    dataConfig.RxBufferMode       = USART_BUFFER_MODE_ONE_SHOT;
    dataConfig.RxEndMode          = USART_RX_END_NONE;
    dataConfig.TxDmaPeriphId      = USART_DMA_PERIPH_1;
    dataConfig.TxDmaChannelId     = USART_DMA_CHANNEL_1;
    dataConfig.TxDmaPriority      = USART_DMA_PRIORITY_LOW;
    dataConfig.RxDmaPeriphId      = USART_DMA_PERIPH_1;
    dataConfig.RxDmaChannelId     = USART_DMA_CHANNEL_2;
    dataConfig.RxDmaPriority      = USART_DMA_PRIORITY_HIGH;
    dataConfig.IrqPriority        = UT_USART_PRIO;
    dataConfig.TxCompleteCallback = UtUsart_TxCompleteCallback;
    dataConfig.RxHalfCallback     = UtUsart_RxHalfCallback;
    dataConfig.RxCompleteCallback = UtUsart_RxCompleteCallback;
    dataConfig.RxEndCallback      = UtUsart_RxEndCallback;
    dataConfig.ErrorCallback      = UtUsart_ErrorCallback;

    return ( dataConfig );
}


/**
 * \brief Initializes USART1 with ignored RCC / GPIO calls.
 *
 * \param busConfig [in]: Bus configuration
 */
static void UtUsart_Init( usart_BusConfig_t * const busConfig )
{
    Rcc_Get_PeriphState_StubWithCallback( UtUsart_RccGetStateStub );
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_ResetInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( UtUsart_RccGetClkStub );
    Gpio_Init_IgnoreAndReturn( GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Init( busConfig ) );
}


/**
 * \brief Calls the captured USART ISR with given ISR register flags.
 *
 * \param isrFlags [in]: Value of the ISR register
 */
static void UtUsart_Call_Isr( uint32_t isrFlags )
{
    TEST_ASSERT_NOT_NULL_MESSAGE( utUsart_Isr, "USART ISR not registered" );

    UT_USART_REG->ISR = isrFlags;
    utUsart_Isr();
}


/**
 * \brief NVIC handler registration stub of any USART/UART peripheral - stores the handler.
 */
static nvic_RequestState_t UtUsart_NvicAnyHandlerStub( nvic_PeriphIrqList_t irqId,
                                                       const nvic_IsrCallback_t irqHandler,
                                                       int callCnt )
{
    (void)irqId;
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( irqHandler );

    utUsart_AnyIsr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief Replaces DMA functions by recording stubs (\ref utUsart_DmaChannel).
 */
static void UtUsart_Stub_DmaMocks( void )
{
    Dma_Get_DefaultConfig_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Init_Stub( UtUsart_DmaInitStub );
    Dma_Set_TransferActive_Stub( UtUsart_DmaActiveStub );
    Dma_Set_TransferInactive_Stub( UtUsart_DmaInactiveStub );
    Dma_Set_MemoryAddr_Stub( UtUsart_DmaMemoryAddrStub );
    Dma_Set_DataCount_Stub( UtUsart_DmaDataCountStub );
    Dma_Get_DataCount_Stub( UtUsart_DmaGetDataCountStub );
    Dma_Set_HalfTransferIrqActive_Stub( UtUsart_DmaHtIrqOnStub );
    Dma_Set_HalfTransferIrqInactive_Stub( UtUsart_DmaHtIrqOffStub );
    Dma_Set_TransferCompleteIrqActive_Stub( UtUsart_DmaTcIrqOnStub );
    Dma_Set_TransferCompleteIrqInactive_Stub( UtUsart_DmaTcIrqOffStub );
    Dma_Set_TransferErrorIrqActive_Stub( UtUsart_DmaTeIrqOnStub );
    Dma_Set_TransferErrorIrqInactive_Stub( UtUsart_DmaTeIrqOffStub );
    Dma_Set_InterruptActive_Stub( UtUsart_DmaNvicOnStub );
    Dma_Set_InterruptInactive_Stub( UtUsart_DmaNvicOffStub );
    Dma_Set_TransferCompleteIsrHandler_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_HalfTransferIsrHandler_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferErrorIsrHandler_IgnoreAndReturn( DMA_REQUEST_OK );
}


/**
 * \brief Configures data handling of USART1 with ignored RCC / NVIC / GPIO and stubbed DMA
 *        calls.
 *
 * \param dataConfig [in]: Data handling configuration
 */
static void UtUsart_Set_DataConfig( const usart_DataConfig_t * const dataConfig )
{
    UtUsart_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( USART_REQUEST_OK, Usart_Set_DataConfig( UT_USART_BUS, dataConfig ) );
}


/** \brief Dma_Init() stub - captures configuration, returns \ref utUsart_DmaInitState */
static dma_RequestState_t UtUsart_DmaInitStub( dma_ConfigStruct_t * const dmaConfig, int callCnt )
{
    (void)callCnt;

    if( UT_USART_DMA_CFG_CNT > utUsart_DmaInitCnt )
    {
        utUsart_DmaConfig[ utUsart_DmaInitCnt ] = *dmaConfig;
    }
    else
    {
        /* Capture buffer full - only the count is recorded */
    }

    utUsart_DmaInitCnt++;

    return ( utUsart_DmaInitState );
}


/** \brief Returns record of DMA channel calls */
static ut_UsartDmaChannel_t* UtUsart_Get_DmaChannel( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel )
{
    TEST_ASSERT_TRUE( DMA_PERIPH_CNT > dmaBus );
    TEST_ASSERT_TRUE( UT_USART_DMA_CHANNELS > dmaChannel );

    return ( &utUsart_DmaChannel[ dmaBus ][ dmaChannel ] );
}


/** \brief Dma_Set_TransferActive() stub */
static dma_RequestState_t UtUsart_DmaActiveStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->ActiveCnt++;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_TransferInactive() stub */
static dma_RequestState_t UtUsart_DmaInactiveStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->InactiveCnt++;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_MemoryAddr() stub */
static dma_RequestState_t UtUsart_DmaMemoryAddrStub( dma_PeriphId_t dmaBus,
                                                     dma_ChannelId_t dmaChannel,
                                                     dma_MemoryAddr_t memoryAddr,
                                                     int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->MemoryAddr = memoryAddr;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_DataCount() stub */
static dma_RequestState_t UtUsart_DmaDataCountStub( dma_PeriphId_t dmaBus,
                                                    dma_ChannelId_t dmaChannel,
                                                    dma_DataCount_t dataCount,
                                                    int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->DataCount = dataCount;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Get_DataCount() stub - returns \ref utUsart_DmaRemaining */
static dma_RequestState_t UtUsart_DmaGetDataCountStub( dma_PeriphId_t dmaBus,
                                                       dma_ChannelId_t dmaChannel,
                                                       dma_DataCount_t * const dataCount,
                                                       int callCnt )
{
    (void)callCnt;
    (void)UtUsart_Get_DmaChannel( dmaBus, dmaChannel );
    *dataCount = utUsart_DmaRemaining;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_HalfTransferIrqActive() stub */
static dma_RequestState_t UtUsart_DmaHtIrqOnStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->HtIrq = 1u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_HalfTransferIrqInactive() stub */
static dma_RequestState_t UtUsart_DmaHtIrqOffStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->HtIrq = 0u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_TransferCompleteIrqActive() stub */
static dma_RequestState_t UtUsart_DmaTcIrqOnStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->TcIrq = 1u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_TransferCompleteIrqInactive() stub */
static dma_RequestState_t UtUsart_DmaTcIrqOffStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->TcIrq = 0u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_TransferErrorIrqActive() stub */
static dma_RequestState_t UtUsart_DmaTeIrqOnStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->TeIrq = 1u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_TransferErrorIrqInactive() stub */
static dma_RequestState_t UtUsart_DmaTeIrqOffStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->TeIrq = 0u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_InterruptActive() stub */
static dma_RequestState_t UtUsart_DmaNvicOnStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->NvicIrq = 1u;
    return ( DMA_REQUEST_OK );
}


/** \brief Dma_Set_InterruptInactive() stub */
static dma_RequestState_t UtUsart_DmaNvicOffStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    UtUsart_Get_DmaChannel( dmaBus, dmaChannel )->NvicIrq = 0u;
    return ( DMA_REQUEST_OK );
}


/** \brief Transmission complete callback */
static void UtUsart_TxCompleteCallback( void )
{
    utUsart_TxCompleteCnt++;
}


/** \brief Receive buffer half filled callback */
static void UtUsart_RxHalfCallback( void )
{
    utUsart_RxHalfCnt++;
}


/** \brief Receive buffer filled callback */
static void UtUsart_RxCompleteCallback( void )
{
    utUsart_RxCompleteCnt++;
}


/**
 * \brief End of received message callback.
 *
 * \param rxCnt [in]: Count of received bytes
 */
static void UtUsart_RxEndCallback( usart_RxDataCnt_t rxCnt )
{
    utUsart_RxEndBytes = rxCnt;
    utUsart_RxEndCnt++;
}


/**
 * \brief Data transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void UtUsart_ErrorCallback( usart_XferErrorId_t errorId )
{
    utUsart_LastError = errorId;
    utUsart_ErrorCnt++;
}
