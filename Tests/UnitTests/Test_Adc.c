/**
 * \author Mr.Nobody
 * \file Test_Adc.c
 * \ingroup Adc
 * \brief Unit tests of Analog-to-Digital Converter (ADC) module.
 *
 * Adc.c, Adc_Isr.c, Adc_Poll.c and Adc_Dma.c are compiled unchanged with real
 * LL drivers. ADC registers are emulated by RegMem, RCC, NVIC, GPIO and GPDMA
 * modules are mocked by CMock. ADC ISR registered in NVIC is captured by stub
 * and called directly to test interrupt data handling.
 *
 * Sequences where the ADC reacts on a CR write (calibration end, disable, stop
 * of conversion) are emulated by HW model running in background thread
 * (Ut_Adc_HwModel). Tests without the model check register values only.
 *
 * \note Emulated registers are plain memory - ISR flags are not cleared by
 *       data register reads, tests preset the flags handled by the module
 *       before each step. ADRDY is set by the module itself (write of ADRDY
 *       to ISR before enable).
 *
 * \note Clock source, channel inputs and data handling are kept in static
 *       module context - setUp() releases them (Adc_Deinit and clock source
 *       HCLK with ignored mocks) and re-initializes the mocks.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "UtCommon.h"                       /* Common test helpers            */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Adc_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockGpdma_Port.h"                 /* GPDMA module mock              */
#include "Stm32_adc.h"                      /* ADC registers definition       */
#include <string.h>                         /* memset                         */
/* ============================= TYPEDEFS =================================== */

/** \brief Record of the calls of one GPDMA channel (Gpdma_* stubs) */
typedef struct
{
    uint32_t            ActiveCnt;      /**< Gpdma_Set_ChannelActive() calls          */
    uint32_t            InactiveCnt;    /**< Gpdma_Set_ChannelInactive() calls        */
    uint32_t            IrqOnCnt;       /**< Gpdma_Set_InterruptActive() calls        */
    uint32_t            IrqOffCnt;      /**< Gpdma_Set_InterruptInactive() calls      */
    uint32_t            PrioCnt;        /**< Gpdma_Set_Priority() calls               */
    uint32_t            HalfIsrCnt;     /**< Gpdma_Set_HalfTransferIsrHandler() calls */
    uint32_t            HalfOnCnt;      /**< Gpdma_Set_HalfTransferIrqActive() calls  */
    uint32_t            HalfOffCnt;     /**< Gpdma_Set_HalfTransferIrqInactive() calls */
    gpdma_Priority_t    Prio;           /**< Last priority                            */
    gpdma_BlockSize_t   BlockSize;      /**< Last block size                          */
    gpdma_DstAddr_t     DstAddr;        /**< Last destination address                 */
}   utAdc_DmaChannel_t;

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 Ut_Adc_HwModel              ( void );
static void                 Ut_Adc_Set_ModelActive      ( void );
static rcc_RequestState_t   Ut_Adc_RccGetClkStub        ( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt );
static gpio_RequestState_t  Ut_Adc_GpioInitStub         ( gpio_Config_t *gpioConfig, int callCnt );
static nvic_RequestState_t  Ut_Adc_NvicSetHandlerStub   ( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt );
static void                 Ut_Adc_Ignore_PeriphMocks   ( void );
static void                 Ut_Adc_Reset_Mocks          ( void );
static void                 Ut_Adc_Release              ( void );
static adc_PeriphConfig_t   Ut_Adc_Get_PeriphConfig     ( adc_TransferMode_t xferMode, adc_BufferSize_t bufferSize );
static void                 Ut_Adc_PeriphInit           ( adc_PeriphConfig_t * const periphConfig );
static void                 Ut_Adc_Set_Enabled          ( void );
static void                 Ut_Adc_Call_Isr             ( uint32_t isrFlags );
static void                 Ut_Adc_Setup_DmaMocks       ( void );
static adc_PeriphConfig_t   Ut_Adc_Get_DmaPeriphConfig  ( void );
static utAdc_DmaChannel_t * Ut_Adc_Get_DmaChannel       ( const adc_DataConfig_t * const dataConfig );
static gpdma_RequestState_t Ut_Adc_DmaDefaultConfigStub ( gpdma_ConfigStruct_t * const configStruct, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaInitStub          ( gpdma_ConfigStruct_t * const configStruct, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaActiveStub        ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaInactiveStub      ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaIrqOnStub         ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaIrqOffStub        ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaPrioStub          ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_Priority_t channelPrio, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaHalfIsrStub       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_IsrCallback_t * const irqHandler, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaHalfOnStub        ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaHalfOffStub       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaBlockSizeStub     ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t blockSize, int callCnt );
static gpdma_RequestState_t Ut_Adc_DmaDstAddrStub       ( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_DstAddr_t destAddr, int callCnt );

static void                 Ut_Adc_HalfCallback         ( void );
static void                 Ut_Adc_CompleteCallback     ( void );
static void                 Ut_Adc_InjCallback          ( void );
static void                 Ut_Adc_ErrorCallback        ( adc_ErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** ADC peripheral used by tests (available on all supported MCUs) */
#define UT_ADC_PERIPH                       ( ADC_PERIPH_1 )
#define UT_ADC_REG                          ( ADC1 )
#define UT_ADC_COMMON                       ( ADC12_COMMON )
#define UT_ADC_NVIC                         ( NVIC_PERIPH_IRQ_ADC1 )

/** Clock frequencies returned by RCC mock [Hz] */
#define UT_ADC_HCLK_HZ                      ( 64000000u )
#define UT_ADC_CSI_HZ                       ( 4000000u )
#define UT_ADC_HSE_HZ                       ( 8000000u )

/** Internal channels of ADC1 */
#define UT_ADC_VREF_CHANNEL                 ( ADC_CHANNEL_17 )
#define UT_ADC_TEMP_CHANNEL                 ( ADC_CHANNEL_16 )

/** Interrupt priority of test configurations */
#define UT_ADC_PRIO                         ( 7u )

/** Size of the test data buffer */
#define UT_ADC_BUF_SIZE                     ( 8u )

/** Count of samples of the DMA test buffers */
#define UT_ADC_DMA_SAMPLES                  ( 4u )

/** Count of GPDMA configurations stored by the Gpdma_Init() stub */
#define UT_ADC_DMA_CFG_CNT                  ( 4u )

/** Count of GPDMA channels recorded per GPDMA peripheral */
#define UT_ADC_DMA_CHANNELS                 ( 16u )

/** GPDMA errors reported to the user by the module */
#define UT_ADC_DMA_ERROR_MASK               ( GPDMA_ERROR_TRANSFER | GPDMA_ERROR_CONFIG_UPDATE | GPDMA_ERROR_CONFIG_ERROR | GPDMA_ERROR_TRIG_OVERRUN )

/** ADC CR bits written by the module and handled by HW model */
#define UT_ADC_CR_HW_BITS                   ( ADC_CR_ADCAL | ADC_CR_ADDIS | ADC_CR_ADSTP | ADC_CR_JADSTP )

/** Regular group conversion mode bits of ADC_CFGR (RM0481 Rev 5 28.6.4): CONT bit 13, DISCEN bit 16,
 *  DISCNUM[2:0] bits 19:17 (count of ranks - 1), JAUTO bit 25 */
#define UT_ADC_CFGR_CONT                    ( 1uL << 13u )
#define UT_ADC_CFGR_DISCEN                  ( 1uL << 16u )
#define UT_ADC_CFGR_DISCNUM_POS             ( 17u )
#define UT_ADC_CFGR_DISCNUM_MAX             ( 7uL )
#define UT_ADC_CFGR_JAUTO                   ( 1uL << 25u )
#define UT_ADC_CFGR_MODE_BITS               ( UT_ADC_CFGR_CONT | UT_ADC_CFGR_DISCEN | ( UT_ADC_CFGR_DISCNUM_MAX << UT_ADC_CFGR_DISCNUM_POS ) )

/** Count of regular discontinuous modes (1 - 8 ranks per trigger) */
#define UT_ADC_DISCONT_MODE_CNT             ( 8u )

/** Analog watch-dog 1 channel selection bits of ADC_CFGR (RM0481 Rev 5 28.6.4): AWD1CH[4:0] bits 30:26,
 *  JAWD1EN bit 24, AWD1EN bit 23, AWD1SGL bit 22 */
#define UT_ADC_CFGR_AWD1CH_POS              ( 26u )
#define UT_ADC_CFGR_AWD1CH_MAX              ( 0x1FuL )
#define UT_ADC_CFGR_JAWD1EN                 ( 1uL << 24u )
#define UT_ADC_CFGR_AWD1EN                  ( 1uL << 23u )
#define UT_ADC_CFGR_AWD1SGL                 ( 1uL << 22u )
#define UT_ADC_CFGR_AWD1_BITS               ( ( UT_ADC_CFGR_AWD1CH_MAX << UT_ADC_CFGR_AWD1CH_POS ) | UT_ADC_CFGR_JAWD1EN | UT_ADC_CFGR_AWD1EN | UT_ADC_CFGR_AWD1SGL )

/** Analog watch-dog 2 / 3 channel selection AWDxCH[19:0] (RM0481 Rev 5 28.6.19, 28.6.20): all 20 channels */
#define UT_ADC_AWDCR_ALL_CHANNELS           ( 0x000FFFFFuL )

/** Count of ADC channels monitored by analog watch-dog 2 / 3 */
#define UT_ADC_AWD_CHANNEL_CNT              ( 20u )

/* ============================== MACROS ==================================== */

/** ADC_CFGR value of the regular discontinuous mode converting rankCnt ranks per trigger */
#define UT_ADC_CFGR_DISCONT( rankCnt )      ( UT_ADC_CFGR_DISCEN | ( ( (uint32_t)(rankCnt) - 1u ) << UT_ADC_CFGR_DISCNUM_POS ) )

/** ADC_CFGR value of analog watch-dog 1 monitoring one channel (groupBits: AWD1EN and / or JAWD1EN) */
#define UT_ADC_CFGR_AWD1_SINGLE( channel, groupBits )  ( ( (uint32_t)(channel) << UT_ADC_CFGR_AWD1CH_POS ) | UT_ADC_CFGR_AWD1SGL | (groupBits) )

/* ========================== LOCAL VARIABLES =============================== */

/** ISR registered in NVIC for the ADC */
static nvic_IsrCallback_t       utAdc_Isr;

/** NVIC interrupt expected by the handler registration stub */
static nvic_PeriphIrqList_t     utAdc_NvicIrq;

/** ADC peripherals handled by the HW model */
static ADC_TypeDef * const      utAdc_ModelReg[ ] =
{
    ADC1,
#if defined (ADC2)
    ADC2,
#endif /* ADC2 */
#if defined (ADC3)
    ADC3,
#endif /* ADC3 */
};

/** GPIO configuration of the last Gpio_Init call and count of calls */
static gpio_Config_t            utAdc_GpioConfig;
static uint32_t                 utAdc_GpioInitCnt;

/** Conversion data buffer */
static adc_Data_t               utAdc_Buffer[ UT_ADC_BUF_SIZE ];

/** Counts of callback calls */
static uint32_t                 utAdc_HalfCnt;
static uint32_t                 utAdc_CompleteCnt;
static uint32_t                 utAdc_InjCnt;
static uint32_t                 utAdc_ErrorCnt;

/** Parameter of the last error callback */
static adc_ErrorId_t            utAdc_LastError;

/** GPDMA configurations of Gpdma_Init() calls (structure and transfer configuration) */
static gpdma_ConfigStruct_t     utAdc_DmaConfig[ UT_ADC_DMA_CFG_CNT ];
static gpdma_TransferConfig_t   utAdc_DmaXferConfig[ UT_ADC_DMA_CFG_CNT ];
static uint32_t                 utAdc_DmaInitCnt;

/** Return values of the Gpdma_Get_DefaultConfig(), Gpdma_Init(), Gpdma_Set_ChannelActive() and Gpdma_Set_ChannelInactive() stubs */
static gpdma_RequestState_t     utAdc_DmaDefaultState;
static gpdma_RequestState_t     utAdc_DmaInitState;
static gpdma_RequestState_t     utAdc_DmaActiveState;
static gpdma_RequestState_t     utAdc_DmaInactiveState;

/** Records of GPDMA channel calls */
static utAdc_DmaChannel_t       utAdc_DmaChannel[ GPDMA_PERIPH_CNT ][ UT_ADC_DMA_CHANNELS ];

/**
 * Selector of the GPDMA channel of the next DMA configuration. The GPDMA channel ownership of
 * the module is static (a configured channel is reused, Gpdma_Init() is not called again), so
 * every DMA test configures a channel different from the previous test.
 */
static uint32_t                 utAdc_DmaChannelSel;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    /* Stops HW model of previous test and clears registers */
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    Ut_Adc_Release();

    utAdc_Isr         = ADC_NULL_PTR;
    utAdc_NvicIrq     = UT_ADC_NVIC;
    utAdc_GpioInitCnt = 0u;
    utAdc_HalfCnt     = 0u;
    utAdc_CompleteCnt = 0u;
    utAdc_InjCnt      = 0u;
    utAdc_ErrorCnt    = 0u;
    utAdc_LastError   = ADC_ERROR_CNT;

    for( uint32_t idx = 0u; UT_ADC_BUF_SIZE > idx; idx++ )
    {
        utAdc_Buffer[ idx ] = 0u;
    }
}


void tearDown( void )
{
    (void)RegMem_Set_ModelInactive();
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Adc_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure.
 *
 * \par Expected results
 * - Version is 1.0.0 (Major 1, Minor 0, Patch 0).
 */
void Ut_Adc_Get_ModuleVersion_ReturnsVersion( void )
{
    const adc_ModuleVersion_t version = Adc_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( 1u, version.Major );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( 0u, version.Patch );
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   Adc_Init() rejects ADC_NULL_PTR configuration.
 *
 * \details Calls Adc_Init() with ADC_NULL_PTR pointer.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - No other module is called (strict mocks without expectations).
 */
void Ut_Adc_Init_NullConfig_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Init() rejects clock configurations out of ADC limits.
 *
 * \details Calls Adc_Init() with (RCC clock stub HCLK 64 MHz, CSI 4 MHz):
 * - synchronous HCLK clock with not supported divider 8,
 * - CSI / 4 = 1 MHz, below minimal ADC clock frequency,
 * - invalid clock source ADC_CLK_SRC_CNT.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - Clock source is not activated in RCC (no Rcc_Set_PeriphActive call expected).
 */
void Ut_Adc_Init_InvalidClock_ReturnsErrorWithoutClockSelection( void )
{
    adc_Config_t config = { 0 };

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    /* Synchronous clock (HCLK) supports dividers 1, 2, 4 only */
    config.ClockSource  = ADC_CLK_SRC_HCLK;
    config.ClockDivider = ADC_CLK_DIV_8;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    /* CSI / 4 = 1 MHz is below minimal ADC clock */
    config.ClockSource  = ADC_CLK_SRC_CSI;
    config.ClockDivider = ADC_CLK_DIV_4;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    config.ClockSource  = ADC_CLK_SRC_CNT;
    config.ClockDivider = ADC_CLK_DIV_1;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );
}


/**
 * \brief   Adc_Init() without used peripheral configures only the ADC clock.
 *
 * \details Calls Adc_Init() with clock HCLK / 2 and all peripheral slots empty
 *          (no regular and no injected channel).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned, RCC_PERIPH_ADC_HCLK is activated in RCC.
 * - Common clock CKMODE = synchronous HCLK / 2.
 * - ADC1 is not powered up and not enabled (ADVREGEN = ADEN = 0).
 * - Adc_Get_ClockSource() / Adc_Get_ClockDivider() return HCLK and divider 2.
 */
void Ut_Adc_Init_NoPeripheralUsed_ClockConfiguredOnly( void )
{
    adc_Config_t config = { 0 };
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    config.ClockSource  = ADC_CLK_SRC_HCLK;
    config.ClockDivider = ADC_CLK_DIV_2;

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HCLK, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_SYNC_PCLK_DIV2, LL_ADC_GetCommonClock( UT_ADC_COMMON ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADVREGEN ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_HCLK, clkSrc );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_2, clkDiv );
}


/**
 * \brief   Adc_Init() rejects peripheral slot with different PeriphId.
 *
 * \details Configuration slot of ADC1 is filled with valid configuration, but its
 *          PeriphId is set to ADC2. Peripheral mocks are ignored.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - ADC1 is not enabled (ADEN = 0).
 * - Ignored on MCUs with one ADC (STM32H503 - test function exists always, the
 *   runner collects test functions without preprocessor).
 */
void Ut_Adc_Init_PeripheralIdMismatch_ReturnsError( void )
{
#if !defined(ADC2)
    TEST_IGNORE_MESSAGE( "MCU has only one ADC" );
#else
    adc_Config_t config = { 0 };

    config.ClockSource  = ADC_CLK_SRC_HCLK;
    config.ClockDivider = ADC_CLK_DIV_1;
    config.PeriphConfig[ ADC_PERIPH_1 ] = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    config.PeriphConfig[ ADC_PERIPH_1 ].PeriphId = ADC_PERIPH_2;

    Ut_Adc_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADEN );
#endif /* ADC2 */
}


/**
 * \brief   Adc_Init() initializes and enables used peripheral.
 *
 * \details Calls Adc_Init() with clock HCLK / 1 and ADC1 slot configured for one
 *          regular VREF channel in polling mode. HW model handles calibration.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADC1 is out of deep power-down, voltage regulator and ADC are enabled
 *   (ADVREGEN = ADEN = 1, DEEPPWD = 0).
 */
void Ut_Adc_Init_VrefPeripheral_PeripheralEnabled( void )
{
    adc_Config_t config = { 0 };

    config.ClockSource  = ADC_CLK_SRC_HCLK;
    config.ClockDivider = ADC_CLK_DIV_1;
    config.PeriphConfig[ ADC_PERIPH_1 ] = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADVREGEN, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADVREGEN | ADC_CR_DEEPPWD ) );
}

/* ============================== CLOCK ===================================== */

/**
 * \brief   Adc_Set_ClockSource() activates the source in RCC and stores it.
 *
 * \details
 * 1. Sets HSI clock source with successful RCC activation.
 * 2. Sets CSI clock source with failing RCC activation.
 * 3. Calls Adc_Get_ClockSource() with ADC_NULL_PTR pointer.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, RCC_PERIPH_ADC_HSI activated, read back source is HSI.
 * 2. ADC_REQUEST_ERROR, read back source stays HSI.
 * 3. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_ClockSource_RccActivatedAndShadowUpdated( void )
{
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HSI, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_HSI ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_HSI, clkSrc );

    /* RCC error - source is not changed */
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_CSI, RCC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_CSI ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_HSI, clkSrc );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ClockSource( ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Set_ClockSource() rejects invalid source and enabled ADC.
 *
 * \details
 * 1. Sets invalid clock source ADC_CLK_SRC_CNT.
 * 2. Presets ADEN (ADC enabled) and sets HSI clock source.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in both cases.
 * - RCC is not called (no expectation on RCC mock).
 */
void Ut_Adc_Set_ClockSource_InvalidOrEnabled_ReturnsErrorWithoutRcc( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_CNT ) );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSI ) );
}


/**
 * \brief   Adc_Set_ClockDivider() with synchronous HCLK source sets CKMODE.
 *
 * \details Sets dividers 1, 2 and 4 (clock source HCLK 64 MHz from setUp), then
 *          not supported divider 8, invalid divider and ADC_NULL_PTR read pointer.
 *
 * \par Expected results
 * - Dividers 1, 2, 4: ADC_REQUEST_OK, CCR CKMODE = HCLK / 1, / 2, / 4, read back
 *   divider equals the set one.
 * - Divider 8, ADC_CLK_DIV_CNT and Adc_Get_ClockDivider( ADC_NULL_PTR ): ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_ClockDivider_SyncHclk_CkModeAndReadBack( void )
{
    const adc_ClkDiv_t divs[]   = { ADC_CLK_DIV_1, ADC_CLK_DIV_2, ADC_CLK_DIV_4 };
    const uint32_t     llDivs[] = { LL_ADC_CLOCK_SYNC_PCLK_DIV1, LL_ADC_CLOCK_SYNC_PCLK_DIV2, LL_ADC_CLOCK_SYNC_PCLK_DIV4 };
    adc_ClkDiv_t       clkDiv   = ADC_CLK_DIV_CNT;

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    for( uint32_t idx = 0u; ( sizeof( divs ) / sizeof( divs[ 0u ] ) ) > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( divs[ idx ] ) );
        TEST_ASSERT_EQUAL_HEX32( llDivs[ idx ], LL_ADC_GetCommonClock( UT_ADC_COMMON ) );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
        TEST_ASSERT_EQUAL( divs[ idx ], clkDiv );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_8 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ClockDivider( ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Set_ClockDivider() with asynchronous source sets PRESC and checks
 *          minimal ADC clock frequency.
 *
 * \details Selects HSI (64 MHz) clock source, then:
 * 1. sets divider 16 (4 MHz),
 * 2. sets divider 256 (250 kHz, below minimal ADC clock).
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, CCR = asynchronous clock / 16, read back divider 16.
 * 2. ADC_REQUEST_ERROR, CCR keeps asynchronous clock / 16.
 */
void Ut_Adc_Set_ClockDivider_AsyncSource_PrescalerAndFrequencyLimits( void )
{
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_HSI ) );

    /* HSI 64 MHz / 16 = 4 MHz */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( ADC_CLK_DIV_16 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV16, LL_ADC_GetCommonClock( UT_ADC_COMMON ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_16, clkDiv );

    /* HSI 64 MHz / 256 = 250 kHz is below minimal ADC clock - divider is not changed */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_256 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV16, LL_ADC_GetCommonClock( UT_ADC_COMMON ) );
}


/**
 * \brief   Adc_Set_ClockDivider() is rejected while any ADC is enabled.
 *
 * \details Presets ADEN of ADC1 and sets divider 2.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - Common CCR register is not written (stays 0).
 */
void Ut_Adc_Set_ClockDivider_PeripheralEnabled_ReturnsErrorWithoutWrite( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    UT_ADC_REG->CR = ADC_CR_ADEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_2 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_COMMON->CCR );
}

/* ======================== PERIPHERAL INITIALIZATION ======================= */

/**
 * \brief   Adc_PeriphInit() configures all registers of a polling VREF conversion.
 *
 * \details Initializes ADC1 by test configuration: one regular VREF channel
 *          (channel 17, 640.5 cycles), software trigger, single mode, 12-bit,
 *          polling without buffer. HW model handles calibration.
 *
 * \par Expected results
 * - ADC is powered up and enabled (ADVREGEN = ADEN = 1), no pending
 *   calibration / disable / stop request.
 * - Regular sequence length 1, rank 1 = channel 17, software trigger, single
 *   conversion mode, 12-bit resolution, overrun mode "data overwritten".
 * - VREFINT internal path enabled, channel 17 sampling time 640.5 cycles.
 * - Channel input reads back VREF, data configuration reads back polling mode.
 */
void Ut_Adc_PeriphInit_VrefPoll_RegistersConfigured( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_ChannelInput_t input        = ADC_CHANNEL_INPUT_CNT;
    adc_DataConfig_t   readConfig;

    Ut_Adc_PeriphInit( &periphConfig );

    /* Power-up and enable */
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADVREGEN, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADVREGEN | ADC_CR_DEEPPWD | UT_ADC_CR_HW_BITS ) );

    /* Regular sequence: rank 1 = VREF channel, software trigger, single conversion */
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_SEQ_SCAN_DISABLE, LL_ADC_REG_GetSequencerLength( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_VREF_CHANNEL, __LL_ADC_CHANNEL_TO_DECIMAL_NB( LL_ADC_REG_GetSequencerRanks( UT_ADC_REG, LL_ADC_REG_RANK_1 ) ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, LL_ADC_REG_IsTriggerSourceSWStart( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_CONV_SINGLE, LL_ADC_REG_GetContinuousMode( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_RESOLUTION_12B, LL_ADC_GetResolution( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_OVR_DATA_OVERWRITTEN, LL_ADC_REG_GetOverrun( UT_ADC_REG ) );

    /* Internal VREF path and sampling time */
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_PATH_INTERNAL_VREFINT, LL_ADC_GetCommonPathInternalCh( UT_ADC_COMMON ) & LL_ADC_PATH_INTERNAL_VREFINT );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_640CYCLES_5,
                             LL_ADC_GetChannelSamplingTime( UT_ADC_REG, __LL_ADC_DECIMAL_NB_TO_CHANNEL( UT_ADC_VREF_CHANNEL ) ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &input ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_VREF, input );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &readConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_POLL, readConfig.TransferMode );
}


/**
 * \brief   Adc_PeriphInit() rejects invalid general configuration.
 *
 * \details Calls Adc_PeriphInit() with:
 * - ADC_NULL_PTR configuration,
 * - invalid peripheral ADC_PERIPH_CNT,
 * - no regular channel (RegChannelsCnt = 0, no injected channel),
 * - more regular channels than sequencer length,
 * - invalid resolution,
 * - invalid regular trigger.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - ADC CR register is not written (stays 0).
 */
void Ut_Adc_PeriphInit_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( ADC_NULL_PTR ) );

    periphConfig.PeriphId = ADC_PERIPH_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannelsCnt = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannelsCnt = ADC_REG_SEQUENCE_CNT + 1u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.Resolution = ADC_RESOLUTION_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegTriggerId = ADC_REG_TRIGGER_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
}


/**
 * \brief   Adc_PeriphInit() rejects invalid channel configuration.
 *
 * \details Calls Adc_PeriphInit() with:
 * - VREF channel with 2.5 cycles sampling time (below required 4 us at 64 MHz),
 * - VREF input on channel 5 (VREF is connected to channel 17 only),
 * - pin input on channel 16 (channel without pin),
 * - the same channel twice with different sampling time.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - ADC CR register is not written, no GPIO pin is initialized.
 */
void Ut_Adc_PeriphInit_InvalidChannels_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    /* VREF needs at least 4 us sampling time (2.5 cycles at 64 MHz = 39 ns) */
    periphConfig.RegChannels[ 0u ].ChannelSampling = ADC_CHANNEL_SAMPLING_2_5_CYCLES;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* VREF is not connected to channel 5 */
    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ 0u ].ChannelId = ADC_CHANNEL_5;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Channel 16 has no pin */
    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ 0u ].ChannelId    = UT_ADC_TEMP_CHANNEL;
    periphConfig.RegChannels[ 0u ].ChannelInput = ADC_CHANNEL_INPUT_PIN_SINGLE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Same channel twice with different sampling time */
    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannelsCnt  = 2u;
    periphConfig.RegChannels[ 1u ] = periphConfig.RegChannels[ 0u ];
    periphConfig.RegChannels[ 1u ].ChannelSampling = ADC_CHANNEL_SAMPLING_247_5_CYCLES;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Same channel twice with the same configuration is allowed - checked by init in other test */
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_GpioInitCnt );
}


/**
 * \brief   Adc_PeriphInit() rejects invalid injected group and data configuration.
 *
 * \details Calls Adc_PeriphInit() with:
 * - automatic injected conversion without regular group,
 * - automatic injected conversion in single (discontinuous) mode,
 * - automatic injected conversion with regular discontinuous mode (Task AB#221),
 * - ISR transfer mode without data buffer and with zero buffer size,
 * - invalid transfer mode,
 * - DMA mode with invalid DMA channel and with buffer size UINT16_MAX.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - ADC CR and CFGR registers are not written (stay 0).
 */
void Ut_Adc_PeriphInit_InvalidInjectedOrData_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    /* Automatic injected conversion needs regular group */
    periphConfig.RegChannelsCnt = 0u;
    periphConfig.InjChannelsCnt = 1u;
    periphConfig.InjChannels[ 0u ] = periphConfig.RegChannels[ 0u ];
    periphConfig.InjTriggerId   = ADC_INJ_TRIGGER_AUTO;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Automatic injected conversion can not be discontinuous */
    periphConfig.RegChannelsCnt = 1u;
    periphConfig.InjTriggerMode = ADC_INJ_TRIGGER_MODE_SINGLE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Automatic injected conversion can not be combined with regular discontinuous mode (DISCEN) */
    periphConfig.InjTriggerMode = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_DISCONT_1RANK;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR );

    /* ISR mode needs data buffer */
    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 0u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_BUF_SIZE );
    periphConfig.DataConfig.BufferSize = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_CNT, UT_ADC_BUF_SIZE );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* DMA configuration */
    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_BUF_SIZE );
    periphConfig.DataConfig.DmaChannelId = ADC_DMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_BUF_SIZE );
    periphConfig.DataConfig.BufferSize = UINT16_MAX;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
}


/**
 * \brief   Adc_PeriphInit() is rejected for already enabled ADC.
 *
 * \details Presets ADEN and initializes ADC1 by valid configuration.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - CR register keeps only ADEN.
 */
void Ut_Adc_PeriphInit_PeripheralEnabled_ReturnsErrorWithoutChange( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    UT_ADC_REG->CR = ADC_CR_ADEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR );
}


/**
 * \brief   Adc_PeriphInit() configures GPIO pins of external channels and
 *          differential input.
 *
 * \details Initializes ADC1 with regular sequence: channel 3 differential and
 *          channel 0 single-ended (12.5 cycles). GPIO initialization is captured by stub.
 *
 * \par Expected results
 * - Gpio_Init() is called 3 times (PA6, PA7 for channel 3, PA0 for channel 0),
 *   the last configuration is PA0, analog mode, no pull.
 * - Channel 3 is differential, channel 0 single-ended, OR register OP0 is set.
 * - Regular sequence length 2, rank 1 = channel 3, rank 2 = channel 0.
 */
void Ut_Adc_PeriphInit_PinChannels_GpioAnalogAndDifferential( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.RegChannelsCnt = 2u;
    periphConfig.RegChannels[ 0u ].ChannelId       = ADC_CHANNEL_3;
    periphConfig.RegChannels[ 0u ].ChannelInput    = ADC_CHANNEL_INPUT_PIN_DIFF;
    periphConfig.RegChannels[ 0u ].ChannelSampling = ADC_CHANNEL_SAMPLING_12_5_CYCLES;
    periphConfig.RegChannels[ 1u ].ChannelId       = ADC_CHANNEL_0;
    periphConfig.RegChannels[ 1u ].ChannelInput    = ADC_CHANNEL_INPUT_PIN_SINGLE;
    periphConfig.RegChannels[ 1u ].ChannelSampling = ADC_CHANNEL_SAMPLING_12_5_CYCLES;

    Ut_Adc_PeriphInit( &periphConfig );

    /* Channel 3 differential: PA6 (+) and PA7 (-), channel 0: PA0 */
    TEST_ASSERT_EQUAL_UINT32( 3u, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PORT_A,          utAdc_GpioConfig.PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_0,        utAdc_GpioConfig.PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ANALOG, utAdc_GpioConfig.PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE,   utAdc_GpioConfig.PinPull );

    TEST_ASSERT_NOT_EQUAL( 0u, LL_ADC_GetChannelSingleDiff( UT_ADC_REG, LL_ADC_CHANNEL_3 ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, LL_ADC_GetChannelSingleDiff( UT_ADC_REG, LL_ADC_CHANNEL_0 ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_OR_OP0, UT_ADC_REG->OR & ADC_OR_OP0 );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS, LL_ADC_REG_GetSequencerLength( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_UINT32( 3u, __LL_ADC_CHANNEL_TO_DECIMAL_NB( LL_ADC_REG_GetSequencerRanks( UT_ADC_REG, LL_ADC_REG_RANK_1 ) ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, __LL_ADC_CHANNEL_TO_DECIMAL_NB( LL_ADC_REG_GetSequencerRanks( UT_ADC_REG, LL_ADC_REG_RANK_2 ) ) );
}


/**
 * \brief   Adc_PeriphInit() configures external regular trigger.
 *
 * \details Initializes ADC1 with TIM1 TRGO trigger, falling edge, continuous mode
 *          and 10-bit resolution.
 *
 * \par Expected results
 * - CFGR: trigger source TIM1 TRGO, falling edge, continuous mode, 10-bit resolution.
 * - Adc_Get_TriggerSrc() / Adc_Get_TriggerEdge() / Adc_Get_TriggerMode() read back
 *   the configured values.
 */
void Ut_Adc_PeriphInit_ExternalTriggerContinuous_TriggerConfigured( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_RegTriggerId_t   triggerSrc   = ADC_REG_TRIGGER_CNT;
    adc_TriggerEdge_t    triggerEdge  = ADC_TRIGGER_EDGE_CNT;
    adc_RegTriggerMode_t triggerMode  = ADC_REG_TRIGGER_MODE_CNT;

    periphConfig.RegTriggerId   = ADC_REG_TRIGGER_EXT_TIM1_TRGO;
    periphConfig.RegTriggerEdge = ADC_TRIGGER_EDGE_FALLING;
    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_CONTINUOUS;
    periphConfig.Resolution     = ADC_RESOLUTION_10BIT;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_TRIG_EXT_TIM1_TRGO, LL_ADC_REG_GetTriggerSource( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_TRIG_EXT_FALLING, LL_ADC_REG_GetTriggerEdge( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_CONV_CONTINUOUS, LL_ADC_REG_GetContinuousMode( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_RESOLUTION_10B, LL_ADC_GetResolution( UT_ADC_REG ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_EXT_TIM1_TRGO, triggerSrc );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerEdge( UT_ADC_PERIPH, &triggerEdge ) );
    TEST_ASSERT_EQUAL( ADC_TRIGGER_EDGE_FALLING, triggerEdge );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS, triggerMode );
}


/**
 * \brief   Adc_PeriphInit() configures the regular discontinuous mode.
 *
 * \details Initializes ADC1 with a regular sequence of 3 ranks (VREF, temperature sensor, VREF)
 *          converted 2 ranks per trigger (ADC_REG_TRIGGER_MODE_DISCONT_2RANKS) and with a
 *          software triggered injected VREF channel.
 * \note    Task AB#221: the regular discontinuous mode was not available.
 *
 * \par Expected results
 * - Regular sequence length 3, CFGR: DISCEN = 1, DISCNUM = 1 (2 ranks), CONT = 0, JAUTO = 0.
 * - Adc_Get_TriggerMode() reads ADC_REG_TRIGGER_MODE_DISCONT_2RANKS back.
 */
void Ut_Adc_PeriphInit_RegularDiscontinuous_DiscontinuousModeConfigured( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_RegTriggerMode_t triggerMode  = ADC_REG_TRIGGER_MODE_CNT;

    periphConfig.RegTriggerMode    = ADC_REG_TRIGGER_MODE_DISCONT_2RANKS;
    periphConfig.RegChannelsCnt    = 3u;
    periphConfig.RegChannels[ 1u ].ChannelId       = UT_ADC_TEMP_CHANNEL;
    periphConfig.RegChannels[ 1u ].ChannelInput    = ADC_CHANNEL_INPUT_TEMP;
    periphConfig.RegChannels[ 1u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;
    periphConfig.RegChannels[ 2u ] = periphConfig.RegChannels[ 0u ];
    periphConfig.InjChannelsCnt    = 1u;
    periphConfig.InjChannels[ 0u ] = periphConfig.RegChannels[ 0u ];

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_SEQ_SCAN_ENABLE_3RANKS, LL_ADC_REG_GetSequencerLength( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_DISCONT( 2u ), UT_ADC_REG->CFGR & ( UT_ADC_CFGR_MODE_BITS | UT_ADC_CFGR_JAUTO ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_DISCONT_2RANKS, triggerMode );
}


/**
 * \brief   Adc_PeriphInit() configures injected sequence.
 *
 * \details Initializes ADC1 with injected group only: VREF (channel 17) and
 *          temperature sensor (channel 16), software trigger, continuous mode.
 *
 * \par Expected results
 * - Injected sequence length 2, rank 1 = channel 17, rank 2 = channel 16.
 * - Injected group triggered independently (JAUTO = 0).
 * - VREFINT and temperature sensor internal paths are enabled.
 */
void Ut_Adc_PeriphInit_InjectedSequence_QueueConfigured( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.RegChannelsCnt = 0u;
    periphConfig.InjChannelsCnt = 2u;
    periphConfig.InjTriggerId   = ADC_INJ_TRIGGER_SOFTWARE;
    periphConfig.InjTriggerMode = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
    periphConfig.InjChannels[ 0u ].ChannelId       = UT_ADC_VREF_CHANNEL;
    periphConfig.InjChannels[ 0u ].ChannelInput    = ADC_CHANNEL_INPUT_VREF;
    periphConfig.InjChannels[ 0u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;
    periphConfig.InjChannels[ 1u ].ChannelId       = UT_ADC_TEMP_CHANNEL;
    periphConfig.InjChannels[ 1u ].ChannelInput    = ADC_CHANNEL_INPUT_TEMP;
    periphConfig.InjChannels[ 1u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_INJ_SEQ_SCAN_ENABLE_2RANKS, LL_ADC_INJ_GetSequencerLength( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_VREF_CHANNEL, __LL_ADC_CHANNEL_TO_DECIMAL_NB( LL_ADC_INJ_GetSequencerRanks( UT_ADC_REG, LL_ADC_INJ_RANK_1 ) ) );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_TEMP_CHANNEL, __LL_ADC_CHANNEL_TO_DECIMAL_NB( LL_ADC_INJ_GetSequencerRanks( UT_ADC_REG, LL_ADC_INJ_RANK_2 ) ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_INJ_TRIG_INDEPENDENT, LL_ADC_INJ_GetTrigAuto( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_PATH_INTERNAL_VREFINT | LL_ADC_PATH_INTERNAL_TEMPSENSOR,
                             LL_ADC_GetCommonPathInternalCh( UT_ADC_COMMON ) & ( LL_ADC_PATH_INTERNAL_VREFINT | LL_ADC_PATH_INTERNAL_TEMPSENSOR ) );
}


/**
 * \brief   Adc_PeriphInit() configures automatic injected conversion.
 *
 * \details Initializes ADC1 with one regular and one injected VREF channel,
 *          injected trigger ADC_INJ_TRIGGER_AUTO, then starts injected group.
 *
 * \par Expected results
 * - Injected group is triggered from regular group (JAUTO = 1).
 * - Adc_Set_InjStart() returns ADC_REQUEST_ERROR (group is started by regular
 *   group only).
 */
void Ut_Adc_PeriphInit_AutoInjected_TrigAutoEnabled( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.InjChannelsCnt    = 1u;
    periphConfig.InjTriggerId      = ADC_INJ_TRIGGER_AUTO;
    periphConfig.InjTriggerMode    = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
    periphConfig.InjChannels[ 0u ] = periphConfig.RegChannels[ 0u ];

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_INJ_TRIG_FROM_GRP_REGULAR, LL_ADC_INJ_GetTrigAuto( UT_ADC_REG ) );

    /* Injected group started by regular group only */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStart( UT_ADC_PERIPH ) );
}


/**
 * \brief   Adc_PeriphInit() clears the auto-injected mode of the previous configuration.
 *
 * \details Initializes ADC1 with one regular and one injected VREF channel in auto-injected
 *          mode (ADC_INJ_TRIGGER_AUTO), deinitializes it and initializes it again with the
 *          regular group only (no injected channel).
 * \note    Bug AB#1813: JAUTO was written only together with the injected group - the
 *          auto-injected mode of the previous configuration was kept (Adc_Deinit() does not
 *          reset ADC_CFGR).
 *
 * \par Expected results
 * - JAUTO = 1 after the 1st initialization.
 * - Adc_Deinit() and the 2nd initialization return ADC_REQUEST_OK, JAUTO = 0 afterwards.
 */
void Ut_Adc_PeriphInit_PreviousAutoInjected_TrigAutoCleared( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.InjChannelsCnt    = 1u;
    periphConfig.InjTriggerId      = ADC_INJ_TRIGGER_AUTO;
    periphConfig.InjTriggerMode    = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
    periphConfig.InjChannels[ 0u ] = periphConfig.RegChannels[ 0u ];

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_INJ_TRIG_FROM_GRP_REGULAR, LL_ADC_INJ_GetTrigAuto( UT_ADC_REG ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    /* Regular group only */
    periphConfig.InjChannelsCnt = 0u;
    periphConfig.InjTriggerId   = ADC_INJ_TRIGGER_SOFTWARE;

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_INJ_TRIG_INDEPENDENT, LL_ADC_INJ_GetTrigAuto( UT_ADC_REG ) );
}


/**
 * \brief   Adc_PeriphInit() in ISR transfer mode configures NVIC and interrupts.
 *
 * \details Initializes ADC1 in ISR mode with data buffer and injected complete
 *          callback. NVIC priority and activation are expected, handler is
 *          captured by stub.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, NVIC priority UT_ADC_PRIO is set and IRQ activated.
 * - ISR is registered in NVIC.
 * - Overrun mode is "data overwritten", IER contains only JEOS (regular
 *   interrupts are enabled by conversion start).
 */
void Ut_Adc_PeriphInit_IsrMode_InterruptConfigured( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_BUF_SIZE );

    periphConfig.DataConfig.InjCompleteCallback = Ut_Adc_InjCallback;

    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();
    Nvic_Set_PeriphIrq_Prio_StopIgnore();
    Nvic_Set_PeriphIrq_Active_StopIgnore();
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( UT_ADC_NVIC, UT_ADC_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( UT_ADC_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_NOT_NULL( utAdc_Isr );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_OVR_DATA_OVERWRITTEN, LL_ADC_REG_GetOverrun( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_IT_JEOS, UT_ADC_REG->IER );
}

/* =========================== DEINITIALIZATION ============================= */

/**
 * \brief   Adc_Deinit() disables ADC and releases the module context.
 *
 * \details Initializes ADC1 in ISR mode, deinitializes it (NVIC IRQ deactivation
 *          expected), then deinitializes invalid peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, NVIC IRQ deactivated, ADEN = ADVREGEN = 0.
 * - Channel input is reset to default pin single-ended input.
 * - Adc_Get_DataConfig() returns ADC_REQUEST_ERROR (no data handling).
 * - Adc_Deinit( ADC_PERIPH_CNT ) returns ADC_REQUEST_ERROR.
 */
void Ut_Adc_Deinit_InitializedPeripheral_DisabledAndInputsReset( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_BUF_SIZE );
    adc_ChannelInput_t input        = ADC_CHANNEL_INPUT_CNT;
    adc_DataConfig_t   readConfig;

    Ut_Adc_PeriphInit( &periphConfig );
    Ut_Adc_Reset_Mocks();

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( UT_ADC_NVIC, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADVREGEN ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &input ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_PIN_SINGLE, input );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, &readConfig ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Deinit( ADC_PERIPH_CNT ) );
}

/* =========================== PERIPHERAL STATE ============================= */

/**
 * \brief   Adc_Set_PeriphActive() calibrates and enables the ADC.
 *
 * \details Presets enabled voltage regulator, HW model ends calibration and the
 *          module enables ADC, then the function is called again.
 *
 * \par Expected results
 * - First call: ADC_REQUEST_OK, ADEN = 1, calibration finished (ADCAL = 0),
 *   ADRDY is set.
 * - Second call (already enabled): ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_PeriphActive_RegulatorOn_CalibratedAndEnabled( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );
    Ut_Adc_Set_ModelActive();

    UT_ADC_REG->CR = ADC_CR_ADVREGEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADCAL ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_ISR_ADRDY, UT_ADC_REG->ISR & ADC_ISR_ADRDY );

    /* Already enabled */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );
}


/**
 * \brief   Adc_Set_PeriphActive() is rejected without voltage regulator.
 *
 * \details Calls Adc_Set_PeriphActive() with disabled voltage regulator and for
 *          invalid peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in both cases.
 * - CR register is not written (stays 0).
 */
void Ut_Adc_Set_PeriphActive_NotReady_ReturnsErrorWithoutEnable( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    /* Voltage regulator not enabled */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( ADC_PERIPH_CNT ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
}


/**
 * \brief   Adc_Set_PeriphActive() reports calibration timeout.
 *
 * \details Presets enabled voltage regulator without HW model - ADCAL is never
 *          cleared by HW.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned (timeout).
 * - ADC is not enabled (ADEN = 0).
 */
void Ut_Adc_Set_PeriphActive_CalibrationTimeout_ReturnsErrorWithoutEnable( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    /* Without HW model the calibration never ends */
    UT_ADC_REG->CR = ADC_CR_ADVREGEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADEN );
}


/**
 * \brief   Adc_Set_PeriphInactive() disables enabled ADC.
 *
 * \details Presets enabled and ready ADC, HW model clears ADEN on disable request.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADEN = ADDIS = 0.
 */
void Ut_Adc_Set_PeriphInactive_EnabledPeripheral_Disabled( void )
{
    Ut_Adc_Set_ModelActive();
    Ut_Adc_Set_Enabled();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADDIS ) );
}


/**
 * \brief   Adc_Set_PeriphInactive() is rejected during conversion.
 *
 * \details Presets enabled ADC with ongoing regular conversion (ADSTART = 1).
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - ADC stays enabled (ADEN = 1, ADDIS = 0).
 */
void Ut_Adc_Set_PeriphInactive_ConversionOngoing_ReturnsErrorStaysEnabled( void )
{
    Ut_Adc_Set_Enabled();
    UT_ADC_REG->CR |= ADC_CR_ADSTART;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR & ( ADC_CR_ADEN | ADC_CR_ADDIS ) );
}

/* ======================== RESOLUTION / SAMPLING =========================== */

/**
 * \brief   Adc_Set_Resolution() / Adc_Get_Resolution() handle all resolutions.
 *
 * \details Sets every resolution (12, 10, 8, 6 bit), then invalid resolution,
 *          ADC_NULL_PTR read pointer and change of resolution during conversion.
 *
 * \par Expected results
 * - Every valid resolution: ADC_REQUEST_OK, CFGR RES matches, read back equals.
 * - Invalid value and ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 * - During conversion (ADSTART = 1): ADC_REQUEST_ERROR, resolution stays 6-bit.
 */
void Ut_Adc_Set_Resolution_AllOptions_RegisterAndReadBack( void )
{
    const uint32_t   llRes[] = { LL_ADC_RESOLUTION_12B, LL_ADC_RESOLUTION_10B, LL_ADC_RESOLUTION_8B, LL_ADC_RESOLUTION_6B };
    adc_Resolution_t res     = ADC_RESOLUTION_CNT;

    for( adc_Resolution_t idx = ADC_RESOLUTION_12BIT; ADC_RESOLUTION_CNT > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_Resolution( UT_ADC_PERIPH, idx ) );
        TEST_ASSERT_EQUAL_HEX32( llRes[ idx ], LL_ADC_GetResolution( UT_ADC_REG ) );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Resolution( UT_ADC_PERIPH, &res ) );
        TEST_ASSERT_EQUAL( idx, res );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_Resolution( UT_ADC_PERIPH, ADC_RESOLUTION_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Resolution( UT_ADC_PERIPH, ADC_NULL_PTR ) );

    /* Conversion ongoing */
    UT_ADC_REG->CR = ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_Resolution( UT_ADC_PERIPH, ADC_RESOLUTION_12BIT ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_RESOLUTION_6B, LL_ADC_GetResolution( UT_ADC_REG ) );
}


/**
 * \brief   Adc_Set_SamplingTime() / Adc_Get_SamplingTime() handle all sampling times.
 *
 * \details Sets every sampling time of external channel 12, then invalid channel,
 *          invalid sampling time and ADC_NULL_PTR read pointer.
 *
 * \par Expected results
 * - Every valid sampling time: ADC_REQUEST_OK and read back value equals.
 * - Invalid channel, invalid sampling time, ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_SamplingTime_AllOptions_RegisterAndReadBack( void )
{
    adc_ChannelSampling_t sampling = ADC_CHANNEL_SAMPLING_CNT;

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    for( adc_ChannelSampling_t idx = ADC_CHANNEL_SAMPLING_2_5_CYCLES; ADC_CHANNEL_SAMPLING_CNT > idx; idx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_12, idx ) );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_12, &sampling ) );
        TEST_ASSERT_EQUAL( idx, sampling );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_CNT, ADC_CHANNEL_SAMPLING_2_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_12, ADC_CHANNEL_SAMPLING_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_12, ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Set_SamplingTime() rejects too short sampling of internal channel.
 *
 * \details Initializes VREF channel, disables ADC and sets 47.5 cycles sampling
 *          time of VREF channel (shorter than required minimum).
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - Sampling time of the channel stays 640.5 cycles.
 */
void Ut_Adc_Set_SamplingTime_InternalChannelTooShort_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    Ut_Adc_PeriphInit( &periphConfig );
    UT_ADC_REG->CR &= ~ADC_CR_ADEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_SAMPLING_47_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_640CYCLES_5,
                             LL_ADC_GetChannelSamplingTime( UT_ADC_REG, __LL_ADC_DECIMAL_NB_TO_CHANNEL( UT_ADC_VREF_CHANNEL ) ) );
}


/**
 * \brief   Adc_Set_ChannelInput() connects the output of OPAMP1 to its ADC channel.
 *
 * \details Selects the OPAMP1 input on its channel (ADC3 channel 10, on STM32H503 ADC1 channel 7), reads it back, then
 *          tries another channel of the same peripheral and ADC1 (no OPAMP1 output on ADC1 of the H5E / H5F lines).
 *
 * \par Expected results
 * - The right channel: ADC_REQUEST_OK, the input reads back OPAMP1, the channel is single-ended, no internal path of
 *   the common block is enabled and no GPIO is configured (Gpio mock without expectation).
 * - Another channel of the same peripheral: ADC_REQUEST_ERROR.
 * - Ignored on MCUs without the amplifier (the test function exists always, the runner collects test functions
 *   without preprocessor).
 */
void Ut_Adc_Set_ChannelInput_Opamp1_ConnectedWithoutPath( void )
{
#if !defined(OPAMP1)
    TEST_IGNORE_MESSAGE( "MCU without OPAMP1" );
#else
#if defined(STM32H503xx)
    const adc_PeriphId_t  periphId  = ADC_PERIPH_1;
    const adc_ChannelId_t channelId = ADC_CHANNEL_7;
    ADC_TypeDef * const   periphReg = ADC1;
#else
    const adc_PeriphId_t  periphId  = ADC_PERIPH_3;
    const adc_ChannelId_t channelId = ADC_CHANNEL_10;
    ADC_TypeDef * const   periphReg = ADC3;
#endif /* STM32H503xx */
    ADC_Common_TypeDef * const commonReg = __LL_ADC_COMMON_INSTANCE( periphReg );
    adc_ChannelInput_t         input     = ADC_CHANNEL_INPUT_CNT;
    const uint32_t             llChannel = __LL_ADC_DECIMAL_NB_TO_CHANNEL( channelId );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ChannelInput( periphId, channelId, ADC_CHANNEL_INPUT_OPAMP1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( periphId, channelId, &input ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_OPAMP1, input );
    TEST_ASSERT_EQUAL_HEX32( 0u, LL_ADC_GetChannelSingleDiff( periphReg, llChannel ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, LL_ADC_GetCommonPathInternalCh( commonReg ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ChannelInput( periphId, ADC_CHANNEL_5, ADC_CHANNEL_INPUT_OPAMP1 ) );
#if !defined(STM32H503xx)
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ChannelInput( ADC_PERIPH_1, channelId, ADC_CHANNEL_INPUT_OPAMP1 ) );
#endif /* STM32H503xx */
#endif /* OPAMP1 */
}


/**
 * \brief   Adc_ChannelInit() is rejected for enabled ADC and ADC_NULL_PTR configuration.
 *
 * \details Presets ADEN and initializes pin channel 3, then calls the function
 *          with ADC_NULL_PTR configuration.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in both cases.
 * - GPIO is not initialized (no Gpio_Init call expected).
 */
void Ut_Adc_ChannelInit_PeripheralEnabled_ReturnsErrorWithoutGpio( void )
{
    adc_ChannelConfig_t channelConfig = { .ChannelId = ADC_CHANNEL_3, .ChannelInput = ADC_CHANNEL_INPUT_PIN_SINGLE, .ChannelSampling = ADC_CHANNEL_SAMPLING_12_5_CYCLES };

    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );

    UT_ADC_REG->CR = ADC_CR_ADEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, &channelConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, ADC_NULL_PTR ) );
}

/* =============================== TRIGGER ================================== */

/**
 * \brief   Adc_Set_TriggerSrc() handles external and software trigger and its edge.
 *
 * \details
 * 1. Sets external trigger TIM2 TRGO.
 * 2. Sets both edges, then changes source to TIM6 TRGO.
 * 3. Sets software trigger, then tries to set falling edge.
 *
 * \par Expected results
 * 1. Trigger source TIM2 TRGO with default rising edge.
 * 2. Edge "rising and falling" is kept, source reads back TIM6 TRGO.
 * 3. Software start is selected and reads back, Adc_Set_TriggerEdge() returns
 *    ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_TriggerSrc_ExternalAndSoftware_EdgeHandled( void )
{
    adc_RegTriggerId_t triggerSrc = ADC_REG_TRIGGER_CNT;

    /* External trigger - default rising edge */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM2_TRGO ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_TRIG_EXT_TIM2_TRGO, LL_ADC_REG_GetTriggerSource( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_TRIG_EXT_RISING, LL_ADC_REG_GetTriggerEdge( UT_ADC_REG ) );

    /* Edge is kept when the external source changes */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_BOTH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM6_TRGO ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_TRIG_EXT_RISINGFALLING, LL_ADC_REG_GetTriggerEdge( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_EXT_TIM6_TRGO, triggerSrc );

    /* Software trigger - external trigger disabled, edge can not be set */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_SOFTWARE ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, LL_ADC_REG_IsTriggerSourceSWStart( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_SOFTWARE, triggerSrc );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_FALLING ) );
}


/**
 * \brief   Trigger setters reject invalid values and change during conversion.
 *
 * \details
 * 1. Sets invalid trigger source, mode and edge, reads source to ADC_NULL_PTR pointer.
 * 2. Presets ongoing conversion (ADSTART) and sets valid source and mode.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - CFGR register is not written (stays 0).
 */
void Ut_Adc_Set_Trigger_InvalidOrConversionOngoing_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerSrc( UT_ADC_PERIPH, ADC_NULL_PTR ) );

    UT_ADC_REG->CR = ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM1_TRGO ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR );
}


/**
 * \brief   Adc_Set_TriggerMode() switches single and continuous conversion.
 *
 * \details Sets continuous mode, then single mode.
 *
 * \par Expected results
 * - CFGR CONT matches the set mode and Adc_Get_TriggerMode() reads it back.
 */
void Ut_Adc_Set_TriggerMode_SingleContinuous_RegisterAndReadBack( void )
{
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_CONV_CONTINUOUS, LL_ADC_REG_GetContinuousMode( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS, triggerMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_CONV_SINGLE, LL_ADC_REG_GetContinuousMode( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_SINGLE, triggerMode );
}


/**
 * \brief   Adc_Set_TriggerMode() selects the regular discontinuous modes.
 *
 * \details Sets every discontinuous mode (1 - 8 ranks per trigger), then continuous mode and
 *          discontinuous mode with 3 ranks, then single mode. CFGR is compared with the bit
 *          positions of RM0481 Rev 5 28.6.4 (CONT bit 13, DISCEN bit 16, DISCNUM[2:0] bits 19:17).
 * \note    Task AB#221: the regular discontinuous mode was not available.
 *
 * \par Expected results
 * - The enumeration has 8 discontinuous modes after the continuous mode.
 * - Discontinuous mode with n ranks: DISCEN = 1, DISCNUM = n - 1, CONT = 0, Adc_Get_TriggerMode()
 *   reads the mode back.
 * - Continuous mode: CONT = 1, DISCEN = 0, DISCNUM = 0.
 * - Discontinuous mode with 3 ranks after continuous mode: CONT = 0, DISCEN = 1, DISCNUM = 2.
 * - Single mode: CONT = DISCEN = DISCNUM = 0.
 */
void Ut_Adc_Set_TriggerMode_Discontinuous_RegisterAndReadBack( void )
{
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;

    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CNT, ADC_REG_TRIGGER_MODE_DISCONT_1RANK + UT_ADC_DISCONT_MODE_CNT );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS + 1u, ADC_REG_TRIGGER_MODE_DISCONT_1RANK );

    for( uint32_t modeIdx = 0u; UT_ADC_DISCONT_MODE_CNT > modeIdx; modeIdx++ )
    {
        const adc_RegTriggerMode_t mode    = (adc_RegTriggerMode_t)( ADC_REG_TRIGGER_MODE_DISCONT_1RANK + modeIdx );
        const uint32_t             rankCnt = modeIdx + 1u;

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, mode ) );
        TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_DISCONT( rankCnt ), UT_ADC_REG->CFGR & UT_ADC_CFGR_MODE_BITS );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
        TEST_ASSERT_EQUAL( mode, triggerMode );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_CONT, UT_ADC_REG->CFGR & UT_ADC_CFGR_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS, triggerMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_DISCONT_3RANKS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_DISCONT( 3u ), UT_ADC_REG->CFGR & UT_ADC_CFGR_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_DISCONT_3RANKS, triggerMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR & UT_ADC_CFGR_MODE_BITS );
}


/**
 * \brief   Regular discontinuous mode is rejected together with the auto-injected mode.
 *
 * \details Presets auto-injected mode and continuous mode in CFGR (JAUTO = CONT = 1) and selects:
 * - discontinuous mode with 2 ranks,
 * - single mode.
 * Then presets CONT = DISCEN = 1 (state forbidden by RM0481, never written by the module)
 * and reads the conversion mode.
 * \note    Task AB#221: RM0481 Rev 5 28.6.4 - DISCEN must be kept cleared when JAUTO is set.
 *
 * \par Expected results
 * - Discontinuous mode: ADC_REQUEST_ERROR, CFGR unchanged.
 * - Single mode: ADC_REQUEST_OK, CONT = 0, JAUTO kept.
 * - CONT = DISCEN = 1: Adc_Get_TriggerMode() returns ADC_REQUEST_ERROR, output is not written.
 */
void Ut_Adc_Set_TriggerMode_DiscontinuousAutoInjected_ReturnsErrorWithoutChange( void )
{
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;

    UT_ADC_REG->CFGR = UT_ADC_CFGR_JAUTO | UT_ADC_CFGR_CONT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_DISCONT_2RANKS ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_JAUTO | UT_ADC_CFGR_CONT, UT_ADC_REG->CFGR );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_JAUTO, UT_ADC_REG->CFGR );

    UT_ADC_REG->CFGR = UT_ADC_CFGR_CONT | UT_ADC_CFGR_DISCEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CNT, triggerMode );
}

/* ========================= CONVERSION START / STOP ======================== */

/**
 * \brief   Adc_Set_RegStart() is rejected for not ready ADC.
 *
 * \details Starts regular conversion of disabled ADC, of invalid peripheral and
 *          of enabled ADC without ADRDY.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - Conversion is not started (ADSTART = 0).
 */
void Ut_Adc_Set_RegStart_NotReady_ReturnsErrorWithoutStart( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( ADC_PERIPH_CNT ) );

    /* Enabled but not ready */
    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   Regular conversion without data buffer - start, user read, stop.
 *
 * \details Initializes polling mode without buffer, starts conversion twice,
 *          presets DR = 0x5A5, reads data and stops the conversion (HW model
 *          handles stop request).
 *
 * \par Expected results
 * - First start: ADC_REQUEST_OK, ADSTART = 1. Second start: ADC_REQUEST_ERROR.
 * - Adc_Get_RegData() returns 0x5A5.
 * - Adc_Set_RegStop(): ADC_REQUEST_OK, ADSTART = ADSTP = 0.
 */
void Ut_Adc_Set_RegStart_ManualPolling_StartedAndDataRead( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_Data_t         data         = 0u;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );

    /* Second start while converting */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    /* Without data buffer the result is read by the user */
    UT_ADC_REG->DR = 0x5A5u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );
    TEST_ASSERT_EQUAL_HEX16( 0x5A5u, data );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ( ADC_CR_ADSTART | ADC_CR_ADSTP ) );
}


/**
 * \brief   Injected conversion start, data read and stop.
 *
 * \details Presets enabled and ready ADC, starts injected group twice, presets
 *          JDR2 = 0x321, reads injected data of ranks 2 and invalid rank, then
 *          stops the group (HW model handles stop request).
 *
 * \par Expected results
 * - First start: ADC_REQUEST_OK, JADSTART = 1. Second start: ADC_REQUEST_ERROR.
 * - Rank 2 data is 0x321, invalid rank returns ADC_REQUEST_ERROR.
 * - Adc_Set_InjStop(): ADC_REQUEST_OK, JADSTART = JADSTP = 0.
 */
void Ut_Adc_Set_InjStart_ReadyPeripheral_StartedAndStopped( void )
{
    adc_Data_t data = 0u;

    Ut_Adc_Set_ModelActive();
    Ut_Adc_Set_Enabled();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_InjStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_JADSTART, UT_ADC_REG->CR & ADC_CR_JADSTART );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStart( UT_ADC_PERIPH ) );

    UT_ADC_REG->JDR2 = 0x321u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_InjData( UT_ADC_PERIPH, ADC_INJ_SEQUENCE_2, &data ) );
    TEST_ASSERT_EQUAL_HEX16( 0x321u, data );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_InjData( UT_ADC_PERIPH, ADC_INJ_SEQUENCE_CNT, &data ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_InjStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ( ADC_CR_JADSTART | ADC_CR_JADSTP ) );
}

/* ---------------------------- Polling mode -------------------------------- */

/**
 * \brief   Adc_Task() in polling mode fills one-shot buffer and stops conversion.
 *
 * \details Initializes polling mode with 4 samples one-shot buffer and starts
 *          conversion. For every sample DR = 0x100 + index and EOC flag are
 *          preset and Adc_Task() is called. After the transfer one more EOC
 *          is processed.
 *
 * \par Expected results
 * - Adc_Get_RegData() is rejected while the transfer is running.
 * - Half transfer callback after 2nd sample, complete callback after 4th sample.
 * - Buffer contains 0x100 - 0x103, 5th item is untouched.
 * - Conversion is stopped (ADSTART = 0), next EOC is not stored, user data read
 *   is allowed again.
 */
void Ut_Adc_Task_PollOneShot_BufferFilledCallbacksAndStop( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 4u );
    adc_Data_t         data         = 0u;

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    /* Result belongs to the running transfer */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );

    for( uint32_t idx = 0u; 4u > idx; idx++ )
    {
        UT_ADC_REG->DR  = 0x100u + idx;
        UT_ADC_REG->ISR = ADC_ISR_EOC;
        Adc_Task();

        if( 1u == idx )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
            TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_CompleteCnt );
        }
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX16( 0x100u, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( 0x103u, utAdc_Buffer[ 3u ] );
    TEST_ASSERT_EQUAL_HEX16( 0x000u, utAdc_Buffer[ 4u ] );

    /* One shot buffer - conversion stopped */
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    UT_ADC_REG->ISR = ADC_ISR_EOC;
    Adc_Task();
    TEST_ASSERT_EQUAL_HEX16( 0x000u, utAdc_Buffer[ 4u ] );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );
}


/**
 * \brief   Adc_Task() in polling mode with circular buffer wraps to buffer start.
 *
 * \details Initializes circular buffer of 2 samples, starts conversion and
 *          processes 3 samples (DR = 0x200 + index, EOC flag).
 *
 * \par Expected results
 * - Complete callback 1x, half transfer callback 2x.
 * - Buffer = { 0x202, 0x201 } (3rd sample overwrote the 1st one).
 * - Conversion keeps running (ADSTART = 1).
 */
void Ut_Adc_Task_PollCircular_WrapsToBufferStart( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 2u );

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    for( uint32_t idx = 0u; 3u > idx; idx++ )
    {
        UT_ADC_REG->DR  = 0x200u + idx;
        UT_ADC_REG->ISR = ADC_ISR_EOC;
        Adc_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 2u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_HEX16( 0x202u, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( 0x201u, utAdc_Buffer[ 1u ] );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   Adc_Task() in polling mode reports overrun and injected sequence end.
 *
 * \details Initializes polling mode with injected complete callback, starts
 *          conversion and processes OVR flag, then JEOS flag.
 *
 * \par Expected results
 * - OVR: error callback with ADC_ERROR_OVERRUN, OVR flag cleared (written 1).
 * - JEOS: injected complete callback, JEOS and JEOC flags cleared.
 * - Data buffer is not written.
 */
void Ut_Adc_Task_PollOverrunAndInjected_Callbacks( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 4u );

    periphConfig.DataConfig.InjCompleteCallback = Ut_Adc_InjCallback;

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    UT_ADC_REG->ISR = ADC_ISR_OVR;
    Adc_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );
    TEST_ASSERT_EQUAL_HEX32( ADC_ISR_OVR, UT_ADC_REG->ISR );

    UT_ADC_REG->ISR = ADC_ISR_JEOS;
    Adc_Task();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_InjCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_ISR_JEOS | ADC_ISR_JEOC, UT_ADC_REG->ISR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_Buffer[ 0u ] );
}

/* ---------------------------- Interrupt mode ------------------------------ */

/**
 * \brief   ISR transfer mode - interrupts enabled by start, data stored by ISR.
 *
 * \details Initializes ISR mode with buffer of 2 samples, starts conversion and
 *          calls captured ISR twice with EOC flag (DR = 0xABC, 0xDEF).
 *
 * \par Expected results
 * - IER is 0 after initialization, EOC and OVR interrupts enabled by start.
 * - Buffer = { 0xABC, 0xDEF }, half and complete callback called once.
 * - EOC and OVR interrupts disabled after one-shot transfer.
 */
void Ut_Adc_Isr_Transfer_InterruptsEnabledDataStored( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 2u );

    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_IT_EOC | LL_ADC_IT_OVR, UT_ADC_REG->IER );

    UT_ADC_REG->DR = 0xABCu;
    Ut_Adc_Call_Isr( ADC_ISR_EOC );
    UT_ADC_REG->DR = 0xDEFu;
    Ut_Adc_Call_Isr( ADC_ISR_EOC );

    TEST_ASSERT_EQUAL_HEX16( 0xABCu, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( 0xDEFu, utAdc_Buffer[ 1u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );

    /* Transfer stopped - interrupts disabled */
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER & ( LL_ADC_IT_EOC | LL_ADC_IT_OVR ) );
}


/**
 * \brief   ISR handles only enabled interrupt sources.
 *
 * \details Initializes ISR mode with buffer, calls ISR with EOC, OVR and JEOS
 *          flags before conversion start, then starts conversion and calls ISR
 *          with OVR flag.
 *
 * \par Expected results
 * - Before start: no callback (disabled interrupts are ignored).
 * - After start: error callback with ADC_ERROR_OVERRUN, buffer not written.
 */
void Ut_Adc_Isr_OverrunAndDisabledSources_HandledByEnableMask( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 2u );

    Ut_Adc_PeriphInit( &periphConfig );

    /* Transfer not started - pending flags with disabled interrupts are ignored */
    Ut_Adc_Call_Isr( ADC_ISR_EOC | ADC_ISR_OVR | ADC_ISR_JEOS );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_InjCnt );

    UT_ADC_REG->ISR = ADC_ISR_ADRDY;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    Ut_Adc_Call_Isr( ADC_ISR_OVR );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );
    TEST_ASSERT_EQUAL_HEX16( 0u, utAdc_Buffer[ 0u ] );
}


/**
 * \brief   ISR transfer mode of ADC3 - ADC3 interrupt registered in NVIC, data stored by its ISR.
 *
 * \note    Task AB#224: ISR transfer mode was rejected for ADC3 (ADC3 interrupt was marked as
 *          not available in the module).
 *
 * \details Initializes ADC3 in ISR mode with buffer of 2 samples, starts conversion and
 *          calls captured ISR twice with EOC flag of ADC3 (ADC3 DR = 0x123, 0x456).
 *
 * \par Expected results
 * - ADC_REQUEST_OK, handler registered for NVIC_PERIPH_IRQ_ADC3, its priority UT_ADC_PRIO
 *   set and the interrupt activated.
 * - EOC and OVR interrupts of ADC3 enabled by start, ADC1 interrupts not enabled.
 * - Buffer = { 0x123, 0x456 }, half and complete callback called once, EOC and OVR
 *   interrupts of ADC3 disabled after the one-shot transfer.
 * - Ignored on MCUs without ADC3 (test function exists always, the runner collects
 *   test functions without preprocessor).
 */
void Ut_Adc_Isr_Adc3Transfer_Adc3InterruptRegisteredAndDataStored( void )
{
#if !defined(ADC3)
    TEST_IGNORE_MESSAGE( "MCU without ADC3" );
#else
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 2u );

    periphConfig.PeriphId = ADC_PERIPH_3;
    utAdc_NvicIrq         = NVIC_PERIPH_IRQ_ADC3;

    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();
    Nvic_Set_PeriphIrq_Prio_StopIgnore();
    Nvic_Set_PeriphIrq_Active_StopIgnore();
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_ADC3, UT_ADC_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_ADC3, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( &periphConfig ) );
    TEST_ASSERT_NOT_NULL( utAdc_Isr );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( ADC_PERIPH_3 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_IT_EOC | LL_ADC_IT_OVR, ADC3->IER );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );

    ADC3->DR  = 0x123u;
    ADC3->ISR = ADC_ISR_EOC;
    utAdc_Isr();
    ADC3->DR  = 0x456u;
    ADC3->ISR = ADC_ISR_EOC;
    utAdc_Isr();

    TEST_ASSERT_EQUAL_HEX16( 0x123u, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( 0x456u, utAdc_Buffer[ 1u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADC3->IER & ( LL_ADC_IT_EOC | LL_ADC_IT_OVR ) );
#endif
}

/* ============================ DATA HANDLING =============================== */

/**
 * \brief   Adc_Set_DataConfig() switches data transfer mode.
 *
 * \details Initializes polling mode, then changes data configuration to ISR mode.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, ISR is registered in NVIC.
 * - Overrun mode is "data overwritten".
 * - Adc_Get_DataConfig() reads back ISR transfer mode.
 */
void Ut_Adc_Set_DataConfig_ChangeMode_NewModeInitialized( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 4u );
    adc_DataConfig_t   dataConfig   = periphConfig.DataConfig;
    adc_DataConfig_t   readConfig;

    Ut_Adc_PeriphInit( &periphConfig );

    dataConfig.TransferMode = ADC_TRANSFER_MODE_ISR;
    Ut_Adc_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &dataConfig ) );

    TEST_ASSERT_NOT_NULL( utAdc_Isr );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_OVR_DATA_OVERWRITTEN, LL_ADC_REG_GetOverrun( UT_ADC_REG ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &readConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_ISR, readConfig.TransferMode );
}


/**
 * \brief   Adc_Set_DataConfig() rejects invalid parameters and running transfer.
 *
 * \details Calls Adc_Set_DataConfig() with ADC_NULL_PTR configuration, invalid peripheral,
 *          invalid buffer mode, and with valid configuration during running transfer.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 */
void Ut_Adc_Set_DataConfig_RunningTransferOrInvalid_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 4u );
    adc_DataConfig_t   dataConfig   = periphConfig.DataConfig;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( ADC_PERIPH_CNT, &dataConfig ) );

    dataConfig.BufferMode = ADC_BUFFER_MODE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &dataConfig ) );

    /* Transfer running */
    dataConfig = periphConfig.DataConfig;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
}

/* ================================ FLAGS =================================== */

/**
 * \brief   Adc_Get_Flag() / Adc_Clear_Flag() handle all module flags.
 *
 * \details For every flag (EOC, EOS, OVR, JEOC, JEOS, AWD1-3): presets only the
 *          flag, then all other flags, then clears the flag from zeroed ISR.
 *          Finally invalid flag and ADC_NULL_PTR pointer are used.
 *
 * \par Expected results
 * - Flag is ACTIVE when its ISR bit is set and INACTIVE otherwise.
 * - Clear writes 1 to the flag bit only (write-1-to-clear).
 * - Invalid flag and ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Get_Flag_AllFlags_ReportedAndCleared( void )
{
    const uint32_t  llFlags[] = { LL_ADC_FLAG_EOC, LL_ADC_FLAG_EOS, LL_ADC_FLAG_OVR, LL_ADC_FLAG_JEOC,
                                  LL_ADC_FLAG_JEOS, LL_ADC_FLAG_AWD1, LL_ADC_FLAG_AWD2, LL_ADC_FLAG_AWD3 };
    adc_FlagState_t flagState = ADC_FLAG_INACTIVE;

    for( adc_FlagId_t flagId = ADC_FLAG_REG_EOC; ADC_FLAG_CNT > flagId; flagId++ )
    {
        UT_ADC_REG->ISR = llFlags[ flagId ];
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( UT_ADC_PERIPH, flagId, &flagState ) );
        TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, flagState );

        UT_ADC_REG->ISR = ~llFlags[ flagId ];
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( UT_ADC_PERIPH, flagId, &flagState ) );
        TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, flagState );

        /* Write 1 to clear */
        UT_ADC_REG->ISR = 0u;
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( UT_ADC_PERIPH, flagId ) );
        TEST_ASSERT_EQUAL_HEX32( llFlags[ flagId ], UT_ADC_REG->ISR );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Flag( UT_ADC_PERIPH, ADC_FLAG_CNT, &flagState ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Flag( UT_ADC_PERIPH, ADC_FLAG_REG_EOC, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Clear_Flag( UT_ADC_PERIPH, ADC_FLAG_CNT ) );
}

/* =========================== ANALOG WATCH-DOG ============================= */

/**
 * \brief   Adc_AwdInit() configures AWD1 monitoring all regular channels.
 *
 * \details Initializes AWD1, mode all regular channels, thresholds 100 - 3000,
 *          filter 4.
 *
 * \par Expected results
 * - AWD1 monitors all regular channels.
 * - Thresholds read back 100 / 3000, filter reads back 4.
 */
void Ut_Adc_AwdInit_Awd1Regular_ChannelsThresholdsAndFilter( void )
{
    adc_AwdConfig_t    awdConfig = { .AwdId = ADC_AWD_1, .AwdMode = ADC_AWD_MODE_ALL_REGULAR,
                                     .AwdLowThreshold = 100u, .AwdHighThreshold = 3000u, .AwdFilter = ADC_AWD_FILTER_4 };
    adc_AwdThreshold_t low       = 0u;
    adc_AwdThreshold_t high      = 0u;
    adc_AwdFilter_t    filter    = ADC_AWD_FILTER_CNT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_AWD_ALL_CHANNELS_REG, LL_ADC_GetAnalogWDMonitChannels( UT_ADC_REG, LL_ADC_AWD1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 100u, low );
    TEST_ASSERT_EQUAL_UINT16( 3000u, high );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdFilter( UT_ADC_PERIPH, ADC_AWD_1, &filter ) );
    TEST_ASSERT_EQUAL( ADC_AWD_FILTER_4, filter );
}


/**
 * \brief   Adc_AwdInit() configures AWD2 monitoring all channels.
 *
 * \details Initializes AWD2, mode all channels, thresholds 160 - 3200 (12 bit
 *          resolution), no filter.
 * \note    Bug AB#530: AWD2 / AWD3 compare 8 MSB of the result - thresholds were
 *          written unchanged (bits 8 - 11 to reserved bits).
 *
 * \par Expected results
 * - AWD2 monitors all regular and injected channels.
 * - TR2 holds 8 bit thresholds 10 / 200, thresholds read back 160 / 3200.
 */
void Ut_Adc_AwdInit_Awd2AllChannels_ThresholdsSet( void )
{
    adc_AwdConfig_t    awdConfig = { .AwdId = ADC_AWD_2, .AwdMode = ADC_AWD_MODE_ALL,
                                     .AwdLowThreshold = 160u, .AwdHighThreshold = 3200u, .AwdFilter = ADC_AWD_FILTER_NONE };
    adc_AwdThreshold_t low       = 0u;
    adc_AwdThreshold_t high      = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_AWD_ALL_CHANNELS_REG_INJ, LL_ADC_GetAnalogWDMonitChannels( UT_ADC_REG, LL_ADC_AWD2 ) );
    TEST_ASSERT_EQUAL_HEX32( ( 200u << ADC_TR2_HT2_Pos ) | ( 10u << ADC_TR2_LT2_Pos ), UT_ADC_REG->TR2 );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_2, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 160u, low );
    TEST_ASSERT_EQUAL_UINT16( 3200u, high );
}


/**
 * \brief   Analog watchdog thresholds are converted with the configured resolution.
 *
 * \details 8 bit resolution (CFGR.RES preset): AWD1 thresholds 20 - 250, AWD3
 *          thresholds 20 - 250. 12 bit resolution: AWD3 thresholds 100 - 4000,
 *          threshold above the maximum of 8 bit resolution.
 * \note    Bug AB#530: thresholds were not converted to the register format of the
 *          watch-dog (AWD1 12 bit, AWD2 / AWD3 8 bit).
 *
 * \par Expected results
 * - 8 bit: TR1 holds thresholds left aligned to 12 bits (320 / 4000), TR3 holds 20 / 250,
 *   both read back 20 / 250. Threshold 256: ADC_REQUEST_ERROR.
 * - 12 bit: AWD3 thresholds read back 96 / 4000 (4 LSB ignored by HW).
 */
void Ut_Adc_Set_AwdThresholds_Resolution_ConvertedToRegisterFormat( void )
{
    adc_AwdThreshold_t low  = 0u;
    adc_AwdThreshold_t high = 0u;

    LL_ADC_SetResolution( UT_ADC_REG, LL_ADC_RESOLUTION_8B );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, 20u, 250u ) );
    TEST_ASSERT_EQUAL_HEX32( ( 4000u << ADC_TR1_HT1_Pos ) | ( 320u << ADC_TR1_LT1_Pos ), UT_ADC_REG->TR1 & ( ADC_TR1_HT1 | ADC_TR1_LT1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 20u, low );
    TEST_ASSERT_EQUAL_UINT16( 250u, high );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_3, 20u, 250u ) );
    TEST_ASSERT_EQUAL_HEX32( ( 250u << ADC_TR3_HT3_Pos ) | ( 20u << ADC_TR3_LT3_Pos ), UT_ADC_REG->TR3 );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_3, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 20u, low );
    TEST_ASSERT_EQUAL_UINT16( 250u, high );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, 0u, 256u ) );

    LL_ADC_SetResolution( UT_ADC_REG, LL_ADC_RESOLUTION_12B );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_3, 100u, 4000u ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_3, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 96u, low );
    TEST_ASSERT_EQUAL_UINT16( 4000u, high );
}


/**
 * \brief   Analog watchdog API rejects modes not supported by HW.
 *
 * \details Calls:
 * - AWD2 with "all regular" mode (AWD2/3 do not distinguish groups),
 * - AWD1 with single channel mode without initialized peripheral (channel not converted),
 * - invalid AWD and ADC_NULL_PTR configuration,
 * - AWD2 filter 2 / no filter and AWD2 filter read,
 * - AWD1 threshold and filter change during conversion.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR in all cases except AWD2 "no filter", which returns
 *   ADC_REQUEST_OK.
 */
void Ut_Adc_AwdInit_UnsupportedModes_ReturnsError( void )
{
    adc_AwdConfig_t awdConfig = { .AwdId = ADC_AWD_2, .AwdMode = ADC_AWD_MODE_ALL_REGULAR,
                                  .AwdLowThreshold = 0u, .AwdHighThreshold = 4095u, .AwdFilter = ADC_AWD_FILTER_NONE };
    adc_AwdFilter_t filter    = ADC_AWD_FILTER_CNT;

    /* AWD2 / AWD3 do not distinguish groups */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    /* Single channel mode - no channel is converted (peripheral not initialized) */
    awdConfig.AwdId        = ADC_AWD_1;
    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelId = UT_ADC_VREF_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdId = ADC_AWD_CNT;
    awdConfig.AwdMode = ADC_AWD_MODE_ALL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, ADC_NULL_PTR ) );

    /* Filtering only on AWD1 */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_2, ADC_AWD_FILTER_2 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_2, ADC_AWD_FILTER_NONE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdFilter( UT_ADC_PERIPH, ADC_AWD_2, &filter ) );

    /* Conversion ongoing */
    UT_ADC_REG->CR = ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, 1u, 2u ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_1, ADC_AWD_FILTER_2 ) );
}


/**
 * \brief   Adc_AwdInit() configures analog watch-dog 1 on one channel.
 *
 * \details Initializes ADC1 with regular VREF channel 17 and injected temperature sensor channel 16,
 *          then initializes AWD1 (thresholds 100 - 3000) in the modes:
 *          single regular channel 17, single injected channel 16, single channel 16 (both groups),
 *          all regular channels.
 *          CFGR is compared with the bit positions of RM0481 Rev 5 28.6.4.
 * \note    Task AB#220: the single channel modes were rejected (no channel in adc_AwdConfig_t).
 *
 * \par Expected results
 * - Single regular 17:  AWD1CH = 17, AWD1SGL = 1, AWD1EN = 1, JAWD1EN = 0.
 * - Single injected 16: AWD1CH = 16, AWD1SGL = 1, AWD1EN = 0, JAWD1EN = 1.
 * - Single 16:          AWD1CH = 16, AWD1SGL = 1, AWD1EN = 1, JAWD1EN = 1.
 * - All regular:        AWD1CH = 0,  AWD1SGL = 0, AWD1EN = 1, JAWD1EN = 0.
 * - ADC_REQUEST_OK in all cases, thresholds read back 100 / 3000.
 */
void Ut_Adc_AwdInit_Awd1SingleChannel_ChannelAndGroupSelected( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t    awdConfig    = { .AwdId = ADC_AWD_1, .AwdMode = ADC_AWD_MODE_SINGLE_REGULAR, .AwdChannelId = UT_ADC_VREF_CHANNEL,
                                        .AwdChannelMask = ADC_AWD_CHANNEL_MASK_NONE, .AwdLowThreshold = 100u, .AwdHighThreshold = 3000u,
                                        .AwdFilter = ADC_AWD_FILTER_NONE };
    adc_AwdThreshold_t low          = 0u;
    adc_AwdThreshold_t high         = 0u;

    periphConfig.InjChannelsCnt = 1u;
    periphConfig.InjChannels[ 0u ].ChannelId       = UT_ADC_TEMP_CHANNEL;
    periphConfig.InjChannels[ 0u ].ChannelInput    = ADC_CHANNEL_INPUT_TEMP;
    periphConfig.InjChannels[ 0u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_AWD1_SINGLE( 17u, UT_ADC_CFGR_AWD1EN ), UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );

    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE_INJECTED;
    awdConfig.AwdChannelId = UT_ADC_TEMP_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_AWD1_SINGLE( 16u, UT_ADC_CFGR_JAWD1EN ), UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );

    awdConfig.AwdMode = ADC_AWD_MODE_SINGLE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_AWD1_SINGLE( 16u, UT_ADC_CFGR_AWD1EN | UT_ADC_CFGR_JAWD1EN ), UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );

    awdConfig.AwdMode = ADC_AWD_MODE_ALL_REGULAR;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR_AWD1EN, UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, &low, &high ) );
    TEST_ASSERT_EQUAL_UINT16( 100u, low );
    TEST_ASSERT_EQUAL_UINT16( 3000u, high );
}


/**
 * \brief   Adc_AwdInit() configures analog watch-dog 2 / 3 on a channel set.
 *
 * \details Checks the channel set constants, initializes ADC1 with regular sequence VREF
 *          (channel 17) and temperature sensor (channel 16), then initializes in single mode
 *          AWD2 with channels 16 and 17 and AWD3 with channel 17, then AWD2 in mode all channels.
 *          AWD2CR / AWD3CR are compared with RM0481 Rev 5 28.6.19 / 28.6.20 (bit n = channel n).
 * \note    Task AB#220: the channel set of AWD2 / AWD3 was not configurable, the channel list
 *          was an enumeration of bit masks.
 *
 * \par Expected results
 * - ADC_AWD_CHANNEL_MASK_n is bit n (n = 0 - 19), ADC_AWD_CHANNEL_MASK_ALL is 0x000FFFFF,
 *   ADC_AWD_CHANNEL_MASK_NONE is 0.
 * - AWD2CR = bits 16 and 17, AWD3CR = bit 17, CFGR AWD1 selection unchanged (0).
 * - AWD2 all channels: AWD2CR = 0x000FFFFF.
 */
void Ut_Adc_AwdInit_Awd23ChannelMask_ChannelsSelected( void )
{
    const adc_AwdChannelMask_t channelMasks[ UT_ADC_AWD_CHANNEL_CNT ] =
    {
        ADC_AWD_CHANNEL_MASK_0,  ADC_AWD_CHANNEL_MASK_1,  ADC_AWD_CHANNEL_MASK_2,  ADC_AWD_CHANNEL_MASK_3,
        ADC_AWD_CHANNEL_MASK_4,  ADC_AWD_CHANNEL_MASK_5,  ADC_AWD_CHANNEL_MASK_6,  ADC_AWD_CHANNEL_MASK_7,
        ADC_AWD_CHANNEL_MASK_8,  ADC_AWD_CHANNEL_MASK_9,  ADC_AWD_CHANNEL_MASK_10, ADC_AWD_CHANNEL_MASK_11,
        ADC_AWD_CHANNEL_MASK_12, ADC_AWD_CHANNEL_MASK_13, ADC_AWD_CHANNEL_MASK_14, ADC_AWD_CHANNEL_MASK_15,
        ADC_AWD_CHANNEL_MASK_16, ADC_AWD_CHANNEL_MASK_17, ADC_AWD_CHANNEL_MASK_18, ADC_AWD_CHANNEL_MASK_19,
    };
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t    awdConfig    = { .AwdId = ADC_AWD_2, .AwdMode = ADC_AWD_MODE_SINGLE, .AwdChannelId = ADC_CHANNEL_0,
                                        .AwdChannelMask = ADC_AWD_CHANNEL_MASK_16 | ADC_AWD_CHANNEL_MASK_17,
                                        .AwdLowThreshold = 160u, .AwdHighThreshold = 3200u, .AwdFilter = ADC_AWD_FILTER_NONE };

    for( uint32_t channelIdx = 0u; UT_ADC_AWD_CHANNEL_CNT > channelIdx; channelIdx++ )
    {
        TEST_ASSERT_EQUAL_HEX32( 1uL << channelIdx, channelMasks[ channelIdx ] );
    }

    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWDCR_ALL_CHANNELS, ADC_AWD_CHANNEL_MASK_ALL );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADC_AWD_CHANNEL_MASK_NONE );

    periphConfig.RegChannelsCnt = 2u;
    periphConfig.RegChannels[ 1u ].ChannelId       = UT_ADC_TEMP_CHANNEL;
    periphConfig.RegChannels[ 1u ].ChannelInput    = ADC_CHANNEL_INPUT_TEMP;
    periphConfig.RegChannels[ 1u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;

    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( ( 1uL << 16u ) | ( 1uL << 17u ), UT_ADC_REG->AWD2CR );

    awdConfig.AwdId          = ADC_AWD_3;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_17;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( 1uL << 17u, UT_ADC_REG->AWD3CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );

    awdConfig.AwdId   = ADC_AWD_2;
    awdConfig.AwdMode = ADC_AWD_MODE_ALL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWDCR_ALL_CHANNELS, UT_ADC_REG->AWD2CR );
}


/**
 * \brief   Adc_AwdInit() rejects monitored channels which are not converted.
 *
 * \details Initializes ADC1 with the regular VREF channel 17 only and calls Adc_AwdInit() with:
 * - AWD1 single channel 16 (not converted),
 * - AWD1 single injected channel 17 (converted by the regular group only),
 * - AWD1 single regular channel ADC_CHANNEL_CNT (invalid channel),
 * - AWD1 invalid mode ADC_AWD_MODE_CNT,
 * - AWD2 single mode with empty channel set, with channels 16 and 17 (16 not converted) and with
 *   bit 20 (no channel 20),
 * - AWD3 single regular mode with channel 17 (AWD3 does not distinguish groups),
 * then deinitializes ADC1 and initializes AWD1 single channel 17.
 * \note    Task AB#220: RM0481 Rev 5 28.6.4, 28.6.19, 28.6.20 - the channels selected by AWD1CH /
 *          AWDxCH must be also selected into the SQi or JSQi bits.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR in all cases.
 * - CFGR AWD1 selection, AWD2CR, AWD3CR, TR1, TR2 and TR3 are not written (stay 0).
 */
void Ut_Adc_AwdInit_ChannelNotConverted_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t    awdConfig    = { .AwdId = ADC_AWD_1, .AwdMode = ADC_AWD_MODE_SINGLE, .AwdChannelId = UT_ADC_TEMP_CHANNEL,
                                        .AwdChannelMask = ADC_AWD_CHANNEL_MASK_NONE, .AwdLowThreshold = 100u, .AwdHighThreshold = 3000u,
                                        .AwdFilter = ADC_AWD_FILTER_NONE };

    Ut_Adc_PeriphInit( &periphConfig );

    /* Channel 16 is not converted */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    /* Channel 17 is converted by the regular group only */
    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE_INJECTED;
    awdConfig.AwdChannelId = UT_ADC_VREF_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE_REGULAR;
    awdConfig.AwdChannelId = ADC_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdMode      = ADC_AWD_MODE_CNT;
    awdConfig.AwdChannelId = UT_ADC_VREF_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    /* AWD2 channel set: empty, channel 16 not converted, no channel 20 */
    awdConfig.AwdId          = ADC_AWD_2;
    awdConfig.AwdMode        = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_NONE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_16 | ADC_AWD_CHANNEL_MASK_17;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_17 | ( ADC_AWD_CHANNEL_MASK_19 << 1u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    /* AWD3 does not distinguish groups */
    awdConfig.AwdId          = ADC_AWD_3;
    awdConfig.AwdMode        = ADC_AWD_MODE_SINGLE_REGULAR;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_17;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    /* No channel is converted after deinitialization */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );
    awdConfig.AwdId   = ADC_AWD_1;
    awdConfig.AwdMode = ADC_AWD_MODE_SINGLE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR & UT_ADC_CFGR_AWD1_BITS );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->AWD2CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->AWD3CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->TR1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->TR2 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->TR3 );
}

/* ----------------------------- DMA mode ----------------------------------- */

/**
 * \brief   DMA data configuration initializes the GPDMA channel and limits the ADC DMA requests.
 *
 * \details Initializes ADC1 in DMA mode (one shot buffer of 4 samples, half transfer callback,
 *          high priority) and evaluates the configuration passed to Gpdma_Init().
 *
 * \par Expected results
 * - Gpdma_Init() 1x: peripheral to memory, request ADC1, 16-bit, source ADC DR (static),
 *   destination the data buffer (increment), block of 8 bytes, priority of the configuration.
 * - Transfer complete, half transfer and error handlers registered, all GPDMA errors reported.
 * - GPDMA channel interrupt enabled, ADC DMA requests limited (DMNGT = one shot), ADC ISR registered.
 */
void Ut_Adc_PeriphInit_DmaOneShot_ChannelInitializedAndDmaRequestsLimited( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel    = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    periphConfig.DataConfig.DmaPriority = ADC_DMA_PRIORITY_HIGH;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL( (gpdma_PeriphId_t)periphConfig.DataConfig.DmaPeriphId, utAdc_DmaConfig[ 0u ].PeriphId );
    TEST_ASSERT_EQUAL( (gpdma_ChannelId_t)periphConfig.DataConfig.DmaChannelId, utAdc_DmaConfig[ 0u ].ChannelId );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)ADC_DMA_PRIORITY_HIGH, utAdc_DmaConfig[ 0u ].ChannelPrio );

    TEST_ASSERT_EQUAL( GPDMA_DIR_PERIPH_TO_MEMORY,  utAdc_DmaXferConfig[ 0u ].Direction );
    TEST_ASSERT_EQUAL( GPDMA_REQ_ADC1,              utAdc_DmaXferConfig[ 0u ].RequestSource );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_DMA_SAMPLES * sizeof( adc_Data_t ), utAdc_DmaXferConfig[ 0u ].BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&UT_ADC_REG->DR, utAdc_DmaXferConfig[ 0u ].SourceAddr );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_STATIC,           utAdc_DmaXferConfig[ 0u ].SourceAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_16BITS,      utAdc_DmaXferConfig[ 0u ].SourceDataSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utAdc_Buffer, utAdc_DmaXferConfig[ 0u ].DestinationAddr );
    TEST_ASSERT_EQUAL( GPDMA_ADDR_INCREMENT,        utAdc_DmaXferConfig[ 0u ].DestinationAddrMode );
    TEST_ASSERT_EQUAL( GPDMA_DATA_SIZE_16BITS,      utAdc_DmaXferConfig[ 0u ].DestinationDataSize );

    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].TransferCompleteIsr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].HalfTransferIsr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].ErrorIsr );
    TEST_ASSERT_EQUAL( UT_ADC_DMA_ERROR_MASK, utAdc_DmaConfig[ 0u ].ErrorMask );

    TEST_ASSERT_EQUAL_UINT32( 1u, channel->IrqOnCnt );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_DMA_TRANSFER_LIMITED, LL_ADC_REG_GetDMATransfer( UT_ADC_REG ) );
    TEST_ASSERT_NOT_NULL( utAdc_Isr );
}


/**
 * \brief   Circular buffer keeps the ADC DMA requests unlimited.
 *
 * \details Initializes ADC1 in DMA mode with circular buffer.
 *
 * \par Expected results
 * - ADC DMA requests unlimited (DMNGT = circular), GPDMA channel initialized 1x.
 */
void Ut_Adc_PeriphInit_DmaCircular_DmaRequestsUnlimited( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_DMA_TRANSFER_UNLIMITED, LL_ADC_REG_GetDMATransfer( UT_ADC_REG ) );
}


/**
 * \brief   Configuration without half transfer callback does not register the half transfer handler.
 *
 * \details Initializes ADC1 in DMA mode without HalfTransferCallback.
 *
 * \par Expected results
 * - Gpdma_Init() 1x without half transfer handler, transfer complete handler registered.
 */
void Ut_Adc_PeriphInit_DmaWithoutHalfCallback_NoHalfTransferHandler( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    periphConfig.DataConfig.HalfTransferCallback = ADC_NULL_PTR;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_NULL( utAdc_DmaConfig[ 0u ].HalfTransferIsr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].TransferCompleteIsr );
}


/**
 * \brief   GPDMA initialization failures are reported.
 *
 * \details Initializes ADC1 in DMA mode with failing Gpdma_Init(), then with failing
 *          Gpdma_Get_DefaultConfig() (every initialization uses another GPDMA channel).
 *
 * \par Expected results
 * - Adc_PeriphInit() returns ADC_REQUEST_ERROR, the channel interrupt is not enabled.
 * - Default configuration failure: Gpdma_Init() is not called.
 */
void Ut_Adc_PeriphInit_DmaGpdmaInitFailure_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel    = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();
    utAdc_DmaInitState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, channel->IrqOnCnt );
}


/**
 * \brief   Missing GPDMA default configuration is reported.
 *
 * \details Gpdma_Get_DefaultConfig() returns error.
 *
 * \par Expected results
 * - Adc_PeriphInit() returns ADC_REQUEST_ERROR, Gpdma_Init() is not called.
 */
void Ut_Adc_PeriphInit_DmaDefaultConfigFailure_ReturnsErrorWithoutInit( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();
    utAdc_DmaDefaultState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_DmaInitCnt );
}


/**
 * \brief   Invalid DMA peripheral or priority is rejected.
 *
 * \details Initializes ADC1 in DMA mode with invalid GPDMA peripheral, then with invalid priority.
 *
 * \par Expected results
 * - Adc_PeriphInit() returns ADC_REQUEST_ERROR, Gpdma_Init() is not called.
 */
void Ut_Adc_PeriphInit_DmaInvalidPeriphOrPriority_ReturnsErrorWithoutInit( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_Ignore_PeriphMocks();

    periphConfig.DataConfig.DmaPeriphId = ADC_DMA_PERIPH_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    periphConfig.DataConfig.DmaPriority = (adc_DmaPriority_t)GPDMA_PRIORITY_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_DmaInitCnt );
}


/**
 * \brief   Configured GPDMA channel is reused, priority and half transfer handler are updated.
 *
 * \details Initializes DMA mode, then configures it again with the same channel and another
 *          priority (Adc_Set_DataConfig()).
 *
 * \par Expected results
 * - Gpdma_Init() called only 1x (first configuration).
 * - Second configuration: Gpdma_Set_Priority() with the new priority, half transfer handler
 *   registered and its interrupt enabled, GPDMA interrupt enabled again.
 */
void Ut_Adc_Set_DataConfig_DmaSameChannel_PriorityAndHalfHandlerUpdatedWithoutInit( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    adc_DataConfig_t     dataConfig   = periphConfig.DataConfig;
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &dataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );

    dataConfig.DmaPriority = ADC_DMA_PRIORITY_VERYHIGH;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &dataConfig ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->PrioCnt );
    TEST_ASSERT_EQUAL( (gpdma_Priority_t)ADC_DMA_PRIORITY_VERYHIGH, channel->Prio );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->HalfIsrCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->HalfOnCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, channel->HalfOffCnt );
    TEST_ASSERT_EQUAL_UINT32( 2u, channel->IrqOnCnt );
}


/**
 * \brief   Reused GPDMA channel without half transfer callback disables the half transfer interrupt.
 *
 * \details Initializes DMA mode, then configures it again with the same channel and without
 *          HalfTransferCallback.
 *
 * \par Expected results
 * - Gpdma_Init() called only 1x, Gpdma_Set_HalfTransferIrqInactive() 1x, no half transfer
 *   handler registration.
 */
void Ut_Adc_Set_DataConfig_DmaSameChannelWithoutHalfCallback_HalfTransferIrqDisabled( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    adc_DataConfig_t     dataConfig   = periphConfig.DataConfig;
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &dataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    dataConfig.HalfTransferCallback = ADC_NULL_PTR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &dataConfig ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->PrioCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, channel->HalfIsrCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, channel->HalfOnCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->HalfOffCnt );
}


/**
 * \brief   One shot DMA transfer arms the channel and the transfer complete stops the conversion.
 *
 * \details Initializes DMA mode, starts the regular conversion and calls the transfer complete
 *          handler captured from Gpdma_Init().
 *
 * \par Expected results
 * - Start: block size 8 bytes, destination the data buffer, channel enabled, only the overrun
 *   interrupt enabled (no EOC), conversion started.
 * - Transfer complete: complete callback 1x, conversion stopped, channel disabled, overrun
 *   interrupt disabled.
 */
void Ut_Adc_Set_RegStart_DmaOneShot_ChannelArmedAndTransferCompleteStopsConversion( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_UINT32( UT_ADC_DMA_SAMPLES * sizeof( adc_Data_t ), channel->BlockSize );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utAdc_Buffer, channel->DstAddr );
    TEST_ASSERT_EQUAL_UINT32( 1u, channel->ActiveCnt );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_IT_OVR, UT_ADC_REG->IER & ( LL_ADC_IT_EOC | LL_ADC_IT_OVR ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );

    const uint32_t inactiveCnt = channel->InactiveCnt;

    utAdc_DmaConfig[ 0u ].TransferCompleteIsr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_GREATER_THAN_UINT32( inactiveCnt, channel->InactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER & LL_ADC_IT_OVR );
}


/**
 * \brief   Circular DMA transfer re-arms the channel at every transfer complete.
 *
 * \details Initializes DMA mode with circular buffer, starts the conversion and calls the transfer
 *          complete handler twice.
 *
 * \par Expected results
 * - Channel enabled 3x (start + 2 re-arms), complete callback 2x, conversion keeps running,
 *   channel not disabled.
 */
void Ut_Adc_Dma_Circular_TransferComplete_ChannelRearmedAndConversionKeepsRunning( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    const uint32_t inactiveCnt = channel->InactiveCnt;

    utAdc_DmaConfig[ 0u ].TransferCompleteIsr();
    utAdc_DmaConfig[ 0u ].TransferCompleteIsr();

    TEST_ASSERT_EQUAL_UINT32( 3u, channel->ActiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 2u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_EQUAL_UINT32( inactiveCnt, channel->InactiveCnt );
}


/**
 * \brief   Failed re-arm of the circular DMA transfer is reported as DMA transfer error.
 *
 * \details Starts a circular DMA transfer, Gpdma_Set_ChannelActive() fails at the transfer complete.
 *
 * \par Expected results
 * - Error callback 1x with ADC_ERROR_DMA_TRANSFER, no complete callback.
 */
void Ut_Adc_Dma_Circular_RearmError_DmaTransferErrorReported( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    utAdc_DmaActiveState = GPDMA_REQUEST_ERROR;
    utAdc_DmaConfig[ 0u ].TransferCompleteIsr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_DMA_TRANSFER, utAdc_LastError );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_CompleteCnt );
}


/**
 * \brief   GPDMA half transfer handler reports the half filled buffer.
 *
 * \details Initializes DMA mode with HalfTransferCallback and calls the captured half transfer handler.
 *
 * \par Expected results
 * - Half transfer callback 1x, no complete and no error callback.
 */
void Ut_Adc_Dma_HalfTransfer_CallsHalfCallback( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].HalfTransferIsr );
    utAdc_DmaConfig[ 0u ].HalfTransferIsr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_ErrorCnt );
}


/**
 * \brief   DMA transfer start reports GPDMA channel enable error.
 *
 * \details Gpdma_Set_ChannelActive() returns error at the conversion start, then it succeeds.
 *
 * \par Expected results
 * - First start: ADC_REQUEST_ERROR, conversion not started.
 * - Second start: ADC_REQUEST_OK (the failed start did not leave a running transfer).
 */
void Ut_Adc_Set_RegStart_DmaChannelActivationError_ReturnsErrorWithoutConversion( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    utAdc_DmaActiveState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );

    utAdc_DmaActiveState = GPDMA_REQUEST_OK;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   GPDMA error bits are reported to the user.
 *
 * \details Calls the error handler captured from Gpdma_Init() with every reported error bit,
 *          with two bits at once and with no bit.
 *
 * \par Expected results
 * - Error callback with ADC_ERROR_DMA_TRANSFER / _DMA_CONFIG / _DMA_CONFIG_UPDATE /
 *   _DMA_TRIGGER_OVERRUN for the respective bit.
 * - Two bits: two error callbacks (the last one for the higher error identification).
 * - No bit: no callback.
 */
void Ut_Adc_Dma_GpdmaErrors_ReportedToUser( void )
{
    const struct
    {
        gpdma_ErrorMaskId_t DmaError;
        adc_ErrorId_t       ErrorId;
    }   errorLut[] =
    {
        { GPDMA_ERROR_TRANSFER,      ADC_ERROR_DMA_TRANSFER        },
        { GPDMA_ERROR_CONFIG_ERROR,  ADC_ERROR_DMA_CONFIG          },
        { GPDMA_ERROR_CONFIG_UPDATE, ADC_ERROR_DMA_CONFIG_UPDATE   },
        { GPDMA_ERROR_TRIG_OVERRUN,  ADC_ERROR_DMA_TRIGGER_OVERRUN },
    };
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    for( uint32_t errIdx = 0u; ( sizeof( errorLut ) / sizeof( errorLut[ 0u ] ) ) > errIdx; errIdx++ )
    {
        utAdc_ErrorCnt  = 0u;
        utAdc_LastError = ADC_ERROR_CNT;

        utAdc_DmaConfig[ 0u ].ErrorIsr( errorLut[ errIdx ].DmaError );

        TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
        TEST_ASSERT_EQUAL( errorLut[ errIdx ].ErrorId, utAdc_LastError );
    }

    utAdc_ErrorCnt  = 0u;
    utAdc_LastError = ADC_ERROR_CNT;

    utAdc_DmaConfig[ 0u ].ErrorIsr( (gpdma_ErrorMaskId_t)( GPDMA_ERROR_TRANSFER | GPDMA_ERROR_TRIG_OVERRUN ) );

    TEST_ASSERT_EQUAL_UINT32( 2u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_DMA_TRIGGER_OVERRUN, utAdc_LastError );

    utAdc_DmaConfig[ 0u ].ErrorIsr( (gpdma_ErrorMaskId_t)0u );

    TEST_ASSERT_EQUAL_UINT32( 2u, utAdc_ErrorCnt );
}


/**
 * \brief   DMA transfer mode of ADC3 - GPDMA request ADC3 and the GPDMA handlers of ADC3 are used.
 *
 * \note    Task AB#224: DMA transfer mode was rejected for ADC3 (ADC3 request was not available
 *          in the GPDMA module, Task AB#229).
 *
 * \details Initializes ADC3 in DMA mode (one shot buffer of 4 samples, half transfer callback),
 *          starts the conversion and calls the half transfer, error and transfer complete
 *          handlers captured from Gpdma_Init().
 *
 * \par Expected results
 * - Gpdma_Init() 1x: request GPDMA_REQ_ADC3, source ADC3 DR, destination the data buffer,
 *   transfer complete / half transfer / error handlers registered; ADC3 interrupt registered
 *   in NVIC; ADC3 DMA requests limited (DMNGT = one shot).
 * - Start: ADC3 conversion started, only the overrun interrupt of ADC3 enabled.
 * - Half transfer handler: half callback 1x. Error handler (transfer error): error callback 1x
 *   with ADC_ERROR_DMA_TRANSFER. Transfer complete handler: complete callback 1x, ADC3
 *   conversion stopped.
 * - ADC1 is not touched (CR = 0).
 * - Ignored on MCUs without ADC3 (test function exists always, the runner collects
 *   test functions without preprocessor).
 */
void Ut_Adc_Dma_Adc3Transfer_Adc3RequestAndHandlersConnected( void )
{
#if !defined(ADC3)
    TEST_IGNORE_MESSAGE( "MCU without ADC3" );
#else
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    periphConfig.PeriphId = ADC_PERIPH_3;
    utAdc_NvicIrq         = NVIC_PERIPH_IRQ_ADC3;

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL( GPDMA_REQ_ADC3, utAdc_DmaXferConfig[ 0u ].RequestSource );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)&ADC3->DR, utAdc_DmaXferConfig[ 0u ].SourceAddr );
    TEST_ASSERT_EQUAL_HEX32( (uint32_t)(uintptr_t)utAdc_Buffer, utAdc_DmaXferConfig[ 0u ].DestinationAddr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].TransferCompleteIsr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].HalfTransferIsr );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig[ 0u ].ErrorIsr );
    TEST_ASSERT_NOT_NULL( utAdc_Isr );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_DMA_TRANSFER_LIMITED, LL_ADC_REG_GetDMATransfer( ADC3 ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( ADC_PERIPH_3 ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, ADC3->CR & ADC_CR_ADSTART );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_IT_OVR, ADC3->IER & ( LL_ADC_IT_EOC | LL_ADC_IT_OVR ) );

    utAdc_DmaConfig[ 0u ].HalfTransferIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );

    utAdc_DmaConfig[ 0u ].ErrorIsr( GPDMA_ERROR_TRANSFER );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_DMA_TRANSFER, utAdc_LastError );

    utAdc_DmaConfig[ 0u ].TransferCompleteIsr();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, ADC3->CR & ADC_CR_ADSTART );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
#endif
}


/**
 * \brief   Stopping a running DMA transfer disables the channel and the overrun interrupt.
 *
 * \details Starts a DMA transfer and stops it by Adc_Set_RegStop().
 *
 * \par Expected results
 * - Conversion stopped, GPDMA channel disabled, overrun interrupt disabled.
 */
void Ut_Adc_Set_RegStop_DmaRunning_ChannelAndOverrunInterruptStopped( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    const uint32_t inactiveCnt = channel->InactiveCnt;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_GREATER_THAN_UINT32( inactiveCnt, channel->InactiveCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER & LL_ADC_IT_OVR );
}


/**
 * \brief   GPDMA channel disable error is reported by the stop of the transfer.
 *
 * \details Starts a DMA transfer, Gpdma_Set_ChannelInactive() fails at Adc_Set_RegStop().
 *
 * \par Expected results
 * - Adc_Set_RegStop() returns ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_RegStop_DmaChannelStopError_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    utAdc_DmaInactiveState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStop( UT_ADC_PERIPH ) );
}


/**
 * \brief   ADC overrun is reported in DMA mode.
 *
 * \details Starts a DMA transfer and calls the captured ADC ISR with the OVR flag.
 *
 * \par Expected results
 * - Error callback 1x with ADC_ERROR_OVERRUN.
 */
void Ut_Adc_Isr_DmaMode_OverrunReported( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    Ut_Adc_Call_Isr( ADC_ISR_OVR );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );
}


/**
 * \brief   Deinitialization releases the GPDMA channel and disables the ADC DMA requests.
 *
 * \details Initializes DMA mode and deinitializes the peripheral.
 *
 * \par Expected results
 * - GPDMA channel disabled and its interrupt disabled, ADC DMA requests disabled (DMNGT = 0).
 */
void Ut_Adc_Deinit_DmaInitialized_ChannelReleasedAndDmaRequestsDisabled( void )
{
    adc_PeriphConfig_t   periphConfig = Ut_Adc_Get_DmaPeriphConfig();
    utAdc_DmaChannel_t * channel      = Ut_Adc_Get_DmaChannel( &periphConfig.DataConfig );

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    const uint32_t inactiveCnt = channel->InactiveCnt;
    const uint32_t irqOffCnt   = channel->IrqOffCnt;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    TEST_ASSERT_GREATER_THAN_UINT32( inactiveCnt, channel->InactiveCnt );
    TEST_ASSERT_EQUAL_UINT32( irqOffCnt + 1u, channel->IrqOffCnt );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_REG_DMA_TRANSFER_NONE, LL_ADC_REG_GetDMATransfer( UT_ADC_REG ) );
}


/**
 * \brief   GPDMA channel disable error is reported by the deinitialization.
 *
 * \details Initializes DMA mode, Gpdma_Set_ChannelInactive() fails at Adc_Deinit().
 *
 * \par Expected results
 * - Adc_Deinit() returns ADC_REQUEST_ERROR.
 */
void Ut_Adc_Deinit_DmaChannelStopError_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_DmaPeriphConfig();

    Ut_Adc_Setup_DmaMocks();
    Ut_Adc_PeriphInit( &periphConfig );

    utAdc_DmaInactiveState = GPDMA_REQUEST_ERROR;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Deinit( UT_ADC_PERIPH ) );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief HW model of all ADC peripherals - runs in background thread.
 *
 * Calibration ends immediately, disable request clears ADEN, stop requests clear
 * the conversion start bits.
 */
static void Ut_Adc_HwModel( void )
{
    for( uint32_t regIdx = 0u; ( sizeof( utAdc_ModelReg ) / sizeof( utAdc_ModelReg[ 0u ] ) ) > regIdx; regIdx++ )
    {
        ADC_TypeDef * const adcReg = utAdc_ModelReg[ regIdx ];
        const uint32_t      cr     = adcReg->CR;

        if( 0u != ( cr & ADC_CR_ADCAL ) )
        {
            (void)__atomic_and_fetch( &adcReg->CR, ~ADC_CR_ADCAL, __ATOMIC_SEQ_CST );
        }
        else
        {
            /* Calibration not requested */
        }

        if( 0u != ( cr & ADC_CR_ADDIS ) )
        {
            (void)__atomic_and_fetch( &adcReg->CR, ~( ADC_CR_ADDIS | ADC_CR_ADEN ), __ATOMIC_SEQ_CST );
        }
        else
        {
            /* Disable not requested */
        }

        if( 0u != ( cr & ADC_CR_ADSTP ) )
        {
            (void)__atomic_and_fetch( &adcReg->CR, ~( ADC_CR_ADSTP | ADC_CR_ADSTART ), __ATOMIC_SEQ_CST );
        }
        else
        {
            /* Regular stop not requested */
        }

        if( 0u != ( cr & ADC_CR_JADSTP ) )
        {
            (void)__atomic_and_fetch( &adcReg->CR, ~( ADC_CR_JADSTP | ADC_CR_JADSTART ), __ATOMIC_SEQ_CST );
        }
        else
        {
            /* Injected stop not requested */
        }
    }
}


/**
 * \brief Starts the ADC HW model.
 */
static void Ut_Adc_Set_ModelActive( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( Ut_Adc_HwModel ) );
}


/**
 * \brief RCC clock stub - HCLK, SYSCLK and HSI 64 MHz, CSI 4 MHz, HSE 8 MHz, PLL2R off.
 */
static rcc_RequestState_t Ut_Adc_RccGetClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    (void)callCnt;

    switch( periphId )
    {
        case RCC_PERIPH_ADC_HCLK:
        case RCC_PERIPH_ADC_SYSCLK:
        case RCC_PERIPH_ADC_HSI:
            *periphClk = UT_ADC_HCLK_HZ;
            break;

        case RCC_PERIPH_ADC_CSI:
            *periphClk = UT_ADC_CSI_HZ;
            break;

        case RCC_PERIPH_ADC_HSE:
            *periphClk = UT_ADC_HSE_HZ;
            break;

        default:
            *periphClk = 0u;
            break;
    }

    return ( RCC_REQUEST_OK );
}


/**
 * \brief GPIO initialization stub - stores the pin configuration.
 */
static gpio_RequestState_t Ut_Adc_GpioInitStub( gpio_Config_t *gpioConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( gpioConfig );

    utAdc_GpioConfig = *gpioConfig;
    utAdc_GpioInitCnt++;

    return ( GPIO_REQUEST_OK );
}


/**
 * \brief NVIC handler registration stub - stores ISR of the ADC (interrupt \ref utAdc_NvicIrq expected).
 */
static nvic_RequestState_t Ut_Adc_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId, const nvic_IsrCallback_t irqHandler, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( utAdc_NvicIrq, irqId );
    TEST_ASSERT_NOT_NULL( irqHandler );

    utAdc_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief Ignores all calls of RCC / NVIC / GPIO functions used by the module.
 */
static void Ut_Adc_Ignore_PeriphMocks( void )
{
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Get_PeriphClk_StubWithCallback( Ut_Adc_RccGetClkStub );
    Gpio_Init_StubWithCallback( Ut_Adc_GpioInitStub );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( Ut_Adc_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_OK );
}


/**
 * \brief Removes all expectations and ignores of the mocks.
 */
static void Ut_Adc_Reset_Mocks( void )
{
    MockRcc_Port_Destroy();
    MockNvic_Port_Destroy();
    MockGpio_Port_Destroy();
    MockGpdma_Port_Destroy();
    MockRcc_Port_Init();
    MockNvic_Port_Init();
    MockGpio_Port_Init();
    MockGpdma_Port_Init();
}


/**
 * \brief Releases static module context of the previous test (clock source, channel
 *        inputs, data handling) and re-initializes the mocks. Registers must be zeroed.
 */
static void Ut_Adc_Release( void )
{
    Ut_Adc_Ignore_PeriphMocks();

    /* Release of a DMA data handling disables the GPDMA channel (not ignored in the tests, which count the calls) */
    Gpdma_Set_ChannelInactive_IgnoreAndReturn( GPDMA_REQUEST_OK );
    Gpdma_Set_InterruptInactive_IgnoreAndReturn( GPDMA_REQUEST_OK );

    (void)Adc_Deinit( UT_ADC_PERIPH );
#if defined (ADC3)
    (void)Adc_Deinit( ADC_PERIPH_3 );
#endif /* ADC3 */
    (void)Adc_Set_ClockSource( ADC_CLK_SRC_HCLK );

    Ut_Adc_Reset_Mocks();
}


/**
 * \brief Returns ADC1 configuration: one regular VREF channel, software trigger.
 *
 * \param xferMode   [in]: Data transfer mode
 * \param bufferSize [in]: Count of samples of data buffer (0 - no buffer)
 */
static adc_PeriphConfig_t Ut_Adc_Get_PeriphConfig( adc_TransferMode_t xferMode, adc_BufferSize_t bufferSize )
{
    adc_PeriphConfig_t periphConfig = { 0 };

    periphConfig.PeriphId        = UT_ADC_PERIPH;
    periphConfig.Resolution      = ADC_RESOLUTION_12BIT;
    periphConfig.RegTriggerMode  = ADC_REG_TRIGGER_MODE_SINGLE;
    periphConfig.RegTriggerEdge  = ADC_TRIGGER_EDGE_RISING;
    periphConfig.RegTriggerId    = ADC_REG_TRIGGER_SOFTWARE;
    periphConfig.RegChannelsCnt  = 1u;
    periphConfig.RegChannels[ 0u ].ChannelId       = UT_ADC_VREF_CHANNEL;
    periphConfig.RegChannels[ 0u ].ChannelInput    = ADC_CHANNEL_INPUT_VREF;
    periphConfig.RegChannels[ 0u ].ChannelSampling = ADC_CHANNEL_SAMPLING_640_5_CYCLES;
    periphConfig.InjTriggerMode  = ADC_INJ_TRIGGER_MODE_CONTINUOUS;
    periphConfig.InjTriggerId    = ADC_INJ_TRIGGER_SOFTWARE;
    periphConfig.InjTriggerEdge  = ADC_TRIGGER_EDGE_RISING;
    periphConfig.InjChannelsCnt  = 0u;

    periphConfig.DataConfig.TransferMode             = xferMode;
    periphConfig.DataConfig.DataBuffer               = ( 0u < bufferSize ) ? utAdc_Buffer : ADC_NULL_PTR;
    periphConfig.DataConfig.BufferSize               = bufferSize;
    periphConfig.DataConfig.BufferMode               = ADC_BUFFER_MODE_ONE_SHOT;
    periphConfig.DataConfig.DmaPeriphId              = ADC_DMA_PERIPH_1;
    periphConfig.DataConfig.DmaChannelId             = ADC_DMA_CHANNEL_7;
    periphConfig.DataConfig.DmaPriority              = ADC_DMA_PRIORITY_LOW;
    periphConfig.DataConfig.IrqPriority              = UT_ADC_PRIO;
    periphConfig.DataConfig.HalfTransferCallback     = Ut_Adc_HalfCallback;
    periphConfig.DataConfig.TransferCompleteCallback = Ut_Adc_CompleteCallback;
    periphConfig.DataConfig.ErrorCallback            = Ut_Adc_ErrorCallback;
    periphConfig.DataConfig.InjCompleteCallback      = ADC_NULL_PTR;

    return ( periphConfig );
}


/**
 * \brief Initializes ADC1 with HW model and ignored RCC / GPIO / NVIC calls.
 *
 * \param periphConfig [in]: Peripheral configuration
 */
static void Ut_Adc_PeriphInit( adc_PeriphConfig_t * const periphConfig )
{
    Ut_Adc_Ignore_PeriphMocks();
    Ut_Adc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( periphConfig ) );
}


/**
 * \brief Presets enabled and ready ADC1 (regulator on).
 */
static void Ut_Adc_Set_Enabled( void )
{
    UT_ADC_REG->CR  = ADC_CR_ADVREGEN | ADC_CR_ADEN;
    UT_ADC_REG->ISR = ADC_ISR_ADRDY;
}


/**
 * \brief Calls the captured ADC ISR with given ISR register flags.
 *
 * \param isrFlags [in]: Value of the ISR register
 */
static void Ut_Adc_Call_Isr( uint32_t isrFlags )
{
    TEST_ASSERT_NOT_NULL_MESSAGE( utAdc_Isr, "ADC ISR not registered" );

    UT_ADC_REG->ISR = isrFlags;
    utAdc_Isr();
}


/** \brief Half transfer callback */
static void Ut_Adc_HalfCallback( void )
{
    utAdc_HalfCnt++;
}


/** \brief Transfer complete callback */
static void Ut_Adc_CompleteCallback( void )
{
    utAdc_CompleteCnt++;
}


/** \brief Injected sequence complete callback */
static void Ut_Adc_InjCallback( void )
{
    utAdc_InjCnt++;
}


/**
 * \brief Transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void Ut_Adc_ErrorCallback( adc_ErrorId_t errorId )
{
    utAdc_LastError = errorId;
    utAdc_ErrorCnt++;
}


/**
 * \brief Installs the GPDMA stubs of a DMA test and clears the records.
 */
static void Ut_Adc_Setup_DmaMocks( void )
{
    (void)memset( utAdc_DmaConfig, 0, sizeof( utAdc_DmaConfig ) );
    (void)memset( utAdc_DmaXferConfig, 0, sizeof( utAdc_DmaXferConfig ) );
    (void)memset( utAdc_DmaChannel, 0, sizeof( utAdc_DmaChannel ) );

    utAdc_DmaInitCnt       = 0u;
    utAdc_DmaDefaultState  = GPDMA_REQUEST_OK;
    utAdc_DmaInitState     = GPDMA_REQUEST_OK;
    utAdc_DmaActiveState   = GPDMA_REQUEST_OK;
    utAdc_DmaInactiveState = GPDMA_REQUEST_OK;

    Gpdma_Get_DefaultConfig_StubWithCallback( Ut_Adc_DmaDefaultConfigStub );
    Gpdma_Init_StubWithCallback( Ut_Adc_DmaInitStub );
    Gpdma_Set_ChannelActive_StubWithCallback( Ut_Adc_DmaActiveStub );
    Gpdma_Set_ChannelInactive_StubWithCallback( Ut_Adc_DmaInactiveStub );
    Gpdma_Set_InterruptActive_StubWithCallback( Ut_Adc_DmaIrqOnStub );
    Gpdma_Set_InterruptInactive_StubWithCallback( Ut_Adc_DmaIrqOffStub );
    Gpdma_Set_Priority_StubWithCallback( Ut_Adc_DmaPrioStub );
    Gpdma_Set_HalfTransferIsrHandler_StubWithCallback( Ut_Adc_DmaHalfIsrStub );
    Gpdma_Set_HalfTransferIrqActive_StubWithCallback( Ut_Adc_DmaHalfOnStub );
    Gpdma_Set_HalfTransferIrqInactive_StubWithCallback( Ut_Adc_DmaHalfOffStub );
    Gpdma_Set_BlockSize_StubWithCallback( Ut_Adc_DmaBlockSizeStub );
    Gpdma_Set_DestinationAddr_StubWithCallback( Ut_Adc_DmaDstAddrStub );
}


/**
 * \brief Returns ADC1 configuration in DMA mode (one shot buffer of \ref UT_ADC_DMA_SAMPLES samples).
 *        Every call selects another GPDMA channel than the previous call (the module keeps its
 *        channel ownership).
 */
static adc_PeriphConfig_t Ut_Adc_Get_DmaPeriphConfig( void )
{
    adc_PeriphConfig_t periphConfig = Ut_Adc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_DMA_SAMPLES );

    periphConfig.DataConfig.DmaChannelId = (adc_DmaChannelId_t)( utAdc_DmaChannelSel % (uint32_t)ADC_DMA_CHANNEL_CNT );
    periphConfig.DataConfig.DmaPriority  = ADC_DMA_PRIORITY_MEDIUM;

    utAdc_DmaChannelSel++;

    return ( periphConfig );
}


/**
 * \brief Returns record of the calls of the GPDMA channel of a data configuration.
 *
 * \param dataConfig [in]: Data transfer configuration with the DMA identifications
 */
static utAdc_DmaChannel_t * Ut_Adc_Get_DmaChannel( const adc_DataConfig_t * const dataConfig )
{
    TEST_ASSERT_LESS_THAN_UINT32( GPDMA_PERIPH_CNT, (uint32_t)dataConfig->DmaPeriphId );
    TEST_ASSERT_LESS_THAN_UINT32( UT_ADC_DMA_CHANNELS, (uint32_t)dataConfig->DmaChannelId );

    return ( &utAdc_DmaChannel[ dataConfig->DmaPeriphId ][ dataConfig->DmaChannelId ] );
}


/** \brief Gpdma_Get_DefaultConfig() stub - returns \ref utAdc_DmaDefaultState */
static gpdma_RequestState_t Ut_Adc_DmaDefaultConfigStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( configStruct );

    return ( utAdc_DmaDefaultState );
}


/** \brief Gpdma_Init() stub - stores the configuration */
static gpdma_RequestState_t Ut_Adc_DmaInitStub( gpdma_ConfigStruct_t * const configStruct, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( configStruct );
    TEST_ASSERT_NOT_NULL( configStruct->TransferConfig );

    if( UT_ADC_DMA_CFG_CNT > utAdc_DmaInitCnt )
    {
        utAdc_DmaConfig[ utAdc_DmaInitCnt ]     = *configStruct;
        utAdc_DmaXferConfig[ utAdc_DmaInitCnt ] = *configStruct->TransferConfig;
    }
    else
    {
        /* Record buffer full */
    }

    utAdc_DmaInitCnt++;

    return ( utAdc_DmaInitState );
}


/** \brief Gpdma_Set_ChannelActive() stub - returns \ref utAdc_DmaActiveState */
static gpdma_RequestState_t Ut_Adc_DmaActiveStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].ActiveCnt++;
    return ( utAdc_DmaActiveState );
}


/** \brief Gpdma_Set_ChannelInactive() stub - returns \ref utAdc_DmaInactiveState */
static gpdma_RequestState_t Ut_Adc_DmaInactiveStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].InactiveCnt++;
    return ( utAdc_DmaInactiveState );
}


/** \brief Gpdma_Set_InterruptActive() stub */
static gpdma_RequestState_t Ut_Adc_DmaIrqOnStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].IrqOnCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_InterruptInactive() stub */
static gpdma_RequestState_t Ut_Adc_DmaIrqOffStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].IrqOffCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_Priority() stub */
static gpdma_RequestState_t Ut_Adc_DmaPrioStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_Priority_t channelPrio, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].PrioCnt++;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].Prio = channelPrio;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_HalfTransferIsrHandler() stub */
static gpdma_RequestState_t Ut_Adc_DmaHalfIsrStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_IsrCallback_t * const irqHandler, int callCnt )
{
    (void)callCnt;
    (void)irqHandler;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].HalfIsrCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_HalfTransferIrqActive() stub */
static gpdma_RequestState_t Ut_Adc_DmaHalfOnStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].HalfOnCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_HalfTransferIrqInactive() stub */
static gpdma_RequestState_t Ut_Adc_DmaHalfOffStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].HalfOffCnt++;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_BlockSize() stub */
static gpdma_RequestState_t Ut_Adc_DmaBlockSizeStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_BlockSize_t blockSize, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].BlockSize = blockSize;
    return ( GPDMA_REQUEST_OK );
}


/** \brief Gpdma_Set_DestinationAddr() stub */
static gpdma_RequestState_t Ut_Adc_DmaDstAddrStub( gpdma_PeriphId_t dmaBus, gpdma_ChannelId_t dmaChannel, gpdma_DstAddr_t destAddr, int callCnt )
{
    (void)callCnt;
    utAdc_DmaChannel[ dmaBus ][ dmaChannel ].DstAddr = destAddr;
    return ( GPDMA_REQUEST_OK );
}
