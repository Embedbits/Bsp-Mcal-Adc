/**
 * \author Mr.Nobody
 * \file Test_Adc.c
 * \ingroup Adc
 * \brief Unit tests of Analog-to-Digital Converter (ADC) module (STM32C0).
 *
 * Adc.c, Adc_Isr.c, Adc_Poll.c and Adc_Dma.c are compiled unchanged with real
 * LL drivers. ADC registers are emulated by RegMem, RCC, NVIC, GPIO and DMA
 * modules are mocked by CMock. ADC ISR registered in NVIC and DMA handlers
 * registered by Dma_Init() are captured by stubs and called directly.
 *
 * Sequences where the ADC reacts on a CR write (calibration end, disable, stop
 * of conversion, ready flag) are emulated by the HW model (UtAdc_HwModel, called
 * by RegMem after every register store). The model can additionally ignore
 * ADEN writes after the calibration and emulate a channel configuration that
 * never gets ready (CCRDY kept cleared). Tests without the model check register
 * values only.
 *
 * Tests use channels available on all STM32C0 lines: pins PA0 - PA14 and the
 * internal channels 9 (temperature sensor), 10 (VREFINT), 15 (VDDA) and 16
 * (VSSA). Pin channels 17 - 22 (PB0 - PB12) do not exist on STM32C011, their
 * tests check the rejection there.
 *
 * \note Emulated registers are plain memory - ISR flags are not cleared by
 *       data register reads and write-1-to-clear writes leave the written
 *       value in the register. Tests preset the flags handled by the module
 *       before each step. CCRDY is set by the module itself (write of the
 *       flag to ISR before the channel selection), ADRDY is kept set by the
 *       HW model while ADEN = 1 (other ISR writes would erase it).
 *
 * \note Clock source, channel inputs, sampling time registers and data
 *       handling are kept in static module context - setUp() releases them
 *       (Adc_Deinit and clock source SYSCLK with ignored mocks) and
 *       re-initializes the mocks.
 */

/* ============================= INCLUDES =================================== */
#include <string.h>                         /* memset                         */
#include <stdint.h>                         /* Register addresses (uintptr_t) */
#include "unity.h"                          /* Unity testing framework        */
#include "UtCommon.h"                       /* Common test helpers            */
#include "RegMem.h"                         /* Register memory emulation      */
#include "CmsisHost.h"                      /* Core intrinsics emulation      */
#include "Adc_Port.h"                       /* Module under test              */
#include "Adc.h"                            /* Module private interface       */
#include "Adc_Dma.h"                        /* DMA data transfer handler      */
#include "Adc_Isr.h"                        /* ISR data transfer handler      */
#include "Adc_Poll.h"                       /* Polling data transfer handler  */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "MockDma_Port.h"                   /* DMA module mock                */
#include "Stm32_adc.h"                      /* ADC registers definition       */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 UtAdc_HwModel               ( void );
static void                 UtAdc_Set_ModelActive       ( void );
static rcc_RequestState_t   UtAdc_RccGetClkStub         ( rcc_PeriphId_t periphId,
                                                          rcc_FreqHz_t * const periphClk,
                                                          int callCnt );
static rcc_RequestState_t   UtAdc_RccGetBusClkStub      ( rcc_ClkBusId_t clkBusId,
                                                          rcc_FreqHz_t * const clkBusFreq,
                                                          int callCnt );
static rcc_RequestState_t   UtAdc_RccGetBusDivStub      ( rcc_ClkBusId_t clkBusId,
                                                          rcc_ClkBusDiv_t * const clkBusDivider,
                                                          int callCnt );
static gpio_RequestState_t  UtAdc_GpioInitStub          ( gpio_Config_t *gpioConfig, int callCnt );
static nvic_RequestState_t  UtAdc_NvicSetHandlerStub    ( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt );
static nvic_RequestState_t  UtAdc_NvicSetPrioStub       ( nvic_PeriphIrqList_t irqId,
                                                          nvic_IrqPrio_t irqPrio,
                                                          int callCnt );
static nvic_RequestState_t  UtAdc_NvicSetInactiveStub   ( nvic_PeriphIrqList_t irqId, int callCnt );
static dma_RequestState_t   UtAdc_DmaDefaultStub        ( dma_ConfigStruct_t * const dmaConfig, int callCnt );
static dma_RequestState_t   UtAdc_DmaInitStub           ( dma_ConfigStruct_t * const dmaConfig, int callCnt );
static dma_RequestState_t   UtAdc_DmaIrqOffStub         ( dma_PeriphId_t dmaBus,
                                                          dma_ChannelId_t dmaChannel,
                                                          int callCnt );
static void                 UtAdc_Set_RccStubs          ( void );
static void                 UtAdc_Ignore_PeriphMocks    ( void );
static void                 UtAdc_Reset_Mocks           ( void );
static void                 UtAdc_Release               ( void );
static adc_PeriphConfig_t   UtAdc_Get_PeriphConfig      ( adc_TransferMode_t xferMode, adc_BufferSize_t bufferSize );
static void                 UtAdc_Set_Rank              ( adc_PeriphConfig_t * const periphConfig,
                                                          adc_RegSequenceId_t rankId,
                                                          adc_ChannelId_t channelId,
                                                          adc_ChannelInput_t channelInput,
                                                          adc_ChannelSampling_t channelSampling );
static void                 UtAdc_PeriphInit            ( adc_PeriphConfig_t * const periphConfig );
static void                 UtAdc_Set_Enabled           ( void );
static void                 UtAdc_Call_Isr              ( uint32_t isrFlags );
static void                 UtAdc_Assert_RegsUntouched  ( void );

static void                 UtAdc_HalfCallback          ( void );
static void                 UtAdc_CompleteCallback      ( void );
static void                 UtAdc_ErrorCallback         ( adc_ErrorId_t errorId );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** ADC peripheral under test, its registers, common registers and interrupt line */
#define UT_ADC_PERIPH                       ( ADC_PERIPH_1 )
#define UT_ADC_REG                          ( ADC1 )
#define UT_ADC_COMMON                       ( ADC1_COMMON )
#define UT_ADC_NVIC                         ( NVIC_PERIPH_IRQ_ADC1 )

/** Clock frequencies returned by the RCC stubs */
#define UT_ADC_SYSCLK_HZ                    ( 24000000u )
#define UT_ADC_SYSCLK_FAST_HZ               ( 48000000u )
#define UT_ADC_HSIKER_HZ                    ( 48000000u )
#define UT_ADC_HCLK_HZ                      ( 24000000u )
#define UT_ADC_PCLK_HZ                      ( 24000000u )

/** Internal channels of the STM32C0 ADC */
#define UT_ADC_TEMP_CHANNEL                 ( ADC_CHANNEL_9 )
#define UT_ADC_VREF_CHANNEL                 ( ADC_CHANNEL_10 )
#define UT_ADC_VDDA_CHANNEL                 ( ADC_CHANNEL_15 )
#define UT_ADC_VSSA_CHANNEL                 ( ADC_CHANNEL_16 )

/** Pin channels and their pins on all STM32C0 lines */
#define UT_ADC_PIN_CHANNEL                  ( ADC_CHANNEL_0 )
#define UT_ADC_PIN_CHANNEL_2                ( ADC_CHANNEL_1 )
#define UT_ADC_PIN_CHANNEL_3                ( ADC_CHANNEL_2 )
#define UT_ADC_SWD_CHANNEL                  ( ADC_CHANNEL_13 )

/** Interrupt priority of the data transfer */
#define UT_ADC_PRIO                         ( 3u )

/** Data buffer size and used counts of samples */
#define UT_ADC_BUF_SIZE                     ( 8u )
#define UT_ADC_ONE_SHOT_CNT                 ( 4u )
#define UT_ADC_HALF_IDX                     ( 1u )
#define UT_ADC_LAST_IDX                     ( 3u )
#define UT_ADC_CIRC_CNT                     ( 2u )
#define UT_ADC_CIRC_SAMPLES                 ( 3u )
#define UT_ADC_CIRC_HALF_CNT                ( 2u )

/** Conversion data patterns */
#define UT_ADC_DATA_BASE                    ( 0x100u )
#define UT_ADC_DATA_PATTERN                 ( 0x0ABCu )

/** Count of captured GPIO configurations (longest tested sequence) */
#define UT_ADC_GPIO_CAPTURE_CNT             ( 9u )

/** Sequence lengths of the tests */
#define UT_ADC_TWO_RANKS                    ( 2u )
#define UT_ADC_THREE_RANKS                  ( 3u )
#define UT_ADC_EIGHT_RANKS                  ( 8u )
#define UT_ADC_NINE_RANKS                   ( 9u )

/** ADC_CR bits handled by the HW model and enable / regulator bits */
#define UT_ADC_CR_STATE_BITS                ( ADC_CR_ADEN | ADC_CR_ADVREGEN | ADC_CR_ADSTART | ADC_CR_ADCAL )

/** ADC_CFGR1 field groups */
#define UT_ADC_CFGR1_DMA_BITS               ( ADC_CFGR1_DMAEN | ADC_CFGR1_DMACFG )
#define UT_ADC_CFGR1_TRIG_BITS              ( ADC_CFGR1_EXTSEL | ADC_CFGR1_EXTEN )
#define UT_ADC_CFGR1_MODE_BITS              ( ADC_CFGR1_CONT | ADC_CFGR1_DISCEN )
#define UT_ADC_CFGR1_SEQ_BITS               ( ADC_CFGR1_CHSELRMOD | ADC_CFGR1_SCANDIR )
#define UT_ADC_CFGR1_AWD1_BITS              ( ADC_CFGR1_AWD1CH | ADC_CFGR1_AWD1SGL | ADC_CFGR1_AWD1EN )
#define UT_ADC_CFGR1_INIT_BITS              ( ADC_CFGR1_RES | UT_ADC_CFGR1_TRIG_BITS | UT_ADC_CFGR1_MODE_BITS | \
                                              ADC_CFGR1_OVRMOD | UT_ADC_CFGR1_SEQ_BITS | UT_ADC_CFGR1_DMA_BITS )

/** ADC_CCR internal path bits */
#define UT_ADC_CCR_PATH_BITS                ( ADC_CCR_VREFEN | ADC_CCR_TSEN )

/** Reserved ADC_CCR PRESC value (0b1100) */
#define UT_ADC_CCR_PRESC_RESERVED           ( ADC_CCR_PRESC_3 | ADC_CCR_PRESC_2 )

/** Reserved EXTSEL value 5 with rising edge */
#define UT_ADC_CFGR1_EXTSEL_RESERVED        ( ADC_CFGR1_EXTSEL_2 | ADC_CFGR1_EXTSEL_0 | ADC_CFGR1_EXTEN_0 )

/** EXTSEL value 2 (TIM2 TRGO, reserved on STM32C011 / C031) with rising edge */
#define UT_ADC_CFGR1_EXTSEL_TIM2            ( ADC_CFGR1_EXTSEL_1 | ADC_CFGR1_EXTEN_0 )

/** Analog watch-dog thresholds (12 bit and 8 bit resolution) */
#define UT_ADC_AWD_LOW_12BIT                ( 0x100u )
#define UT_ADC_AWD_HIGH_12BIT               ( 0xE00u )
#define UT_ADC_AWD_LOW_8BIT                 ( 0x10u )
#define UT_ADC_AWD_HIGH_8BIT                ( 0xF0u )
#define UT_ADC_AWD_OVER_8BIT                ( 0x100u )
#define UT_ADC_AWD_SHIFT_8BIT               ( 4u )

/** Analog watch-dog channel set with a bit above channel 22 */
#define UT_ADC_AWD_MASK_INVALID             ( (adc_AwdChannelMask_t)( ADC_AWD_CHANNEL_MASK_22 << 1u ) )

/* =============================== MACROS =================================== */

/** Shift of the rank field SQx of ADC_CHSELR (fully configurable sequencer) */
#define UT_ADC_SQ_SHIFT( rankId )               ( (uint32_t)(rankId) * ADC_CHSELR_SQ2_Pos )

/** Rank field SQx of ADC_CHSELR holding a channel */
#define UT_ADC_SQ_RANK( rankId, channelId )     ( (uint32_t)(channelId) << UT_ADC_SQ_SHIFT( rankId ) )

/** Rank fields from SQx up to SQ8 holding the end of sequence code 0xF */
#define UT_ADC_SQ_END( rankId )                 ( (uint32_t)( ADC_CHSELR_SQ_ALL << UT_ADC_SQ_SHIFT( rankId ) ) )

/** Channel bit of the channel bitmap (ADC_CHSELR, AWDxCR) */
#define UT_ADC_CHANNEL_BIT( channelId )         ( 1uL << (uint32_t)(channelId) )

/** SMPSELx bit of a channel in ADC_SMPR */
#define UT_ADC_SMPSEL_BIT( channelId )          ( 1uL << ( ADC_SMPR_SMPSEL0_Pos + (uint32_t)(channelId) ) )

/** SMP2 field value of ADC_SMPR */
#define UT_ADC_SMP2( smprReg )                  ( ( (smprReg) & ADC_SMPR_SMP2 ) >> ADC_SMPR_SMP2_Pos )

/** AWDxTR value of thresholds (high in HTx, low in LTx) */
#define UT_ADC_AWD_TR( high, low )              ( ( (uint32_t)(high) << ADC_AWD1TR_HT1_Pos ) | (uint32_t)(low) )

/** AWD1 monitoring of one regular channel (AWD1CH, AWD1SGL, AWD1EN) */
#define UT_ADC_AWD1_SINGLE( channelId )         ( ( (uint32_t)(channelId) << ADC_CFGR1_AWD1CH_Pos ) | \
                                                  ADC_CFGR1_AWD1SGL | ADC_CFGR1_AWD1EN )

/* ========================== LOCAL VARIABLES =============================== */

/** adc_Resolution_t -> ADC_CFGR1 RES value */
static const uint32_t           utAdc_ResolutionReg[ ADC_RESOLUTION_CNT ] =
{
    LL_ADC_RESOLUTION_12B,
    LL_ADC_RESOLUTION_10B,
    LL_ADC_RESOLUTION_8B,
    LL_ADC_RESOLUTION_6B,
};

/** adc_ChannelSampling_t -> SMP1 / SMP2 field value */
static const uint32_t           utAdc_SamplingReg[ ADC_CHANNEL_SAMPLING_CNT ] =
{
    LL_ADC_SAMPLINGTIME_1CYCLE_5,
    LL_ADC_SAMPLINGTIME_3CYCLES_5,
    LL_ADC_SAMPLINGTIME_7CYCLES_5,
    LL_ADC_SAMPLINGTIME_12CYCLES_5,
    LL_ADC_SAMPLINGTIME_19CYCLES_5,
    LL_ADC_SAMPLINGTIME_39CYCLES_5,
    LL_ADC_SAMPLINGTIME_79CYCLES_5,
    LL_ADC_SAMPLINGTIME_160CYCLES_5,
};

/** adc_FlagId_t -> ADC_ISR bit */
static const uint32_t           utAdc_FlagReg[ ADC_FLAG_CNT ] =
{
    ADC_ISR_EOC,
    ADC_ISR_EOS,
    ADC_ISR_OVR,
    ADC_ISR_AWD1,
    ADC_ISR_AWD2,
    ADC_ISR_AWD3,
};

/** Count of disable requests (ADDIS) served by the HW model */
static volatile uint32_t        utAdc_ModelDisableCnt;

/** DMAEN / DMACFG bits of ADC_CFGR1 seen by the HW model at the calibration start */
static volatile uint32_t        utAdc_ModelDmaAtCal;

/** Count of ADEN writes ignored by the HW model */
static volatile uint32_t        utAdc_ModelAdenIgnoreCnt;

/** HW model keeps CCRDY cleared (channel configuration never ready) */
static volatile uint32_t        utAdc_ModelCcrdyBlock;

/** Frequencies returned by the RCC stubs (SYSCLK kernel clock, HCLK) and bus dividers */
static rcc_FreqHz_t             utAdc_SysclkHz;
static rcc_FreqHz_t             utAdc_HclkHz;
static rcc_ClkBusDiv_t          utAdc_AhbDiv;
static rcc_ClkBusDiv_t          utAdc_ApbDiv;

/** ISR registered in NVIC for the ADC, its line, priority and count of line deactivations */
static nvic_IsrCallback_t       utAdc_Isr;
static nvic_PeriphIrqList_t     utAdc_IsrIrqId;
static nvic_IrqPrio_t           utAdc_IsrPrio;
static uint32_t                 utAdc_NvicInactiveCnt;

/** GPIO configurations of the Gpio_Init calls and count of calls */
static gpio_Config_t            utAdc_GpioConfig[ UT_ADC_GPIO_CAPTURE_CNT ];
static uint32_t                 utAdc_GpioInitCnt;

/** DMA configuration captured by Dma_Init stub, count of Dma_Init / Dma_Set_InterruptInactive calls */
static dma_ConfigStruct_t       utAdc_DmaConfig;
static uint32_t                 utAdc_DmaInitCnt;
static uint32_t                 utAdc_DmaIrqOffCnt;

/** Conversion data buffer */
static adc_Data_t               utAdc_Buffer[ UT_ADC_BUF_SIZE ];

/** Counts of callback calls */
static uint32_t                 utAdc_HalfCnt;
static uint32_t                 utAdc_CompleteCnt;
static uint32_t                 utAdc_ErrorCnt;

/** Parameter of the last error callback */
static adc_ErrorId_t            utAdc_LastError;

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    /* Stops HW model of previous test and clears registers */
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

    utAdc_ModelDisableCnt    = 0u;
    utAdc_ModelDmaAtCal      = UT_ADC_CFGR1_DMA_BITS;
    utAdc_ModelAdenIgnoreCnt = 0u;
    utAdc_ModelCcrdyBlock    = 0u;

    UtAdc_Release();

    utAdc_Isr             = ADC_NULL_PTR;
    utAdc_IsrIrqId        = NVIC_PERIPH_IRQ_SIZE;
    utAdc_IsrPrio         = 0u;
    utAdc_NvicInactiveCnt = 0u;
    utAdc_GpioInitCnt     = 0u;
    utAdc_DmaInitCnt      = 0u;
    utAdc_DmaIrqOffCnt    = 0u;
    utAdc_HalfCnt         = 0u;
    utAdc_CompleteCnt     = 0u;
    utAdc_ErrorCnt        = 0u;
    utAdc_LastError       = ADC_ERROR_CNT;

    (void)memset( &utAdc_DmaConfig, 0, sizeof( utAdc_DmaConfig ) );
    (void)memset( utAdc_GpioConfig, 0, sizeof( utAdc_GpioConfig ) );
    (void)memset( utAdc_Buffer, 0, sizeof( utAdc_Buffer ) );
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
 * - No other module is called (strict mocks without expectations), no register is written.
 */
void Ut_Adc_Init_NullConfig_ReturnsError( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( ADC_NULL_PTR ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Adc_Init() rejects an invalid clock configuration before the clock source is selected.
 *
 * \details
 * 1. HSIKER (48 MHz) without divider - ADC clock above 35 MHz.
 * 2. PCLK with divider 6 - synchronous clock mode supports dividers 1 / 2 / 4 only.
 * 3. Invalid clock source ADC_CLK_SRC_CNT.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - RCC clock source is not changed (no Rcc_Set_PeriphActive / Inactive call), clock source stays
 *   SYSCLK, no register is written.
 */
void Ut_Adc_Init_InvalidClock_ReturnsErrorWithoutClockSelection( void )
{
    adc_Config_t config = { 0 };
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;

    UtAdc_Set_RccStubs();

    config.ClockSource  = ADC_CLK_SRC_HSIKER;
    config.ClockDivider = ADC_CLK_DIV_1;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    config.ClockSource  = ADC_CLK_SRC_PCLK;
    config.ClockDivider = ADC_CLK_DIV_6;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    config.ClockSource  = ADC_CLK_SRC_CNT;
    config.ClockDivider = ADC_CLK_DIV_2;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_SYSCLK, clkSrc );
    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Adc_Init() without used peripheral configures the clock only.
 *
 * \details Initializes with HSIKER (48 MHz) / 2 and RegChannelsCnt = 0.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - SYSCLK kernel clock released, HSIKER kernel clock activated (strict order).
 * - ADC_CCR PRESC = divider 2, CKMODE = asynchronous, ADC not enabled.
 */
void Ut_Adc_Init_NoPeripheralUsed_ClockConfiguredOnly( void )
{
    adc_Config_t config = { 0 };

    UtAdc_Set_RccStubs();
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HSIKER, RCC_REQUEST_OK );

    config.ClockSource  = ADC_CLK_SRC_HSIKER;
    config.ClockDivider = ADC_CLK_DIV_2;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV2, UT_ADC_COMMON->CCR & ADC_CCR_PRESC );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
}


/**
 * \brief   Adc_Init() rejects a used configuration slot with a wrong peripheral identification.
 *
 * \details PeriphConfig[ ADC_PERIPH_1 ] holds a valid configuration with PeriphId = ADC_PERIPH_CNT.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - The peripheral is not configured: no GPIO call, ADC_CR / ADC_CFGR1 / ADC_CHSELR stay 0.
 */
void Ut_Adc_Init_PeripheralIdMismatch_ReturnsError( void )
{
    adc_Config_t config = { 0 };

    config.ClockSource  = ADC_CLK_SRC_SYSCLK;
    config.ClockDivider = ADC_CLK_DIV_1;
    config.PeriphConfig[ ADC_PERIPH_1 ] = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    config.PeriphConfig[ ADC_PERIPH_1 ].PeriphId = ADC_PERIPH_CNT;

    UtAdc_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_Init() initializes the clock and the used peripheral.
 *
 * \details Initializes SYSCLK / 1 (24 MHz) and ADC1 with one VREFINT channel (POLL mode) with
 *          the HW model.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADC enabled with regulator on, VREFINT path enabled.
 */
void Ut_Adc_Init_VrefPeripheral_PeripheralEnabled( void )
{
    adc_Config_t config = { 0 };

    config.ClockSource  = ADC_CLK_SRC_SYSCLK;
    config.ClockDivider = ADC_CLK_DIV_1;
    config.PeriphConfig[ ADC_PERIPH_1 ] = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    UtAdc_Ignore_PeriphMocks();
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADVREGEN, UT_ADC_REG->CR & UT_ADC_CR_STATE_BITS );
    TEST_ASSERT_EQUAL_HEX32( ADC_CCR_VREFEN, UT_ADC_COMMON->CCR & UT_ADC_CCR_PATH_BITS );
}


/**
 * \brief   Adc_Init() returns all used peripherals to the disabled state when one fails.
 *
 * \details Initializes ADC1 without the HW model - the calibration never ends.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - ADC disabled, regulator off (ADC_CR = 0), data transfer not initialized.
 */
void Ut_Adc_Init_PeripheralFails_PeripheralDeinitialized( void )
{
    adc_Config_t     config     = { 0 };
    adc_DataConfig_t dataConfig = { 0 };

    config.ClockSource  = ADC_CLK_SRC_SYSCLK;
    config.ClockDivider = ADC_CLK_DIV_1;
    config.PeriphConfig[ ADC_PERIPH_1 ] = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    UtAdc_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
}

/* ========================== CLOCK CONFIGURATION =========================== */

/**
 * \brief   Adc_Set_ClockSource() releases the active RCC kernel clock and activates the new one.
 *
 * \details
 * 1. Changes SYSCLK (reset state) to HSIKER.
 * 2. Changes HSIKER to PCLK (synchronous mode, clock enable through the SYSCLK kernel clock).
 * 3. Changes PCLK to SYSCLK (same RCC kernel clock).
 * 4. Changes SYSCLK to HSIKER with failing RCC activation.
 * 5. Changes SYSCLK to HSIKER with failing RCC release.
 * 6. Calls Adc_Get_ClockSource() with ADC_NULL_PTR pointer.
 *
 * \note    Regression of the STM32H5 module bug AB#1043 (previous source never released, RCC
 *          changes the multiplexer of a released clock only).
 *
 * \par Expected results
 * 1. - 3. ADC_REQUEST_OK, RCC calls in strict order (3. activation only), read back source is the new one.
 * 4. - 5. ADC_REQUEST_ERROR, read back source stays SYSCLK (5. no activation).
 * 6. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_ClockSource_RccSwitchedAndShadowUpdated( void )
{
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;

    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HSIKER, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_HSIKER, clkSrc );

    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_HSIKER, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_PCLK ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_PCLK, clkSrc );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_SYSCLK ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_SYSCLK, clkSrc );

    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HSIKER, RCC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_SYSCLK, clkSrc );

    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( ADC_CLK_SRC_SYSCLK, clkSrc );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ClockSource( ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Set_ClockSource() rejects an invalid source and an active ADC.
 *
 * \details
 * 1. Sets invalid clock source ADC_CLK_SRC_CNT.
 * 2. Presets ADEN (ADC enabled), ADCAL (calibration ongoing) and ADDIS (disable ongoing) one
 *    after the other and sets the HSIKER clock source.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - RCC is not called (no expectation on RCC mock).
 */
void Ut_Adc_Set_ClockSource_InvalidOrEnabled_ReturnsErrorWithoutRcc( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_CNT ) );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );

    UT_ADC_REG->CR = ADC_CR_ADCAL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );

    UT_ADC_REG->CR = ADC_CR_ADDIS;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );
}


/**
 * \brief   Adc_Set_ClockDivider() in asynchronous clock mode writes ADC_CCR PRESC and checks the
 *          ADC clock range.
 *
 * \details
 * 1. SYSCLK (24 MHz): sets every divider 1 - 128 and reads it back.
 * 2. SYSCLK: sets divider 256 (93.75 kHz, below 140 kHz).
 * 3. Selects HSIKER (48 MHz), sets divider 1 (48 MHz, above 35 MHz), then divider 2.
 * 4. Sets invalid divider ADC_CLK_DIV_CNT.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, PRESC holds the divider, CKMODE = asynchronous, read back divider is equal.
 * 2. ADC_REQUEST_ERROR, PRESC keeps divider 128.
 * 3. Divider 1: ADC_REQUEST_ERROR (PRESC kept), divider 2: ADC_REQUEST_OK.
 * 4. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_ClockDivider_Async_PrescalerAndFrequencyLimits( void )
{
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    UtAdc_Set_RccStubs();

    for( adc_ClkDiv_t divIdx = ADC_CLK_DIV_1; ADC_CLK_DIV_256 > divIdx; divIdx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( divIdx ) );
        TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
        TEST_ASSERT_EQUAL( divIdx, clkDiv );
    }

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV128, UT_ADC_COMMON->CCR & ADC_CCR_PRESC );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_256 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV128, UT_ADC_COMMON->CCR & ADC_CCR_PRESC );

    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_HSIKER, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_HSIKER ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_1 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV128, UT_ADC_COMMON->CCR & ADC_CCR_PRESC );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( ADC_CLK_DIV_2 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV2, UT_ADC_COMMON->CCR & ADC_CCR_PRESC );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_CNT ) );
}


/**
 * \brief   Adc_Set_ClockDivider() in synchronous clock mode writes CKMODE and checks the bus
 *          prescalers for PCLK / 1.
 *
 * \details Selects PCLK (24 MHz), presets ADC_CCR PRESC = divider 4, then sets:
 * 1. Dividers 2 and 4.
 * 2. Divider 1 with AHB and APB dividers 1.
 * 3. Divider 1 with AHB divider 2.
 * 4. Divider 1 with AHB divider 1 and APB divider 2.
 * 5. Divider 6 (not available in synchronous mode).
 *
 * \par Expected results
 * 1. - 2. ADC_REQUEST_OK, CKMODE = PCLK / 2, PCLK / 4, PCLK / 1, read back divider is equal.
 * 3. - 5. ADC_REQUEST_ERROR, CKMODE keeps PCLK / 1.
 * - ADC_CCR PRESC is never written.
 */
void Ut_Adc_Set_ClockDivider_Sync_CkModeAndBusPrescalers( void )
{
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    UtAdc_Set_RccStubs();
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_ADC_SYSCLK, RCC_REQUEST_OK );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockSource( ADC_CLK_SRC_PCLK ) );

    UT_ADC_COMMON->CCR = LL_ADC_CLOCK_ASYNC_DIV4;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( ADC_CLK_DIV_2 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_SYNC_PCLK_DIV2, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_2, clkDiv );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( ADC_CLK_DIV_4 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_SYNC_PCLK_DIV4, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_4, clkDiv );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_ClockDivider( ADC_CLK_DIV_1 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_SYNC_PCLK_DIV1, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_1, clkDiv );

    utAdc_AhbDiv = (rcc_ClkBusDiv_t)RCC_AHB_DIVIDER_2;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_1 ) );

    utAdc_AhbDiv = (rcc_ClkBusDiv_t)RCC_AHB_DIVIDER_1;
    utAdc_ApbDiv = (rcc_ClkBusDiv_t)RCC_APB_DIVIDER_2;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_1 ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_6 ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_SYNC_PCLK_DIV1, UT_ADC_REG->CFGR2 & ADC_CFGR2_CKMODE );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_CLOCK_ASYNC_DIV4, UT_ADC_COMMON->CCR );
}


/**
 * \brief   Adc_Set_ClockDivider() rejects the change while the ADC is enabled.
 *
 * \details Presets ADEN and sets divider 2.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned, ADC_CCR and ADC_CFGR2 are not written.
 */
void Ut_Adc_Set_ClockDivider_PeripheralEnabled_ReturnsErrorWithoutWrite( void )
{
    UtAdc_Set_RccStubs();

    UT_ADC_REG->CR = ADC_CR_ADEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_ClockDivider( ADC_CLK_DIV_2 ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_COMMON->CCR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR2 );
}


/**
 * \brief   Adc_Get_ClockDivider() decodes CKMODE first and rejects a reserved PRESC value.
 *
 * \details
 * 1. Asynchronous mode with reserved PRESC value 0b1100.
 * 2. Synchronous mode PCLK / 4 with the same PRESC value.
 * 3. ADC_NULL_PTR pointer.
 *
 * \par Expected results
 * 1. ADC_REQUEST_ERROR.
 * 2. ADC_REQUEST_OK, divider 4 (PRESC not used).
 * 3. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Get_ClockDivider_ReservedPrescOrNull_ReturnsError( void )
{
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    UT_ADC_COMMON->CCR = UT_ADC_CCR_PRESC_RESERVED;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ClockDivider( &clkDiv ) );

    UT_ADC_REG->CFGR2 = LL_ADC_CLOCK_SYNC_PCLK_DIV4;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( ADC_CLK_DIV_4, clkDiv );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ClockDivider( ADC_NULL_PTR ) );
}

/* ======================= PERIPHERAL INITIALIZATION ======================== */

/**
 * \brief   Adc_PeriphInit() configures the peripheral with one VREFINT channel in POLL mode.
 *
 * \details Initializes ADC1 (SYSCLK 24 MHz, 12 bit, software trigger, single mode, VREFINT on
 *          channel 10 sampled 160.5 cycles, POLL mode without buffer) with the HW model.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADC enabled with regulator on, no conversion started.
 * - ADC_CFGR1: 12 bit, software trigger, single mode, overrun overwrites DR, fully configurable
 *   sequencer, no DMA requests.
 * - ADC_CHSELR: SQ1 = channel 10, SQ2 - SQ8 = end of sequence.
 * - ADC_SMPR: SMP1 = 160.5 cycles selected by channel 10, ADC_CCR VREFEN set, no GPIO call.
 * - Read back functions return the configuration.
 */
void Ut_Adc_PeriphInit_VrefPoll_RegistersConfigured( void )
{
    adc_PeriphConfig_t    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_ChannelInput_t    channelInput = ADC_CHANNEL_INPUT_CNT;
    adc_ChannelSampling_t samplingTime = ADC_CHANNEL_SAMPLING_CNT;
    adc_Resolution_t      resolution   = ADC_RESOLUTION_CNT;
    adc_RegTriggerId_t    triggerSrc   = ADC_REG_TRIGGER_CNT;
    adc_RegTriggerMode_t  triggerMode  = ADC_REG_TRIGGER_MODE_CNT;
    adc_DataConfig_t      dataConfig   = { 0 };

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADVREGEN, UT_ADC_REG->CR & UT_ADC_CR_STATE_BITS );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_OVRMOD | ADC_CFGR1_CHSELRMOD, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_INIT_BITS );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_1, UT_ADC_VREF_CHANNEL ) |
                             UT_ADC_SQ_END( ADC_REG_SEQUENCE_2 ),
                             UT_ADC_REG->CHSELR );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_160CYCLES_5, UT_ADC_REG->SMPR & ADC_SMPR_SMP1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->SMPR & ADC_SMPR_SMPSEL );
    TEST_ASSERT_EQUAL_HEX32( ADC_CCR_VREFEN, UT_ADC_COMMON->CCR & UT_ADC_CCR_PATH_BITS );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_GpioInitCnt );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_VREF, channelInput );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_160_5_CYCLES, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Resolution( UT_ADC_PERIPH, &resolution ) );
    TEST_ASSERT_EQUAL( ADC_RESOLUTION_12BIT, resolution );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_SOFTWARE, triggerSrc );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_SINGLE, triggerMode );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_POLL, dataConfig.TransferMode );
}


/**
 * \brief   Adc_PeriphInit() rejects invalid peripheral parameters before any register access.
 *
 * \details Calls Adc_PeriphInit() with ADC_NULL_PTR pointer and with one invalid item of the default
 *          configuration: PeriphId, Resolution, RegTriggerMode, RegTriggerEdge, RegTriggerId,
 *          RegChannelsCnt 0 and RegChannelsCnt above 23.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - No register is written, no GPIO / NVIC / DMA call (strict mocks).
 */
void Ut_Adc_PeriphInit_InvalidConfig_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    UtAdc_Set_RccStubs();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( ADC_NULL_PTR ) );

    periphConfig.PeriphId = ADC_PERIPH_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig            = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.Resolution = ADC_RESOLUTION_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig                = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig                = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegTriggerEdge = ADC_TRIGGER_EDGE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig              = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegTriggerId = ADC_REG_TRIGGER_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig                = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannelsCnt = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig.RegChannelsCnt = (adc_RegSequenceLen_t)ADC_REG_SEQUENCE_CNT + 1u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Adc_PeriphInit() rejects invalid channels and sequences before any register access.
 *
 * \details Calls Adc_PeriphInit() with one invalid item of the default configuration:
 * 1. ChannelId, ChannelSampling or ChannelInput out of range.
 * 2. Temperature sensor on channel 10, pin input on internal channel 9.
 * 3. VREFINT sampled 79.5 cycles at 24 MHz (3.3 us, below the 4 us minimum).
 * 4. Same channel twice with different sampling times.
 * 5. Three different sampling times (only SMP1 / SMP2 exist).
 * 6. Sequences the sequencer can not convert: channels 16, 0, 15 (channel above 14, order neither
 *    ascending nor descending), nine ranks 0 - 7, 0 and channel 15 in two consecutive ranks.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - No register is written, no GPIO call (strict mocks).
 */
void Ut_Adc_PeriphInit_InvalidChannels_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    UtAdc_Set_RccStubs();

    periphConfig.RegChannels[ ADC_REG_SEQUENCE_1 ].ChannelId = ADC_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ ADC_REG_SEQUENCE_1 ].ChannelSampling = ADC_CHANNEL_SAMPLING_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ ADC_REG_SEQUENCE_1 ].ChannelInput = ADC_CHANNEL_INPUT_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ ADC_REG_SEQUENCE_1 ].ChannelInput = ADC_CHANNEL_INPUT_TEMP;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_TEMP_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannels[ ADC_REG_SEQUENCE_1 ].ChannelSampling = ADC_CHANNEL_SAMPLING_79_5_CYCLES;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Same channel with two sampling times */
    periphConfig                = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    periphConfig.RegChannelsCnt = UT_ADC_TWO_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_3_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Three sampling times */
    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_PIN_CHANNEL_2,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_3_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_PIN_CHANNEL_3,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_7_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Channels 16, 0, 15 - neither configurable nor ascending / descending */
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_VSSA_CHANNEL,
                    ADC_CHANNEL_INPUT_VSSA,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_VDDA_CHANNEL,
                    ADC_CHANNEL_INPUT_VDDA,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Nine ranks 0 - 7, 0 - more than 8 ranks and not ascending */
    periphConfig.RegChannelsCnt = UT_ADC_NINE_RANKS;

    for( adc_RegSequenceId_t rankIdx = ADC_REG_SEQUENCE_1; ADC_REG_SEQUENCE_9 > rankIdx; rankIdx++ )
    {
        UtAdc_Set_Rank( &periphConfig,
                        rankIdx,
                        (adc_ChannelId_t)rankIdx,
                        ADC_CHANNEL_INPUT_PIN_SINGLE,
                        ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    }

    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_9,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    /* Channel 15 repeated in consecutive ranks */
    periphConfig.RegChannelsCnt = UT_ADC_TWO_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_VDDA_CHANNEL,
                    ADC_CHANNEL_INPUT_VDDA,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_VDDA_CHANNEL,
                    ADC_CHANNEL_INPUT_VDDA,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Adc_PeriphInit() rejects an invalid data transfer configuration before any register access.
 *
 * \details Calls Adc_PeriphInit() with one invalid item of DataConfig: TransferMode, BufferMode,
 *          ISR and DMA mode without buffer, buffer of size 0, DMA peripheral, DMA channel and DMA
 *          priority out of range.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 * - No register is written, no GPIO / NVIC / DMA call (strict mocks).
 */
void Ut_Adc_PeriphInit_InvalidData_ReturnsErrorWithoutAccess( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );

    UtAdc_Set_RccStubs();

    periphConfig.DataConfig.TransferMode = ADC_TRANSFER_MODE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );
    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 0u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, 0u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );
    periphConfig.DataConfig.BufferSize = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );
    periphConfig.DataConfig.DmaPeriphId = ADC_DMA_PERIPH_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );
    periphConfig.DataConfig.DmaChannelId = ADC_DMA_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );
    periphConfig.DataConfig.DmaPriority = (adc_DmaPriority_t)DMA_PRIORITY_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Adc_PeriphInit() rejects an enabled ADC without changing it.
 *
 * \details Presets ADEN and ADC_CFGR1 = CONT, initializes the default configuration.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned.
 * - ADC_CR keeps ADEN only (no disable, the peripheral is not deinitialized), ADC_CFGR1 is kept.
 */
void Ut_Adc_PeriphInit_PeripheralEnabled_ReturnsErrorWithoutChange( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    UtAdc_Set_RccStubs();

    UT_ADC_REG->CR    = ADC_CR_ADEN;
    UT_ADC_REG->CFGR1 = ADC_CFGR1_CONT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CONT, UT_ADC_REG->CFGR1 );
}


/**
 * \brief   Adc_PeriphInit() configures the pins of pin channels as analog inputs.
 *
 * \details Initializes the sequence channel 0, channel 11 (pin inputs, 1.5 cycles).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - Gpio_Init called twice: PA0 and channel 11 pin (PC4 on STM32C071 / C091 / C092, PA11 on the
 *   other lines), analog mode without pull.
 * - Fully configurable sequencer: SQ1 = 0, SQ2 = 11, SQ3 - SQ8 = end of sequence.
 */
void Ut_Adc_PeriphInit_PinChannels_GpioAnalogAndConfigurableSequence( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.RegChannelsCnt = UT_ADC_TWO_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    ADC_CHANNEL_11,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_ADC_TWO_RANKS, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PORT_A, utAdc_GpioConfig[ ADC_REG_SEQUENCE_1 ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_0, utAdc_GpioConfig[ ADC_REG_SEQUENCE_1 ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ANALOG, utAdc_GpioConfig[ ADC_REG_SEQUENCE_1 ].PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utAdc_GpioConfig[ ADC_REG_SEQUENCE_1 ].PinPull );
#if defined(STM32C071xx) || \
    defined(STM32C091xx) || \
    defined(STM32C092xx)
    TEST_ASSERT_EQUAL( GPIO_PORT_C, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_4, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PinId );
#else
    TEST_ASSERT_EQUAL( GPIO_PORT_A, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_11, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PinId );
#endif /* STM32C071xx || STM32C091xx || STM32C092xx */
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ANALOG, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PinMode );

    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CHSELRMOD, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_1, UT_ADC_PIN_CHANNEL ) |
                             UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_2, ADC_CHANNEL_11 ) |
                             UT_ADC_SQ_END( ADC_REG_SEQUENCE_3 ),
                             UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_PeriphInit() with pin channels 17 (PB0) and 22 (PB12): bitmap sequence, rejected on
 *          STM32C011.
 *
 * \details Initializes the sequence channel 0, channel 17, channel 22 (pin inputs).
 *
 * \par Expected results
 * - STM32C011 (no PB0 / PB12): ADC_REQUEST_ERROR, no GPIO call, no register written.
 * - Other lines: ADC_REQUEST_OK, PB0 and PB12 analog, not fully configurable sequencer (channels
 *   above 14) with forward scan, ADC_CHSELR = channel bits 0, 17 and 22.
 */
void Ut_Adc_PeriphInit_HighPinChannel_BitmapSequence( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    ADC_CHANNEL_17,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    ADC_CHANNEL_22,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_1_5_CYCLES );

#if defined(STM32C011xx)
    UtAdc_Set_RccStubs();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    UtAdc_Assert_RegsUntouched();
#else
    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_ADC_THREE_RANKS, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PORT_B, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_0, utAdc_GpioConfig[ ADC_REG_SEQUENCE_2 ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PORT_B, utAdc_GpioConfig[ ADC_REG_SEQUENCE_3 ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_12, utAdc_GpioConfig[ ADC_REG_SEQUENCE_3 ].PinId );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CHANNEL_BIT( UT_ADC_PIN_CHANNEL ) |
                             UT_ADC_CHANNEL_BIT( ADC_CHANNEL_17 )     |
                             UT_ADC_CHANNEL_BIT( ADC_CHANNEL_22 ),
                             UT_ADC_REG->CHSELR );
#endif /* STM32C011xx */
}


/**
 * \brief   Adc_PeriphInit() with an external trigger in continuous mode.
 *
 * \details Initializes the default configuration with TIM3 TRGO, falling edge, continuous mode.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADC_CFGR1: EXTSEL = TIM3 TRGO, EXTEN = falling edge, CONT = 1, DISCEN = 0.
 * - Read back trigger source, edge and mode are equal.
 */
void Ut_Adc_PeriphInit_ExternalTriggerContinuous_TriggerConfigured( void )
{
    adc_PeriphConfig_t   periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_RegTriggerId_t   triggerSrc   = ADC_REG_TRIGGER_CNT;
    adc_TriggerEdge_t    triggerEdge  = ADC_TRIGGER_EDGE_CNT;
    adc_RegTriggerMode_t triggerMode  = ADC_REG_TRIGGER_MODE_CNT;

    periphConfig.RegTriggerId   = ADC_REG_TRIGGER_EXT_TIM3_TRGO;
    periphConfig.RegTriggerEdge = ADC_TRIGGER_EDGE_FALLING;
    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_CONTINUOUS;

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( ( LL_ADC_REG_TRIG_EXT_TIM3_TRGO & ADC_CFGR1_EXTSEL ) | ADC_CFGR1_EXTEN_1,
                             UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_TRIG_BITS );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CONT, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_EXT_TIM3_TRGO, triggerSrc );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerEdge( UT_ADC_PERIPH, &triggerEdge ) );
    TEST_ASSERT_EQUAL( ADC_TRIGGER_EDGE_FALLING, triggerEdge );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS, triggerMode );
}


/**
 * \brief   Adc_PeriphInit() in discontinuous mode converts one rank per trigger.
 *
 * \details Initializes the default configuration in ADC_REG_TRIGGER_MODE_DISCONT_1RANK.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned, ADC_CFGR1 DISCEN = 1, CONT = 0, read back mode is equal.
 */
void Ut_Adc_PeriphInit_Discontinuous_DiscenSet( void )
{
    adc_PeriphConfig_t   periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_RegTriggerMode_t triggerMode  = ADC_REG_TRIGGER_MODE_CNT;

    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_DISCONT_1RANK;

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_DISCEN, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_DISCONT_1RANK, triggerMode );
}


/**
 * \brief   Adc_PeriphInit() converts up to 8 ranks of channels 0 - 14 in the given order.
 *
 * \details Initializes the sequence channel 10 (VREFINT), channel 2 (pin), channel 10 (VREFINT).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - Fully configurable sequencer: SQ1 = 10, SQ2 = 2, SQ3 = 10, SQ4 - SQ8 = end of sequence.
 * - One GPIO call (channel 2).
 */
void Ut_Adc_PeriphInit_ConfigurableSequence_RanksInGivenOrder( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );

    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_PIN_CHANNEL_3,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_VREF_CHANNEL,
                    ADC_CHANNEL_INPUT_VREF,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CHSELRMOD, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_1, UT_ADC_VREF_CHANNEL ) |
                             UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_2, UT_ADC_PIN_CHANNEL_3 ) |
                             UT_ADC_SQ_RANK( ADC_REG_SEQUENCE_3, UT_ADC_VREF_CHANNEL ) |
                             UT_ADC_SQ_END( ADC_REG_SEQUENCE_4 ),
                             UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_PeriphInit() converts channels above 14 by the channel bitmap in ascending and
 *          descending order.
 *
 * \details
 * 1. Initializes the sequence channel 10 (VREFINT), 15 (VDDA), 16 (VSSA).
 * 2. Deinitializes and initializes the sequence channel 16, 15, 10.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned in both cases, ADC_CHSELR = channel bits 10, 15 and 16.
 * 1. CHSELRMOD = 0, SCANDIR = 0 (forward scan).
 * 2. CHSELRMOD = 0, SCANDIR = 1 (backward scan).
 */
void Ut_Adc_PeriphInit_BitmapSequence_ScanDirectionByOrder( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    const uint32_t     bitmap       = UT_ADC_CHANNEL_BIT( UT_ADC_VREF_CHANNEL ) |
                                      UT_ADC_CHANNEL_BIT( UT_ADC_VDDA_CHANNEL ) |
                                      UT_ADC_CHANNEL_BIT( UT_ADC_VSSA_CHANNEL );

    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_VDDA_CHANNEL,
                    ADC_CHANNEL_INPUT_VDDA,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_VSSA_CHANNEL,
                    ADC_CHANNEL_INPUT_VSSA,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( bitmap, UT_ADC_REG->CHSELR );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_VSSA_CHANNEL,
                    ADC_CHANNEL_INPUT_VSSA,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_VREF_CHANNEL,
                    ADC_CHANNEL_INPUT_VREF,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_SCANDIR, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( bitmap, UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_PeriphInit() converts more than 8 ascending ranks by the channel bitmap.
 *
 * \details Initializes the sequence channel 0 - 8 (pin inputs, 1.5 cycles).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned, nine GPIO calls (PA0 - PA8).
 * - CHSELRMOD = 0, SCANDIR = 0, ADC_CHSELR = channel bits 0 - 8.
 */
void Ut_Adc_PeriphInit_NineRanksAscending_BitmapSequence( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    uint32_t           bitmap       = 0u;

    periphConfig.RegChannelsCnt = UT_ADC_NINE_RANKS;

    for( adc_RegSequenceId_t rankIdx = ADC_REG_SEQUENCE_1; UT_ADC_NINE_RANKS > (uint32_t)rankIdx; rankIdx++ )
    {
        UtAdc_Set_Rank( &periphConfig,
                        rankIdx,
                        (adc_ChannelId_t)rankIdx,
                        ADC_CHANNEL_INPUT_PIN_SINGLE,
                        ADC_CHANNEL_SAMPLING_1_5_CYCLES );
        bitmap |= UT_ADC_CHANNEL_BIT( rankIdx );
    }

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_ADC_NINE_RANKS, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_8, utAdc_GpioConfig[ ADC_REG_SEQUENCE_9 ].PinId );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( bitmap, UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_PeriphInit() converts 8 ranks (longest fully configurable sequence) in the given order.
 *
 * \details Initializes the sequence channel 1, 0, 3, 2, 5, 4, 7, 6 (pin inputs, 1.5 cycles) - neither
 *          ascending nor descending.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned, eight GPIO calls.
 * - Fully configurable sequencer: CHSELRMOD = 1, SQ1 - SQ8 = channels in the given order (no end of
 *   sequence mark).
 */
void Ut_Adc_PeriphInit_EightRanksAnyOrder_ConfigurableSequence( void )
{
    const adc_ChannelId_t rankChannels[ UT_ADC_EIGHT_RANKS ] = { ADC_CHANNEL_1, ADC_CHANNEL_0,
                                                                 ADC_CHANNEL_3, ADC_CHANNEL_2,
                                                                 ADC_CHANNEL_5, ADC_CHANNEL_4,
                                                                 ADC_CHANNEL_7, ADC_CHANNEL_6 };
    adc_PeriphConfig_t    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    uint32_t              chselr       = 0u;

    periphConfig.RegChannelsCnt = UT_ADC_EIGHT_RANKS;

    for( adc_RegSequenceId_t rankIdx = ADC_REG_SEQUENCE_1; UT_ADC_EIGHT_RANKS > (uint32_t)rankIdx; rankIdx++ )
    {
        UtAdc_Set_Rank( &periphConfig,
                        rankIdx,
                        rankChannels[ rankIdx ],
                        ADC_CHANNEL_INPUT_PIN_SINGLE,
                        ADC_CHANNEL_SAMPLING_1_5_CYCLES );
        chselr |= UT_ADC_SQ_RANK( rankIdx, rankChannels[ rankIdx ] );
    }

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( UT_ADC_EIGHT_RANKS, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CHSELRMOD, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_SEQ_BITS );
    TEST_ASSERT_EQUAL_HEX32( chselr, UT_ADC_REG->CHSELR );
}


/**
 * \brief   Adc_PeriphInit() assigns the common sampling time registers SMP1 / SMP2.
 *
 * \details Initializes the sequence channel 0 (pin, 3.5 cycles), channel 10 (VREFINT, 160.5 cycles),
 *          channel 1 (pin, 3.5 cycles).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - SMP1 = 3.5 cycles (channels 0 and 1, SMPSEL = 0), SMP2 = 160.5 cycles (channel 10, SMPSEL = 1).
 * - Read back sampling times are equal to the configured ones.
 */
void Ut_Adc_PeriphInit_TwoSamplingTimes_CommonRegistersSelected( void )
{
    adc_PeriphConfig_t    periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_ChannelSampling_t samplingTime = ADC_CHANNEL_SAMPLING_CNT;

    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_PIN_CHANNEL,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_3_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_VREF_CHANNEL,
                    ADC_CHANNEL_INPUT_VREF,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_PIN_CHANNEL_2,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_3_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_3CYCLES_5, UT_ADC_REG->SMPR & ADC_SMPR_SMP1 );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_160CYCLES_5, UT_ADC_SMP2( UT_ADC_REG->SMPR ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SMPSEL_BIT( UT_ADC_VREF_CHANNEL ), UT_ADC_REG->SMPR & ADC_SMPR_SMPSEL );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_2, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_3_5_CYCLES, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_160_5_CYCLES, samplingTime );
}


/**
 * \brief   Adc_PeriphInit() in ISR mode registers the ADC interrupt.
 *
 * \details Initializes the default configuration in ISR mode with a buffer of 4 samples.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - ADC1 interrupt handler registered with priority UT_ADC_PRIO.
 * - ADC_IER = 0 (interrupts are enabled by the conversion start), overrun overwrites DR.
 */
void Ut_Adc_PeriphInit_IsrMode_InterruptConfigured( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_ONE_SHOT_CNT );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_NOT_NULL( utAdc_Isr );
    TEST_ASSERT_EQUAL( UT_ADC_NVIC, utAdc_IsrIrqId );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_PRIO, utAdc_IsrPrio );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_OVRMOD, UT_ADC_REG->CFGR1 & ADC_CFGR1_OVRMOD );
}


/**
 * \brief   Adc_PeriphInit() deinitializes the taken over peripheral when a step fails.
 *
 * \details
 * 1. HW model keeps CCRDY cleared - the channel selection never gets ready.
 * 2. HCLK frequency not available - the regulator start-up time can not be waited.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in both cases.
 * - ADC disabled (1. by one disable request), regulator off (ADC_CR = 0), data transfer not
 *   initialized, channel input of channel 10 back to pin input.
 */
void Ut_Adc_PeriphInit_StepFails_PeripheralDeinitialized( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_ONE_SHOT_CNT );
    adc_DataConfig_t   dataConfig   = { 0 };
    adc_ChannelInput_t channelInput = ADC_CHANNEL_INPUT_CNT;

    UtAdc_Ignore_PeriphMocks();
    utAdc_ModelCcrdyBlock = 1u;
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ModelDisableCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_NvicInactiveCnt );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_PIN_SINGLE, channelInput );

    utAdc_ModelCcrdyBlock = 0u;
    utAdc_HclkHz          = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
}


/**
 * \brief   Adc_Deinit() disables an initialized peripheral and resets the channel context.
 *
 * \details Initializes the default configuration in ISR mode, deinitializes it, then tries an
 *          analog watch-dog on channel 10 and deinitializes an invalid peripheral.
 *
 * \par Expected results
 * - Adc_Deinit returns ADC_REQUEST_OK, one disable request, ADC_CR = 0 (regulator off).
 * - NVIC line deactivated once, data transfer not initialized, channel 10 back to pin input.
 * - Analog watch-dog on channel 10 rejected (no channel converted).
 * - Invalid peripheral: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Deinit_InitializedPeripheral_DisabledAndContextReset( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_ONE_SHOT_CNT );
    adc_DataConfig_t   dataConfig   = { 0 };
    adc_ChannelInput_t channelInput = ADC_CHANNEL_INPUT_CNT;
    adc_AwdConfig_t    awdConfig    = { 0 };

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ModelDisableCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_NvicInactiveCnt );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_PIN_SINGLE, channelInput );

    awdConfig.AwdId        = ADC_AWD_1;
    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelId = UT_ADC_VREF_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Deinit( ADC_PERIPH_CNT ) );
}

/* =========================== PERIPHERAL CONTROL =========================== */

/**
 * \brief   Adc_Set_PeriphActive() calibrates with DMA requests disabled and enables the ADC.
 *
 * \details Presets the regulator on and DMA requests in circular mode (DMAEN, DMACFG), enables
 *          the ADC with the HW model.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned.
 * - DMAEN / DMACFG were 0 at the calibration start and are restored afterwards.
 * - ADEN = 1, ADCAL = 0, ADRDY = 1.
 */
void Ut_Adc_Set_PeriphActive_RegulatorOn_CalibratedAndEnabled( void )
{
    UtAdc_Set_RccStubs();

    UT_ADC_REG->CR    = ADC_CR_ADVREGEN;
    UT_ADC_REG->CFGR1 = UT_ADC_CFGR1_DMA_BITS;
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, utAdc_ModelDmaAtCal );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR1_DMA_BITS, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_DMA_BITS );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADVREGEN, UT_ADC_REG->CR & UT_ADC_CR_STATE_BITS );
    TEST_ASSERT_EQUAL_HEX32( ADC_ISR_ADRDY, UT_ADC_REG->ISR & ADC_ISR_ADRDY );
}


/**
 * \brief   Adc_Set_PeriphActive() sets ADEN again when the enable is ignored after the calibration.
 *
 * \details HW model ignores the first ADEN write (ADEN set less than 4 ADC clock cycles after the
 *          end of the calibration).
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned, the ignored write was consumed, ADEN = 1 and ADRDY = 1.
 */
void Ut_Adc_Set_PeriphActive_EnableIgnored_EnabledAgain( void )
{
    UtAdc_Set_RccStubs();

    UT_ADC_REG->CR           = ADC_CR_ADVREGEN;
    utAdc_ModelAdenIgnoreCnt = 1u;
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_ModelAdenIgnoreCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR & ADC_CR_ADEN );
    TEST_ASSERT_EQUAL_HEX32( ADC_ISR_ADRDY, UT_ADC_REG->ISR & ADC_ISR_ADRDY );
}


/**
 * \brief   Adc_Set_PeriphActive() rejects a peripheral which is not ready for the enable.
 *
 * \details
 * 1. Regulator off.
 * 2. ADC already enabled.
 * 3. Regulator on, SYSCLK 48 MHz without divider (ADC clock above 35 MHz).
 * 4. Invalid peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, ADC_CR is not changed (no calibration, no enable).
 */
void Ut_Adc_Set_PeriphActive_NotReady_ReturnsErrorWithoutEnable( void )
{
    UtAdc_Set_RccStubs();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );

    UT_ADC_REG->CR = ADC_CR_ADVREGEN | ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADVREGEN | ADC_CR_ADEN, UT_ADC_REG->CR );

    UT_ADC_REG->CR = ADC_CR_ADVREGEN;
    utAdc_SysclkHz = UT_ADC_SYSCLK_FAST_HZ;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADVREGEN, UT_ADC_REG->CR );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( ADC_PERIPH_CNT ) );
}


/**
 * \brief   Adc_Set_PeriphActive() stops when the calibration does not end.
 *
 * \details Presets the regulator on and enables the ADC without the HW model (ADCAL stays set).
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned, ADEN = 0.
 */
void Ut_Adc_Set_PeriphActive_CalibrationTimeout_ReturnsErrorWithoutEnable( void )
{
    UtAdc_Set_RccStubs();

    UT_ADC_REG->CR = ADC_CR_ADVREGEN;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphActive( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADEN );
}


/**
 * \brief   Adc_Set_PeriphInactive() disables an enabled ADC and accepts a disabled one.
 *
 * \details Presets an enabled ADC, disables it with the HW model and disables it again.
 *
 * \par Expected results
 * - ADC_REQUEST_OK is returned twice, ADEN = 0, one disable request (second call without ADDIS).
 */
void Ut_Adc_Set_PeriphInactive_EnabledPeripheral_Disabled( void )
{
    UtAdc_Set_Enabled();
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADEN );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ModelDisableCnt );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ModelDisableCnt );
}


/**
 * \brief   Adc_Set_PeriphInactive() rejects an ongoing conversion and reports a disable timeout.
 *
 * \details
 * 1. Presets an enabled ADC with ongoing conversion (ADSTART = 1).
 * 2. Presets an enabled ADC without the HW model (ADDIS never ends).
 * 3. Invalid peripheral.
 *
 * \par Expected results
 * 1. ADC_REQUEST_ERROR, ADC_CR unchanged (no ADDIS).
 * 2. ADC_REQUEST_ERROR, ADDIS requested.
 * 3. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_PeriphInactive_ConversionOngoingOrTimeout_ReturnsError( void )
{
    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADSTART, UT_ADC_REG->CR );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADDIS, UT_ADC_REG->CR & ADC_CR_ADDIS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_PeriphInactive( ADC_PERIPH_CNT ) );
}

/* ========================= CHANNEL CONFIGURATION ========================== */

/**
 * \brief   Adc_Set_Resolution() writes every resolution and rejects an enabled ADC.
 *
 * \details
 * 1. Sets every resolution and reads it back.
 * 2. Presets ADEN and sets 12 bit resolution.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, ADC_CFGR1 RES holds the resolution, read back resolution is equal.
 * 2. ADC_REQUEST_ERROR, RES keeps 6 bit.
 */
void Ut_Adc_Set_Resolution_AllOptions_RegisterAndReadBack( void )
{
    adc_Resolution_t resolution = ADC_RESOLUTION_CNT;

    for( adc_Resolution_t resIdx = ADC_RESOLUTION_12BIT; ADC_RESOLUTION_CNT > resIdx; resIdx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_Resolution( UT_ADC_PERIPH, resIdx ) );
        TEST_ASSERT_EQUAL_HEX32( utAdc_ResolutionReg[ resIdx ], UT_ADC_REG->CFGR1 & ADC_CFGR1_RES );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Resolution( UT_ADC_PERIPH, &resolution ) );
        TEST_ASSERT_EQUAL( resIdx, resolution );
    }

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_Resolution( UT_ADC_PERIPH, ADC_RESOLUTION_12BIT ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_RESOLUTION_6B, UT_ADC_REG->CFGR1 & ADC_CFGR1_RES );
}


/**
 * \brief   Adc_Set_SamplingTime() shares the common registers SMP1 / SMP2 among the channels.
 *
 * \details Pin channels 0, 1, 2 without initialization:
 * 1. Channel 0: 3.5 cycles.
 * 2. Channel 1: 7.5 cycles.
 * 3. Channel 2: 12.5 cycles (third sampling time).
 * 4. Channel 2: 7.5 cycles.
 * 5. Channel 0: 12.5 cycles (SMP1 selected by channel 0 only).
 * 6. Every sampling time with ongoing conversion and invalid parameters.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, SMP1 = 3.5, channel 0 selects SMP1.
 * 2. ADC_REQUEST_OK, SMP2 = 7.5, channel 1 selects SMP2.
 * 3. ADC_REQUEST_ERROR, ADC_SMPR unchanged.
 * 4. ADC_REQUEST_OK, channel 2 selects SMP2.
 * 5. ADC_REQUEST_OK, SMP1 = 12.5, read back: channel 0 12.5, channels 1 / 2 7.5 cycles.
 * 6. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_SamplingTime_CommonRegisters_ThirdTimeRefused( void )
{
    adc_ChannelSampling_t samplingTime = ADC_CHANNEL_SAMPLING_CNT;
    uint32_t              smprReg      = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_SAMPLING_3_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_3CYCLES_5, UT_ADC_REG->SMPR & ADC_SMPR_SMP1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->SMPR & ADC_SMPR_SMPSEL );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_2, ADC_CHANNEL_SAMPLING_7_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_7CYCLES_5, UT_ADC_SMP2( UT_ADC_REG->SMPR ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SMPSEL_BIT( UT_ADC_PIN_CHANNEL_2 ), UT_ADC_REG->SMPR & ADC_SMPR_SMPSEL );

    smprReg = UT_ADC_REG->SMPR;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_3, ADC_CHANNEL_SAMPLING_12_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( smprReg, UT_ADC_REG->SMPR );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_3, ADC_CHANNEL_SAMPLING_7_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_SMPSEL_BIT( UT_ADC_PIN_CHANNEL_2 ) | UT_ADC_SMPSEL_BIT( UT_ADC_PIN_CHANNEL_3 ),
                             UT_ADC_REG->SMPR & ADC_SMPR_SMPSEL );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_SAMPLING_12_5_CYCLES ) );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_12CYCLES_5, UT_ADC_REG->SMPR & ADC_SMPR_SMP1 );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_12_5_CYCLES, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_2, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_7_5_CYCLES, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL_3, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_SAMPLING_7_5_CYCLES, samplingTime );

    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_SAMPLING_12_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( ADC_PERIPH_CNT, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_SAMPLING_1_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_CNT, ADC_CHANNEL_SAMPLING_1_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_SAMPLING_CNT ) );
}


/**
 * \brief   Adc_Set_SamplingTime() enforces the minimum sampling time of the internal channels at
 *          the active ADC clock.
 *
 * \details Selects VREFINT on channel 10 and the temperature sensor on channel 9, then:
 * 1. ADC clock 24 MHz: 79.5 cycles (3.3 us) and 160.5 cycles (6.7 us).
 * 2. ADC clock 12 MHz (PRESC divider 2): 79.5 cycles (6.6 us).
 * 3. Reserved PRESC value (ADC clock unknown): 160.5 cycles.
 *
 * \par Expected results
 * 1. 79.5 cycles: ADC_REQUEST_ERROR for both channels (minimum 4 us / 5 us), 160.5: ADC_REQUEST_OK.
 * 2. ADC_REQUEST_OK for both channels.
 * 3. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_SamplingTime_InternalChannelTooShort_ReturnsError( void )
{
    UtAdc_Set_RccStubs();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_INPUT_VREF ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_INPUT_TEMP ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_SAMPLING_79_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_SAMPLING_79_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_SAMPLING_160_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_SAMPLING_160_5_CYCLES ) );

    UT_ADC_COMMON->CCR |= LL_ADC_CLOCK_ASYNC_DIV2;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_SAMPLING_79_5_CYCLES ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_SAMPLING_79_5_CYCLES ) );

    UT_ADC_COMMON->CCR |= UT_ADC_CCR_PRESC_RESERVED;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_SamplingTime( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_SAMPLING_160_5_CYCLES ) );
}


/**
 * \brief   Adc_ChannelInit() configures input and sampling time only without ongoing conversion.
 *
 * \details
 * 1. Presets ongoing conversion (ADEN, ADSTART), initializes channel 0 (pin, 1.5 cycles).
 * 2. Temperature sensor on channel 9 sampled 1.5 cycles (too short).
 * 3. Enabled ADC without conversion, channel 0 (pin, 3.5 cycles).
 * 4. GPIO initialization fails, channel 1 (pin, 3.5 cycles).
 * 5. Invalid peripheral and ADC_NULL_PTR configuration.
 *
 * \par Expected results
 * 1. - 2. ADC_REQUEST_ERROR, no GPIO call.
 * 3. ADC_REQUEST_OK, one GPIO call, SMP1 = 3.5 cycles.
 * 4. ADC_REQUEST_ERROR, channel 1 sampling time not selected (SMPSEL1 = 0, not in SMP2).
 * 5. ADC_REQUEST_ERROR.
 */
void Ut_Adc_ChannelInit_ConversionOngoing_ReturnsErrorWithoutGpio( void )
{
    adc_ChannelConfig_t channelConfig = { .ChannelId       = UT_ADC_PIN_CHANNEL,
                                          .ChannelInput    = ADC_CHANNEL_INPUT_PIN_SINGLE,
                                          .ChannelSampling = ADC_CHANNEL_SAMPLING_1_5_CYCLES };

    UtAdc_Ignore_PeriphMocks();

    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, &channelConfig ) );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    channelConfig.ChannelId    = UT_ADC_TEMP_CHANNEL;
    channelConfig.ChannelInput = ADC_CHANNEL_INPUT_TEMP;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, &channelConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_GpioInitCnt );

    channelConfig.ChannelId       = UT_ADC_PIN_CHANNEL;
    channelConfig.ChannelInput    = ADC_CHANNEL_INPUT_PIN_SINGLE;
    channelConfig.ChannelSampling = ADC_CHANNEL_SAMPLING_3_5_CYCLES;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_ChannelInit( UT_ADC_PERIPH, &channelConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL_HEX32( LL_ADC_SAMPLINGTIME_3CYCLES_5, UT_ADC_REG->SMPR & ADC_SMPR_SMP1 );

    Gpio_Init_IgnoreAndReturn( GPIO_REQUEST_ERROR );
    channelConfig.ChannelId = UT_ADC_PIN_CHANNEL_2;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, &channelConfig ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->SMPR & UT_ADC_SMPSEL_BIT( UT_ADC_PIN_CHANNEL_2 ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( ADC_PERIPH_CNT, &channelConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_ChannelInit( UT_ADC_PERIPH, ADC_NULL_PTR ) );
}


/**
 * \brief   Adc_Set_ChannelInput() connects the STM32C0 inputs to their channels.
 *
 * \details
 * 1. Temperature sensor on channel 9, VREFINT on channel 10, VDDA on channel 15, VSSA on channel 16.
 * 2. Pin input on channel 13 (PA13).
 * 3. Inputs on wrong channels: temperature sensor on 10, pin on 9, VREFINT on 0, VSSA on 15.
 * 4. Pin input on channel 0 with ongoing conversion.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, TSEN and VREFEN set (VDDA / VSSA without path bit), read back inputs equal.
 * 2. ADC_REQUEST_OK, PA13 analog without pull.
 * 3. - 4. ADC_REQUEST_ERROR, no further GPIO call, read back input of channel 0 stays pin.
 */
void Ut_Adc_Set_ChannelInput_C0Inputs_PinsAndInternalSignals( void )
{
    adc_ChannelInput_t channelInput = ADC_CHANNEL_INPUT_CNT;

    UtAdc_Ignore_PeriphMocks();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_INPUT_TEMP ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CCR_TSEN, UT_ADC_COMMON->CCR & UT_ADC_CCR_PATH_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_INPUT_VREF ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VDDA_CHANNEL, ADC_CHANNEL_INPUT_VDDA ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VSSA_CHANNEL, ADC_CHANNEL_INPUT_VSSA ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CCR_PATH_BITS, UT_ADC_COMMON->CCR & UT_ADC_CCR_PATH_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_TEMP, channelInput );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VDDA_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_VDDA, channelInput );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_VSSA_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_VSSA, channelInput );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_GpioInitCnt );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_SWD_CHANNEL, ADC_CHANNEL_INPUT_PIN_SINGLE ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_GpioInitCnt );
    TEST_ASSERT_EQUAL( GPIO_PORT_A, utAdc_GpioConfig[ 0u ].PortId );
    TEST_ASSERT_EQUAL( GPIO_PIN_ID_13, utAdc_GpioConfig[ 0u ].PinId );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ANALOG, utAdc_GpioConfig[ 0u ].PinMode );
    TEST_ASSERT_EQUAL( GPIO_PIN_PULL_NONE, utAdc_GpioConfig[ 0u ].PinPull );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VREF_CHANNEL, ADC_CHANNEL_INPUT_TEMP ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_TEMP_CHANNEL, ADC_CHANNEL_INPUT_PIN_SINGLE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_INPUT_VREF ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_VDDA_CHANNEL, ADC_CHANNEL_INPUT_VSSA ) );

    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_INPUT_PIN_SINGLE ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_GpioInitCnt );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_CHANNEL_INPUT_PIN_SINGLE, channelInput );
}

/* ============================ TRIGGER CONTROL ============================= */

/**
 * \brief   Adc_Set_TriggerSrc() handles the edge on changes between software and external triggers.
 *
 * \details
 * 1. Software (reset state) -> TIM1 TRGO2.
 * 2. Falling edge.
 * 3. TIM1 TRGO2 -> TIM3 TRGO, then TIM3 TRGO again.
 * 4. TIM3 TRGO -> software, then falling edge and edge read back.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, EXTSEL = TIM1 TRGO2, EXTEN = rising edge.
 * 2. ADC_REQUEST_OK, EXTEN = falling edge.
 * 3. ADC_REQUEST_OK, EXTSEL = TIM3 TRGO, falling edge kept.
 * 4. ADC_REQUEST_OK, EXTSEL = 0, EXTEN = 0; edge and edge read back: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_TriggerSrc_ExternalAndSoftware_EdgeHandled( void )
{
    adc_TriggerEdge_t triggerEdge = ADC_TRIGGER_EDGE_CNT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM1_TRGO2 ) );
    TEST_ASSERT_EQUAL_HEX32( ( LL_ADC_REG_TRIG_EXT_TIM1_TRGO2 & ADC_CFGR1_EXTSEL ) | ADC_CFGR1_EXTEN_0,
                             UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_TRIG_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_FALLING ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_EXTEN_1, UT_ADC_REG->CFGR1 & ADC_CFGR1_EXTEN );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM3_TRGO ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM3_TRGO ) );
    TEST_ASSERT_EQUAL_HEX32( ( LL_ADC_REG_TRIG_EXT_TIM3_TRGO & ADC_CFGR1_EXTSEL ) | ADC_CFGR1_EXTEN_1,
                             UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_TRIG_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerEdge( UT_ADC_PERIPH, &triggerEdge ) );
    TEST_ASSERT_EQUAL( ADC_TRIGGER_EDGE_FALLING, triggerEdge );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_SOFTWARE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_TRIG_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_FALLING ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerEdge( UT_ADC_PERIPH, &triggerEdge ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_TRIG_BITS );
}


/**
 * \brief   Adc_Set_TriggerSrc() selects every trigger source of the device line.
 *
 * \details Sets every value of adc_RegTriggerId_t (TIM2 TRGO only on STM32C051 / C071 / C091 /
 *          C092, TIM15 TRGO only on STM32C091 / C092) with every edge and reads it back.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, read back trigger source equal; read back edge equal for external triggers.
 */
void Ut_Adc_Set_TriggerSrc_AllSourcesAndEdges_ReadBack( void )
{
    adc_RegTriggerId_t triggerSrc  = ADC_REG_TRIGGER_CNT;
    adc_TriggerEdge_t  triggerEdge = ADC_TRIGGER_EDGE_CNT;

    for( adc_RegTriggerId_t triggerIdx = ADC_REG_TRIGGER_SOFTWARE; ADC_REG_TRIGGER_CNT > triggerIdx; triggerIdx++ )
    {
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerSrc( UT_ADC_PERIPH, triggerIdx ) );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
        TEST_ASSERT_EQUAL( triggerIdx, triggerSrc );

        for( adc_TriggerEdge_t edgeIdx = ADC_TRIGGER_EDGE_RISING; ADC_TRIGGER_EDGE_CNT > edgeIdx; edgeIdx++ )
        {
            if( ADC_REG_TRIGGER_SOFTWARE != triggerIdx )
            {
                TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerEdge( UT_ADC_PERIPH, edgeIdx ) );
                TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerEdge( UT_ADC_PERIPH, &triggerEdge ) );
                TEST_ASSERT_EQUAL( edgeIdx, triggerEdge );
            }
            else
            {
                TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, edgeIdx ) );
            }
        }
    }
}


/**
 * \brief   Trigger configuration is rejected for an enabled ADC, invalid values and reserved
 *          register states.
 *
 * \details
 * 1. ADEN preset: trigger source, edge and mode.
 * 2. Reserved EXTSEL value 5, EXTSEL value 2 (TIM2 TRGO, reserved without TIM2).
 * 3. CONT and DISCEN set together (not written by the module).
 *
 * \par Expected results
 * 1. ADC_REQUEST_ERROR, ADC_CFGR1 unchanged.
 * 2. Trigger source read back: ADC_REQUEST_ERROR for value 5; value 2: TIM2 TRGO on the lines with
 *    TIM2, ADC_REQUEST_ERROR on the others.
 * 3. Trigger mode read back: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_Trigger_EnabledOrReserved_ReturnsError( void )
{
    adc_RegTriggerId_t   triggerSrc  = ADC_REG_TRIGGER_CNT;
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;

    UT_ADC_REG->CR    = ADC_CR_ADEN;
    UT_ADC_REG->CFGR1 = ADC_CFGR1_EXTEN_0;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_EXT_TIM3_TRGO ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_FALLING ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_EXTEN_0, UT_ADC_REG->CFGR1 );

    UT_ADC_REG->CFGR1 = UT_ADC_CFGR1_EXTSEL_RESERVED;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );

    UT_ADC_REG->CFGR1 = UT_ADC_CFGR1_EXTSEL_TIM2;
#if defined(TIM2)
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_EXT_TIM2_TRGO, triggerSrc );
#else
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerSrc( UT_ADC_PERIPH, &triggerSrc ) );
#endif /* TIM2 */

    UT_ADC_REG->CFGR1 = UT_ADC_CFGR1_MODE_BITS;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
}


/**
 * \brief   Adc_Set_TriggerMode() writes CONT / DISCEN without setting both at the same time.
 *
 * \details Sets single, continuous, discontinuous, continuous, single mode one after the other.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, ADC_CFGR1 CONT / DISCEN of the mode, read back mode equal.
 */
void Ut_Adc_Set_TriggerMode_AllModes_RegisterAndReadBack( void )
{
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CONT, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_DISCONT_1RANK ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_DISCEN, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_DISCONT_1RANK, triggerMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CONTINUOUS ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_CONT, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_CONTINUOUS, triggerMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_MODE_BITS );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( UT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_SINGLE, triggerMode );
}

/* ========================= CONVERSION START / STOP ======================== */

/**
 * \brief   Adc_Set_RegStart() requires an enabled, ready and idle ADC.
 *
 * \details
 * 1. ADC disabled.
 * 2. ADEN without ADRDY.
 * 3. ADEN, ADRDY with disable ongoing (ADDIS).
 * 4. ADEN, ADRDY with ongoing conversion (ADSTART).
 * 5. Invalid peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, ADSTART is not written (1. - 3.).
 */
void Ut_Adc_Set_RegStart_NotReady_ReturnsErrorWithoutStart( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN, UT_ADC_REG->CR );

    UT_ADC_REG->ISR = ADC_ISR_ADRDY;
    UT_ADC_REG->CR  = ADC_CR_ADEN | ADC_CR_ADDIS;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADEN | ADC_CR_ADDIS, UT_ADC_REG->CR );

    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( ADC_PERIPH_CNT ) );
}


/**
 * \brief   Manual polling: conversion started, result read by Adc_Get_RegData(), conversion stopped.
 *
 * \details Initializes the default configuration in POLL mode without buffer, starts the
 *          conversion, presets DR, reads the result and stops the conversion (HW model).
 *
 * \par Expected results
 * - Start: ADC_REQUEST_OK, ADSTART = 1.
 * - Adc_Get_RegData: ADC_REQUEST_OK with the DR value; ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 * - Stop: ADC_REQUEST_OK, ADSTART = 0.
 */
void Ut_Adc_Set_RegStart_ManualPolling_StartedAndDataRead( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_Data_t         data         = 0u;

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );

    UT_ADC_REG->DR = UT_ADC_DATA_PATTERN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_PATTERN, data );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_RegData( UT_ADC_PERIPH, ADC_NULL_PTR ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   Adc_Set_RegStop() reports a stop request which does not end.
 *
 * \details
 * 1. Presets ongoing conversion and stops it without the HW model.
 * 2. Invalid peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in both cases, 1. ADSTP requested.
 */
void Ut_Adc_Set_RegStop_StopTimeout_ReturnsError( void )
{
    UT_ADC_REG->CR = ADC_CR_ADEN | ADC_CR_ADSTART;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTP, UT_ADC_REG->CR & ADC_CR_ADSTP );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStop( ADC_PERIPH_CNT ) );
}


/**
 * \brief   Injected group functions are not supported on STM32C0.
 *
 * \details Calls Adc_Set_InjStart(), Adc_Set_InjStop() and Adc_Get_InjData() on an enabled ADC.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned, ADC_CR and the data variable are not changed.
 */
void Ut_Adc_InjectedGroup_NotSupported_ReturnsError( void )
{
    adc_Data_t data = UT_ADC_DATA_PATTERN;

    UtAdc_Set_Enabled();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_InjData( UT_ADC_PERIPH, ADC_INJ_SEQUENCE_1, &data ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADVREGEN | ADC_CR_ADEN, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_PATTERN, data );
}

/* ============================== POLLING MODE ============================== */

/**
 * \brief   Adc_Task() in POLL mode fills a one shot buffer, reports the events and stops.
 *
 * \details Initializes a one shot buffer of 4 samples, starts the conversion and processes 4
 *          samples (DR = 0x100 + index, EOC flag), then one more sample.
 *
 * \par Expected results
 * - Adc_Get_RegData rejected while the transfer runs.
 * - Half transfer callback after the 2nd sample, complete callback after the 4th sample.
 * - Buffer holds the 4 samples, conversion stopped (ADSTART = 0), 5th sample not stored.
 * - Adc_Get_RegData accepted after the transfer.
 */
void Ut_Adc_Task_PollOneShot_BufferFilledCallbacksAndStop( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );
    adc_Data_t         data         = 0u;

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );
    TEST_ASSERT_EQUAL_HEX16( 0u, data );

    for( uint32_t sampleIdx = 0u; UT_ADC_ONE_SHOT_CNT > sampleIdx; sampleIdx++ )
    {
        UT_ADC_REG->DR  = UT_ADC_DATA_BASE + sampleIdx;
        UT_ADC_REG->ISR = ADC_ISR_EOC;
        Adc_Task();

        if( UT_ADC_HALF_IDX == sampleIdx )
        {
            TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
            TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_CompleteCnt );
        }
        else
        {
            /* Half transfer is checked after the 2nd sample only */
        }
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE + UT_ADC_LAST_IDX, utAdc_Buffer[ UT_ADC_LAST_IDX ] );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );

    UT_ADC_REG->ISR = ADC_ISR_EOC;
    Adc_Task();
    TEST_ASSERT_EQUAL_HEX16( 0u, utAdc_Buffer[ UT_ADC_ONE_SHOT_CNT ] );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );
}


/**
 * \brief   Adc_Task() in POLL mode with a circular buffer wraps to the buffer start.
 *
 * \details Initializes a circular buffer of 2 samples, starts the conversion and processes 3
 *          samples (DR = 0x100 + index, EOC flag).
 *
 * \par Expected results
 * - Complete callback 1x, half transfer callback 2x.
 * - Buffer = { 0x102, 0x101 } (3rd sample overwrote the 1st one), conversion keeps running.
 */
void Ut_Adc_Task_PollCircular_WrapsToBufferStart( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_CIRC_CNT );

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    for( uint32_t sampleIdx = 0u; UT_ADC_CIRC_SAMPLES > sampleIdx; sampleIdx++ )
    {
        UT_ADC_REG->DR  = UT_ADC_DATA_BASE + sampleIdx;
        UT_ADC_REG->ISR = ADC_ISR_EOC;
        Adc_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_CIRC_HALF_CNT, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE + UT_ADC_CIRC_CNT, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE + 1u, utAdc_Buffer[ 1u ] );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   Adc_Task() in POLL mode reports an overrun.
 *
 * \details Initializes a one shot buffer, starts the conversion and processes the OVR flag.
 *
 * \par Expected results
 * - Error callback 1x with ADC_ERROR_OVERRUN, no sample stored.
 */
void Ut_Adc_Task_PollOverrun_ErrorReported( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    UT_ADC_REG->DR  = UT_ADC_DATA_PATTERN;
    UT_ADC_REG->ISR = ADC_ISR_OVR;
    Adc_Task();

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );
    TEST_ASSERT_EQUAL_HEX16( 0u, utAdc_Buffer[ 0u ] );
}

/* =============================== ISR MODE ================================= */

/**
 * \brief   ISR mode: conversion start enables the interrupts, ISR stores the results, the full
 *          one shot buffer stops the conversion.
 *
 * \details Initializes a one shot buffer of 2 samples in ISR mode, starts the conversion, calls
 *          Adc_Task() and the captured ISR twice (EOC flag, DR = 0x100 + index).
 *
 * \par Expected results
 * - Start: ADC_IER = EOCIE | OVRIE.
 * - Adc_Task() does not service the ISR mode (no sample stored).
 * - Buffer holds the 2 samples, half / complete callbacks 1x.
 * - Conversion stopped, ADC_IER = 0.
 */
void Ut_Adc_Isr_Transfer_InterruptsEnabledDataStored( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_CIRC_CNT );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_IER_EOCIE | ADC_IER_OVRIE, UT_ADC_REG->IER );

    UT_ADC_REG->ISR = ADC_ISR_EOC;
    Adc_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_HalfCnt );

    for( uint32_t sampleIdx = 0u; UT_ADC_CIRC_CNT > sampleIdx; sampleIdx++ )
    {
        UT_ADC_REG->DR = UT_ADC_DATA_BASE + sampleIdx;
        UtAdc_Call_Isr( ADC_ISR_EOC );
    }

    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE, utAdc_Buffer[ 0u ] );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_DATA_BASE + 1u, utAdc_Buffer[ 1u ] );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );
}


/**
 * \brief   ISR mode handles only the enabled interrupt sources.
 *
 * \details Initializes a circular buffer in ISR mode, starts the conversion and calls the ISR with
 *          OVR. Stops the conversion and calls the ISR with EOC | OVR.
 *
 * \par Expected results
 * - OVR while running: error callback 1x with ADC_ERROR_OVERRUN.
 * - After the stop: ADC_IER = 0, no callback, no sample stored.
 */
void Ut_Adc_Isr_OverrunAndDisabledSources_HandledByEnableMask( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_CIRC_CNT );

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    UtAdc_Call_Isr( ADC_ISR_OVR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );

    UT_ADC_REG->DR = UT_ADC_DATA_PATTERN;
    UtAdc_Call_Isr( ADC_ISR_EOC | ADC_ISR_OVR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utAdc_HalfCnt );
    TEST_ASSERT_EQUAL_HEX16( 0u, utAdc_Buffer[ 0u ] );
}

/* =============================== DMA MODE ================================= */

/**
 * \brief   DMA mode initialization configures the DMA channel and the ADC DMA requests.
 *
 * \details
 * 1. Initializes a one shot buffer of 4 samples on DMA1 channel 1, high priority.
 * 2. Deinitializes and initializes a circular buffer.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, Dma_Init 1x: request ADC1, peripheral to memory, DR address, buffer address,
 *    16 bit sizes, 4 items, normal mode, high priority, callbacks registered.
 *    ADC_CFGR1: DMAEN = 1, DMACFG = 0 (one shot), overrun keeps DR; DMA requests were disabled
 *    during the calibration; ADC interrupt registered (overrun).
 * 2. ADC_REQUEST_OK, circular DMA mode, DMAEN = DMACFG = 1.
 */
void Ut_Adc_Dma_Init_ChannelConfigured( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );

    periphConfig.DataConfig.DmaPriority = ADC_DMA_PRIORITY_HIGH;

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL( DMA_PERIPH_1, utAdc_DmaConfig.DmaPeriphId );
    TEST_ASSERT_EQUAL( DMA_CHANNEL_1, utAdc_DmaConfig.DmaChannel );
    TEST_ASSERT_EQUAL( DMA_REQ_ADC1, utAdc_DmaConfig.PeripheralReqId );
    TEST_ASSERT_EQUAL( DMA_DIR_PERIPH_TO_MEMORY, utAdc_DmaConfig.Direction );
    TEST_ASSERT_EQUAL_HEX32( (dma_PeriphAddr_t)(uintptr_t)&UT_ADC_REG->DR, utAdc_DmaConfig.PeriphAddress );
    TEST_ASSERT_EQUAL_HEX32( (dma_MemoryAddr_t)(uintptr_t)utAdc_Buffer, utAdc_DmaConfig.MemoryAddress );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_SIZE_16BIT, utAdc_DmaConfig.PeriphTransferSize );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_SIZE_16BIT, utAdc_DmaConfig.MemoryTransferSize );
    TEST_ASSERT_EQUAL_UINT32( UT_ADC_ONE_SHOT_CNT, utAdc_DmaConfig.DataCount );
    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_NORMAL, utAdc_DmaConfig.TransferMode );
    TEST_ASSERT_EQUAL( DMA_PRIORITY_HIGH, utAdc_DmaConfig.Priority );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig.TransferCompleteCallback );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig.HalfTransferCallback );
    TEST_ASSERT_NOT_NULL( utAdc_DmaConfig.TransferErrorCallback );

    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_DMAEN, UT_ADC_REG->CFGR1 & ( UT_ADC_CFGR1_DMA_BITS | ADC_CFGR1_OVRMOD ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, utAdc_ModelDmaAtCal );
    TEST_ASSERT_EQUAL( UT_ADC_NVIC, utAdc_IsrIrqId );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    periphConfig.DataConfig.BufferMode = ADC_BUFFER_MODE_CIRCULAR;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( &periphConfig ) );

    TEST_ASSERT_EQUAL( DMA_TRANSFER_MODE_CIRCULAR, utAdc_DmaConfig.TransferMode );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_CFGR1_DMA_BITS, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_DMA_BITS );
}


/**
 * \brief   DMA mode conversion start re-arms the DMA channel and enables the overrun interrupt.
 *
 * \details Initializes a one shot buffer of 4 samples in DMA mode and starts the conversion with
 *          strict DMA expectations.
 *
 * \par Expected results
 * - DMA channel 1 of DMA1: transfer disabled, memory address = buffer, data count = 4, transfer
 *   enabled (strict order).
 * - ADC_REQUEST_OK, ADC_IER = OVRIE, ADSTART = 1.
 */
void Ut_Adc_Dma_Start_ChannelRearmed( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );

    UtAdc_PeriphInit( &periphConfig );
    UtAdc_Reset_Mocks();

    Dma_Set_TransferInactive_ExpectAndReturn( DMA_PERIPH_1, DMA_CHANNEL_1, DMA_REQUEST_OK );
    Dma_Set_MemoryAddr_ExpectAndReturn( DMA_PERIPH_1,
                                        DMA_CHANNEL_1,
                                        (dma_MemoryAddr_t)(uintptr_t)utAdc_Buffer,
                                        DMA_REQUEST_OK );
    Dma_Set_DataCount_ExpectAndReturn( DMA_PERIPH_1, DMA_CHANNEL_1, UT_ADC_ONE_SHOT_CNT, DMA_REQUEST_OK );
    Dma_Set_TransferActive_ExpectAndReturn( DMA_PERIPH_1, DMA_CHANNEL_1, DMA_REQUEST_OK );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_IER_OVRIE, UT_ADC_REG->IER );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADSTART, UT_ADC_REG->CR & ADC_CR_ADSTART );
}


/**
 * \brief   DMA mode reports the DMA events and the ADC overrun through the callbacks.
 *
 * \details Initializes a one shot buffer in DMA mode, starts the conversion, then calls the ADC ISR
 *          with OVR and the captured DMA half transfer, transfer error and transfer complete handlers.
 *
 * \par Expected results
 * - OVR: error callback with ADC_ERROR_OVERRUN.
 * - Half transfer: half callback 1x; transfer error: error callback with ADC_ERROR_DMA_TRANSFER.
 * - Transfer complete: complete callback 1x, conversion stopped (one shot), ADC_IER = 0.
 */
void Ut_Adc_Dma_Callbacks_EventsReported( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    UtAdc_Call_Isr( ADC_ISR_OVR );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_ERROR_OVERRUN, utAdc_LastError );

    utAdc_DmaConfig.HalfTransferCallback();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_HalfCnt );

    utAdc_DmaConfig.TransferErrorCallback();
    TEST_ASSERT_EQUAL( ADC_ERROR_DMA_TRANSFER, utAdc_LastError );

    utAdc_DmaConfig.TransferCompleteCallback();
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );
}


/**
 * \brief   Adc_Deinit() in DMA mode releases the DMA channel, the DMA requests and the interrupt.
 *
 * \details Initializes the DMA mode and deinitializes the peripheral.
 *
 * \par Expected results
 * - ADC_REQUEST_OK, DMA channel interrupt disabled 1x, DMAEN / DMACFG = 0, NVIC line disabled 1x.
 */
void Ut_Adc_Dma_Deinit_ChannelReleased( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaIrqOffCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_DMA_BITS );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_NvicInactiveCnt );
}


/**
 * \brief   DMA failures are reported by the initialization, the start and the deinitialization.
 *
 * \details
 * 1. Dma_Init fails during Adc_PeriphInit().
 * 2. Initialization succeeds, Dma_Set_DataCount fails during Adc_Set_RegStart().
 * 3. Dma_Set_TransferInactive fails during Adc_Deinit().
 *
 * \par Expected results
 * 1. ADC_REQUEST_ERROR, peripheral deinitialized (ADC_CR = 0).
 * 2. ADC_REQUEST_ERROR, conversion not started, Adc_Get_RegData accepted (no transfer running).
 * 3. ADC_REQUEST_ERROR, DMA requests stay enabled (DMAEN = 1), regulator stays on.
 */
void Ut_Adc_Dma_InitStartDeinitFailure_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );
    adc_Data_t         data         = 0u;

    UtAdc_Ignore_PeriphMocks();
    Dma_Init_IgnoreAndReturn( DMA_REQUEST_ERROR );
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_PeriphInit( &periphConfig ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );

    UtAdc_Reset_Mocks();
    UtAdc_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( &periphConfig ) );

    /* First value of the ignore queue is returned by the next call */
    UtAdc_Reset_Mocks();
    Dma_Set_DataCount_IgnoreAndReturn( DMA_REQUEST_ERROR );
    UtAdc_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_RegStart( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR & ADC_CR_ADSTART );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( UT_ADC_PERIPH, &data ) );

    UtAdc_Reset_Mocks();
    Dma_Set_TransferInactive_IgnoreAndReturn( DMA_REQUEST_ERROR );
    UtAdc_Ignore_PeriphMocks();
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Deinit( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_DMAEN, UT_ADC_REG->CFGR1 & ADC_CFGR1_DMAEN );
    TEST_ASSERT_EQUAL_HEX32( ADC_CR_ADVREGEN, UT_ADC_REG->CR & ADC_CR_ADVREGEN );
}

/* ========================== DATA CONFIGURATION ============================ */

/**
 * \brief   Adc_Set_DataConfig() changes the transfer mode of a disabled ADC.
 *
 * \details Initializes POLL mode without buffer, then:
 * 1. Changes to ISR mode while the ADC is enabled.
 * 2. Disables the ADC, changes to ISR mode with a buffer.
 * 3. Changes to DMA mode.
 *
 * \par Expected results
 * 1. ADC_REQUEST_ERROR, POLL mode kept.
 * 2. ADC_REQUEST_OK, ADC interrupt registered, read back mode ISR.
 * 3. ADC_REQUEST_OK, ADC interrupt line disabled 1x (ISR mode released), Dma_Init 1x, DMAEN = 1,
 *    overrun keeps DR, read back mode DMA.
 */
void Ut_Adc_Set_DataConfig_ChangeMode_NewModeInitialized( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_PeriphConfig_t newConfig    = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_ONE_SHOT_CNT );
    adc_DataConfig_t   dataConfig   = { 0 };

    UtAdc_PeriphInit( &periphConfig );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &newConfig.DataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_POLL, dataConfig.TransferMode );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &newConfig.DataConfig ) );
    TEST_ASSERT_NOT_NULL( utAdc_Isr );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_ISR, dataConfig.TransferMode );

    newConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_DMA, UT_ADC_ONE_SHOT_CNT );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &newConfig.DataConfig ) );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_NvicInactiveCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utAdc_DmaInitCnt );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_DMAEN, UT_ADC_REG->CFGR1 & ( UT_ADC_CFGR1_DMA_BITS | ADC_CFGR1_OVRMOD ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_DataConfig( UT_ADC_PERIPH, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_TRANSFER_MODE_DMA, dataConfig.TransferMode );
}


/**
 * \brief   Adc_Set_DataConfig() rejects a running transfer, an invalid configuration and a failing
 *          release of the previous mode.
 *
 * \details Initializes POLL mode with a buffer of 4 samples and starts the conversion, then:
 * 1. Clears ADEN / ADSTART directly (transfer still running) and changes the configuration.
 * 2. Stops the transfer, changes to ISR mode without buffer, ADC_NULL_PTR configuration, invalid peripheral.
 * 3. Changes to ISR mode, then to POLL mode with failing NVIC line deactivation.
 * 4. Adc_Get_DataConfig with ADC_NULL_PTR pointer.
 *
 * \par Expected results
 * 1. - 2. ADC_REQUEST_ERROR.
 * 3. ISR mode: ADC_REQUEST_OK, POLL mode: ADC_REQUEST_ERROR.
 * 4. ADC_REQUEST_ERROR.
 */
void Ut_Adc_Set_DataConfig_RunningTransferOrInvalid_ReturnsError( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, UT_ADC_ONE_SHOT_CNT );
    adc_PeriphConfig_t newConfig    = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, 0u );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( UT_ADC_PERIPH ) );

    UT_ADC_REG->CR = ADC_CR_ADVREGEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &periphConfig.DataConfig ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &newConfig.DataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( ADC_PERIPH_CNT, &periphConfig.DataConfig ) );

    newConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_ISR, UT_ADC_ONE_SHOT_CNT );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_DataConfig( UT_ADC_PERIPH, &newConfig.DataConfig ) );

    Nvic_Set_PeriphIrq_Inactive_IgnoreAndReturn( NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_DataConfig( UT_ADC_PERIPH, &periphConfig.DataConfig ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( UT_ADC_PERIPH, ADC_NULL_PTR ) );
}

/* ================================= FLAGS ================================== */

/**
 * \brief   Adc_Get_Flag() / Adc_Clear_Flag() map every flag to its ADC_ISR bit.
 *
 * \details For every flag: presets ADC_ISR = flag bit, reads the flag; presets all other bits,
 *          reads the flag; clears the flag. Then invalid parameters.
 *
 * \par Expected results
 * - Flag active with its bit, inactive with all other bits, clear writes only its bit to ADC_ISR.
 * - Invalid peripheral, flag or ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 */
void Ut_Adc_Get_Flag_AllFlags_ReportedAndCleared( void )
{
    adc_FlagState_t flagState = ADC_FLAG_INACTIVE;

    for( adc_FlagId_t flagIdx = ADC_FLAG_REG_EOC; ADC_FLAG_CNT > flagIdx; flagIdx++ )
    {
        UT_ADC_REG->ISR = utAdc_FlagReg[ flagIdx ];
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( UT_ADC_PERIPH, flagIdx, &flagState ) );
        TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, flagState );

        UT_ADC_REG->ISR = ~utAdc_FlagReg[ flagIdx ];
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( UT_ADC_PERIPH, flagIdx, &flagState ) );
        TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, flagState );

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( UT_ADC_PERIPH, flagIdx ) );
        TEST_ASSERT_EQUAL_HEX32( utAdc_FlagReg[ flagIdx ], UT_ADC_REG->ISR );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Flag( ADC_PERIPH_CNT, ADC_FLAG_REG_EOC, &flagState ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Flag( UT_ADC_PERIPH, ADC_FLAG_CNT, &flagState ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Flag( UT_ADC_PERIPH, ADC_FLAG_REG_EOC, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Clear_Flag( ADC_PERIPH_CNT, ADC_FLAG_REG_EOC ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Clear_Flag( UT_ADC_PERIPH, ADC_FLAG_CNT ) );
}

/* ============================ ANALOG WATCH-DOG ============================ */

/**
 * \brief   Adc_AwdInit() configures analog watch-dog 1 for all channels and for one converted channel.
 *
 * \details Initializes the default configuration (channel 10), disables the ADC, then:
 * 1. AWD1 all channels, thresholds 0x100 / 0xE00.
 * 2. AWD1 single channel 10.
 * 3. AWD1 single channel 0 (not converted), channel out of range.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, AWD1EN = 1, AWD1SGL = 0, AWD1TR = HT 0xE00 / LT 0x100.
 * 2. ADC_REQUEST_OK, AWD1CH = 10, AWD1SGL = 1, AWD1EN = 1.
 * 3. ADC_REQUEST_ERROR, ADC_CFGR1 AWD1 bits unchanged.
 */
void Ut_Adc_AwdInit_Awd1_AllAndSingleChannel( void )
{
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t    awdConfig    = { 0 };

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );

    awdConfig.AwdId            = ADC_AWD_1;
    awdConfig.AwdMode          = ADC_AWD_MODE_ALL;
    awdConfig.AwdLowThreshold  = UT_ADC_AWD_LOW_12BIT;
    awdConfig.AwdHighThreshold = UT_ADC_AWD_HIGH_12BIT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_CFGR1_AWD1EN, UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_AWD1_BITS );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWD_TR( UT_ADC_AWD_HIGH_12BIT, UT_ADC_AWD_LOW_12BIT ), UT_ADC_REG->AWD1TR );

    awdConfig.AwdMode      = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelId = UT_ADC_VREF_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWD1_SINGLE( UT_ADC_VREF_CHANNEL ), UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_AWD1_BITS );

    awdConfig.AwdChannelId = UT_ADC_PIN_CHANNEL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    awdConfig.AwdChannelId = ADC_CHANNEL_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWD1_SINGLE( UT_ADC_VREF_CHANNEL ), UT_ADC_REG->CFGR1 & UT_ADC_CFGR1_AWD1_BITS );
}


/**
 * \brief   Adc_AwdInit() configures the channel sets of analog watch-dogs 2 / 3.
 *
 * \details Initializes the sequence channel 10, 15, 16, disables the ADC, then:
 * 1. AWD2 all converted channels, thresholds 0x100 / 0xE00.
 * 2. AWD3 channels 15 and 16.
 * 3. AWD3 empty channel set, AWD2 channel 0 (not converted), AWD2 bit above channel 22.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, AWD2CR = channel bits 10, 15, 16, AWD2TR = HT 0xE00 / LT 0x100.
 * 2. ADC_REQUEST_OK, AWD3CR = channel bits 15, 16.
 * 3. ADC_REQUEST_ERROR, AWD2CR / AWD3CR unchanged.
 */
void Ut_Adc_AwdInit_Awd23_ChannelSets( void )
{
    adc_PeriphConfig_t         periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t            awdConfig    = { 0 };
    const adc_AwdChannelMask_t supplyMask   = ADC_AWD_CHANNEL_MASK_15 | ADC_AWD_CHANNEL_MASK_16;

    periphConfig.RegChannelsCnt = UT_ADC_THREE_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    UT_ADC_VDDA_CHANNEL,
                    ADC_CHANNEL_INPUT_VDDA,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_3,
                    UT_ADC_VSSA_CHANNEL,
                    ADC_CHANNEL_INPUT_VSSA,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );

    awdConfig.AwdId            = ADC_AWD_2;
    awdConfig.AwdMode          = ADC_AWD_MODE_ALL;
    awdConfig.AwdLowThreshold  = UT_ADC_AWD_LOW_12BIT;
    awdConfig.AwdHighThreshold = UT_ADC_AWD_HIGH_12BIT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_AWD_CHANNEL_MASK_10 | supplyMask, UT_ADC_REG->AWD2CR );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWD_TR( UT_ADC_AWD_HIGH_12BIT, UT_ADC_AWD_LOW_12BIT ), UT_ADC_REG->AWD2TR );

    awdConfig.AwdId          = ADC_AWD_3;
    awdConfig.AwdMode        = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelMask = supplyMask;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( supplyMask, UT_ADC_REG->AWD3CR );
    TEST_ASSERT_EQUAL_HEX32( UT_ADC_AWD_TR( UT_ADC_AWD_HIGH_12BIT, UT_ADC_AWD_LOW_12BIT ), UT_ADC_REG->AWD3TR );

    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_NONE;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdId          = ADC_AWD_2;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_0;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    awdConfig.AwdChannelMask = UT_ADC_AWD_MASK_INVALID;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL_HEX32( ADC_AWD_CHANNEL_MASK_10 | supplyMask, UT_ADC_REG->AWD2CR );
    TEST_ASSERT_EQUAL_HEX32( supplyMask, UT_ADC_REG->AWD3CR );
}


/**
 * \brief   Adc_AwdInit() writes channels above the 19 bit CMSIS field to AWDxCR.
 *
 * \details Initializes the sequence channel 10 (VREFINT), channel 22 (PB12) and configures AWD2 for
 *          channel 22.
 *
 * \par Expected results
 * - STM32C011 (no PB12): test ignored.
 * - Other lines: ADC_REQUEST_OK, AWD2CR = channel bit 22.
 */
void Ut_Adc_AwdInit_Awd2Channel22_FullChannelField( void )
{
#if defined(STM32C011xx)
    TEST_IGNORE_MESSAGE( "STM32C011 has no pin of channel 22" );
#else
    adc_PeriphConfig_t periphConfig = UtAdc_Get_PeriphConfig( ADC_TRANSFER_MODE_POLL, 0u );
    adc_AwdConfig_t    awdConfig    = { 0 };

    periphConfig.RegChannelsCnt = UT_ADC_TWO_RANKS;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_2,
                    ADC_CHANNEL_22,
                    ADC_CHANNEL_INPUT_PIN_SINGLE,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    UtAdc_PeriphInit( &periphConfig );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( UT_ADC_PERIPH ) );

    awdConfig.AwdId          = ADC_AWD_2;
    awdConfig.AwdMode        = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_22;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL_HEX32( ADC_AWD_CHANNEL_MASK_22, UT_ADC_REG->AWD2CR );
#endif /* STM32C011xx */
}


/**
 * \brief   Adc_Set_AwdThresholds() aligns the thresholds of the configured resolution to 12 bits.
 *
 * \details Sets 8 bit resolution, then:
 * 1. AWD1 thresholds 0x10 / 0xF0 and read back.
 * 2. AWD1 high threshold 0x100 (above 8 bit).
 * 3. AWD3 thresholds with ADC enabled (writable at any time).
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, AWD1TR = HT 0xF00 / LT 0x100, read back thresholds 0x10 / 0xF0.
 * 2. ADC_REQUEST_ERROR, AWD1TR unchanged.
 * 3. ADC_REQUEST_OK, AWD3TR = HT 0xF00 / LT 0x100.
 */
void Ut_Adc_Set_AwdThresholds_Resolution_ConvertedToRegisterFormat( void )
{
    adc_AwdThreshold_t lowThreshold  = 0u;
    adc_AwdThreshold_t highThreshold = 0u;
    const uint32_t     awdTr         = UT_ADC_AWD_TR( (uint32_t)UT_ADC_AWD_HIGH_8BIT << UT_ADC_AWD_SHIFT_8BIT,
                                                      (uint32_t)UT_ADC_AWD_LOW_8BIT << UT_ADC_AWD_SHIFT_8BIT );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_Resolution( UT_ADC_PERIPH, ADC_RESOLUTION_8BIT ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, UT_ADC_AWD_LOW_8BIT, UT_ADC_AWD_HIGH_8BIT ) );
    TEST_ASSERT_EQUAL_HEX32( awdTr, UT_ADC_REG->AWD1TR );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Get_AwdThresholds( UT_ADC_PERIPH,
                                              ADC_AWD_1,
                                              &lowThreshold,
                                              &highThreshold ) );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_AWD_LOW_8BIT, lowThreshold );
    TEST_ASSERT_EQUAL_HEX16( UT_ADC_AWD_HIGH_8BIT, highThreshold );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, UT_ADC_AWD_LOW_8BIT, UT_ADC_AWD_OVER_8BIT ) );
    TEST_ASSERT_EQUAL_HEX32( awdTr, UT_ADC_REG->AWD1TR );

    UT_ADC_REG->CR = ADC_CR_ADEN;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK,
                       Adc_Set_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_3, UT_ADC_AWD_LOW_8BIT, UT_ADC_AWD_HIGH_8BIT ) );
    TEST_ASSERT_EQUAL_HEX32( awdTr, UT_ADC_REG->AWD3TR );
}


/**
 * \brief   Adc_AwdInit() rejects invalid configurations and an enabled ADC before any register access.
 *
 * \details Without initialization (no channel converted): ADC_NULL_PTR configuration, invalid peripheral,
 *          watch-dog and mode, AWD2 all channels; then ADEN preset with a valid AWD1 configuration.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, ADC_CFGR1, AWD2CR and AWD1TR stay 0.
 */
void Ut_Adc_AwdInit_InvalidOrEnabled_ReturnsErrorWithoutAccess( void )
{
    adc_AwdConfig_t awdConfig = { 0 };

    awdConfig.AwdId   = ADC_AWD_1;
    awdConfig.AwdMode = ADC_AWD_MODE_ALL;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( ADC_PERIPH_CNT, &awdConfig ) );

    awdConfig.AwdId = ADC_AWD_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdId   = ADC_AWD_1;
    awdConfig.AwdMode = ADC_AWD_MODE_CNT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdId   = ADC_AWD_2;
    awdConfig.AwdMode = ADC_AWD_MODE_ALL;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    UT_ADC_REG->CR    = ADC_CR_ADEN;
    awdConfig.AwdId   = ADC_AWD_1;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_AwdInit( UT_ADC_PERIPH, &awdConfig ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->AWD2CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->AWD1TR );
}


/**
 * \brief   Analog watch-dog filter: only "no filter" exists on STM32C0.
 *
 * \details Sets ADC_AWD_FILTER_NONE and ADC_AWD_FILTER_CNT for AWD1, reads the filter of every
 *          watch-dog, then invalid parameters.
 *
 * \par Expected results
 * - NONE: ADC_REQUEST_OK without register access, read back NONE for every watch-dog.
 * - Invalid filter, watch-dog, peripheral or ADC_NULL_PTR pointer: ADC_REQUEST_ERROR.
 */
void Ut_Adc_AwdFilter_OnlyNoneAccepted( void )
{
    adc_AwdFilter_t awdFilter = ADC_AWD_FILTER_CNT;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_1, ADC_AWD_FILTER_NONE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_1, ADC_AWD_FILTER_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdFilter( UT_ADC_PERIPH, ADC_AWD_CNT, ADC_AWD_FILTER_NONE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_AwdFilter( ADC_PERIPH_CNT, ADC_AWD_1, ADC_AWD_FILTER_NONE ) );

    for( adc_AwdId_t awdIdx = ADC_AWD_1; ADC_AWD_CNT > awdIdx; awdIdx++ )
    {
        awdFilter = ADC_AWD_FILTER_CNT;
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdFilter( UT_ADC_PERIPH, awdIdx, &awdFilter ) );
        TEST_ASSERT_EQUAL( ADC_AWD_FILTER_NONE, awdFilter );
    }

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdFilter( UT_ADC_PERIPH, ADC_AWD_1, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdFilter( UT_ADC_PERIPH, ADC_AWD_CNT, &awdFilter ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdFilter( ADC_PERIPH_CNT, ADC_AWD_1, &awdFilter ) );
    UtAdc_Assert_RegsUntouched();
}

/* =========================== INVALID PARAMETERS =========================== */

/**
 * \brief   Read back functions reject invalid parameters.
 *
 * \details Calls every Adc_Get_xxx function with invalid peripheral, invalid channel / watch-dog
 *          and ADC_NULL_PTR pointers.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, no register is written.
 */
void Ut_Adc_Getters_InvalidParameters_ReturnError( void )
{
    adc_Resolution_t      resolution    = ADC_RESOLUTION_CNT;
    adc_ChannelSampling_t samplingTime  = ADC_CHANNEL_SAMPLING_CNT;
    adc_ChannelInput_t    channelInput  = ADC_CHANNEL_INPUT_CNT;
    adc_RegTriggerId_t    triggerSrc    = ADC_REG_TRIGGER_CNT;
    adc_TriggerEdge_t     triggerEdge   = ADC_TRIGGER_EDGE_CNT;
    adc_RegTriggerMode_t  triggerMode   = ADC_REG_TRIGGER_MODE_CNT;
    adc_DataConfig_t      dataConfig    = { 0 };
    adc_Data_t            data          = 0u;
    adc_AwdThreshold_t    lowThreshold  = 0u;
    adc_AwdThreshold_t    highThreshold = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Resolution( ADC_PERIPH_CNT, &resolution ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_Resolution( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_SamplingTime( ADC_PERIPH_CNT, UT_ADC_PIN_CHANNEL, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_SamplingTime( UT_ADC_PERIPH, ADC_CHANNEL_CNT, &samplingTime ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_SamplingTime( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ChannelInput( ADC_PERIPH_CNT, UT_ADC_PIN_CHANNEL, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ChannelInput( UT_ADC_PERIPH, ADC_CHANNEL_CNT, &channelInput ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_ChannelInput( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerSrc( ADC_PERIPH_CNT, &triggerSrc ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerSrc( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerEdge( ADC_PERIPH_CNT, &triggerEdge ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerEdge( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerMode( ADC_PERIPH_CNT, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_TriggerMode( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_DataConfig( ADC_PERIPH_CNT, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_RegData( ADC_PERIPH_CNT, &data ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Get_AwdThresholds( ADC_PERIPH_CNT, ADC_AWD_1, &lowThreshold, &highThreshold ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_CNT, &lowThreshold, &highThreshold ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, ADC_NULL_PTR, &highThreshold ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_AwdThresholds( UT_ADC_PERIPH, ADC_AWD_1, &lowThreshold, ADC_NULL_PTR ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Configuration functions reject invalid parameters.
 *
 * \details Calls the Adc_Set_xxx functions with invalid peripheral and invalid values.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, no register is written, no other module is
 *   called (strict mocks).
 */
void Ut_Adc_Setters_InvalidParameters_ReturnError( void )
{
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_Resolution( ADC_PERIPH_CNT, ADC_RESOLUTION_12BIT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_Resolution( UT_ADC_PERIPH, ADC_RESOLUTION_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( ADC_PERIPH_CNT, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_INPUT_PIN_SINGLE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, ADC_CHANNEL_CNT, ADC_CHANNEL_INPUT_PIN_SINGLE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_ChannelInput( UT_ADC_PERIPH, UT_ADC_PIN_CHANNEL, ADC_CHANNEL_INPUT_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerSrc( ADC_PERIPH_CNT, ADC_REG_TRIGGER_SOFTWARE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerSrc( UT_ADC_PERIPH, ADC_REG_TRIGGER_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( ADC_PERIPH_CNT, ADC_TRIGGER_EDGE_RISING ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerEdge( UT_ADC_PERIPH, ADC_TRIGGER_EDGE_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( ADC_PERIPH_CNT, ADC_REG_TRIGGER_MODE_SINGLE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_TriggerMode( UT_ADC_PERIPH, ADC_REG_TRIGGER_MODE_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_AwdThresholds( ADC_PERIPH_CNT,
                                              ADC_AWD_1,
                                              UT_ADC_AWD_LOW_12BIT,
                                              UT_ADC_AWD_HIGH_12BIT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR,
                       Adc_Set_AwdThresholds( UT_ADC_PERIPH,
                                              ADC_AWD_CNT,
                                              UT_ADC_AWD_LOW_12BIT,
                                              UT_ADC_AWD_HIGH_12BIT ) );

    UtAdc_Assert_RegsUntouched();
}


/**
 * \brief   Private interface of the data transfer handlers rejects invalid parameters.
 *
 * \details Calls the services of Adc.c for the handlers and the handler functions of Adc_Dma.c,
 *          Adc_Isr.c and Adc_Poll.c with invalid peripheral, ADC_NULL_PTR pointers, an invalid error and an
 *          interrupt mask outside EOC / OVR.
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases, no register is written, no other module is
 *   called (strict mocks).
 */
void Ut_Adc_PrivateInterface_InvalidParameters_ReturnError( void )
{
    ADC_TypeDef *       periphReg  = ADC_NULL_PTR;
    adc_XferContext_t * xferCtx    = ADC_NULL_PTR;
    adc_DataConfig_t    dataConfig = { 0 };

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_PeriphReg( ADC_PERIPH_CNT, &periphReg ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_PeriphReg( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_XferContext( ADC_PERIPH_CNT, &xferCtx ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_XferContext( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_XferData( ADC_PERIPH_CNT, UT_ADC_DATA_PATTERN ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_XferHalf( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_XferDone( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_XferError( ADC_PERIPH_CNT, ADC_ERROR_OVERRUN ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_XferError( UT_ADC_PERIPH, ADC_ERROR_CNT ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Check_Config( ADC_PERIPH_CNT, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Check_Config( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Init( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Deinit( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Start( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Start( UT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Stop( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Dma_Stop( UT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Check_Config( ADC_PERIPH_CNT, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Check_Config( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Init( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Deinit( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Set_IrqActive( UT_ADC_PERIPH, ADC_IER_AWD1IE ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Isr_Set_IrqInactive( UT_ADC_PERIPH, ADC_IER_AWD1IE ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Check_Config( ADC_PERIPH_CNT, &dataConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Check_Config( UT_ADC_PERIPH, ADC_NULL_PTR ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Init( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Deinit( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Start( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Stop( ADC_PERIPH_CNT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Poll_Task( ADC_PERIPH_CNT ) );

    UtAdc_Assert_RegsUntouched();
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief HW model of the ADC - called by RegMem after every register store.
 *
 * Calibration ends immediately (DMA request bits at the calibration start are recorded),
 * disable request clears ADEN (counted), stop request clears ADSTART. ADRDY is set while ADEN = 1
 * (counted ADEN writes are ignored first), CCRDY is optionally kept cleared.
 */
static void UtAdc_HwModel( void )
{
    ADC_TypeDef * const adcReg = UT_ADC_REG;
    const uint32_t      cr     = adcReg->CR;

    if( 0u != ( cr & ADC_CR_ADCAL ) )
    {
        utAdc_ModelDmaAtCal = adcReg->CFGR1 & UT_ADC_CFGR1_DMA_BITS;
        (void)__atomic_and_fetch( &adcReg->CR, ~ADC_CR_ADCAL, __ATOMIC_SEQ_CST );
    }
    else
    {
        /* Calibration not requested */
    }

    if( 0u != ( cr & ADC_CR_ADDIS ) )
    {
        utAdc_ModelDisableCnt++;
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

    if( 0u == ( adcReg->CR & ADC_CR_ADEN ) )
    {
        /* ADC disabled - ready flag not set */
    }
    else if( 0u != utAdc_ModelAdenIgnoreCnt )
    {
        /* Enable ignored by the calibration logic */
        utAdc_ModelAdenIgnoreCnt--;
        (void)__atomic_and_fetch( &adcReg->CR, ~ADC_CR_ADEN, __ATOMIC_SEQ_CST );
        (void)__atomic_and_fetch( &adcReg->ISR, ~ADC_ISR_ADRDY, __ATOMIC_SEQ_CST );
    }
    else
    {
        (void)__atomic_or_fetch( &adcReg->ISR, ADC_ISR_ADRDY, __ATOMIC_SEQ_CST );
    }

    if( 0u != utAdc_ModelCcrdyBlock )
    {
        (void)__atomic_and_fetch( &adcReg->ISR, ~ADC_ISR_CCRDY, __ATOMIC_SEQ_CST );
    }
    else
    {
        /* CCRDY is set by the module itself (write of the flag before the channel selection) */
    }
}


/**
 * \brief Starts the ADC HW model.
 */
static void UtAdc_Set_ModelActive( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtAdc_HwModel ) );
}


/**
 * \brief RCC kernel clock stub - SYSCLK utAdc_SysclkHz, HSIKER 48 MHz, other clocks not available.
 */
static rcc_RequestState_t UtAdc_RccGetClkStub( rcc_PeriphId_t periphId, rcc_FreqHz_t * const periphClk, int callCnt )
{
    rcc_RequestState_t retState = RCC_REQUEST_ERROR;

    (void)callCnt;

    if( RCC_PERIPH_ADC_SYSCLK == periphId )
    {
        *periphClk = utAdc_SysclkHz;
        retState   = RCC_REQUEST_OK;
    }
    else if( RCC_PERIPH_ADC_HSIKER == periphId )
    {
        *periphClk = UT_ADC_HSIKER_HZ;
        retState   = RCC_REQUEST_OK;
    }
    else
    {
        *periphClk = 0u;
        retState   = RCC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief RCC bus clock stub - HCLK utAdc_HclkHz, PCLK 24 MHz.
 */
static rcc_RequestState_t UtAdc_RccGetBusClkStub( rcc_ClkBusId_t clkBusId,
                                                  rcc_FreqHz_t * const clkBusFreq,
                                                  int callCnt )
{
    (void)callCnt;

    if( RCC_CLK_BUS_AHB == clkBusId )
    {
        *clkBusFreq = utAdc_HclkHz;
    }
    else
    {
        *clkBusFreq = UT_ADC_PCLK_HZ;
    }

    return ( RCC_REQUEST_OK );
}


/**
 * \brief RCC bus divider stub - AHB utAdc_AhbDiv, APB utAdc_ApbDiv.
 */
static rcc_RequestState_t UtAdc_RccGetBusDivStub( rcc_ClkBusId_t clkBusId,
                                                  rcc_ClkBusDiv_t * const clkBusDivider,
                                                  int callCnt )
{
    (void)callCnt;

    if( RCC_CLK_BUS_AHB == clkBusId )
    {
        *clkBusDivider = utAdc_AhbDiv;
    }
    else
    {
        *clkBusDivider = utAdc_ApbDiv;
    }

    return ( RCC_REQUEST_OK );
}


/**
 * \brief GPIO initialization stub - stores the pin configurations.
 */
static gpio_RequestState_t UtAdc_GpioInitStub( gpio_Config_t *gpioConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( gpioConfig );

    if( UT_ADC_GPIO_CAPTURE_CNT > utAdc_GpioInitCnt )
    {
        utAdc_GpioConfig[ utAdc_GpioInitCnt ] = *gpioConfig;
    }
    else
    {
        /* Capture buffer full - only counted */
    }

    utAdc_GpioInitCnt++;

    return ( GPIO_REQUEST_OK );
}


/**
 * \brief NVIC handler registration stub - stores ISR of the ADC and its line.
 */
static nvic_RequestState_t UtAdc_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                     const nvic_IsrCallback_t irqHandler,
                                                     int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( irqHandler );

    utAdc_Isr      = irqHandler;
    utAdc_IsrIrqId = irqId;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief NVIC priority stub - stores the priority.
 */
static nvic_RequestState_t UtAdc_NvicSetPrioStub( nvic_PeriphIrqList_t irqId, nvic_IrqPrio_t irqPrio, int callCnt )
{
    (void)irqId;
    (void)callCnt;

    utAdc_IsrPrio = irqPrio;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief NVIC line deactivation stub - counts deactivations.
 */
static nvic_RequestState_t UtAdc_NvicSetInactiveStub( nvic_PeriphIrqList_t irqId, int callCnt )
{
    (void)irqId;
    (void)callCnt;

    utAdc_NvicInactiveCnt++;

    return ( NVIC_REQUEST_OK );
}


/**
 * \brief DMA default configuration stub - zeroed configuration.
 */
static dma_RequestState_t UtAdc_DmaDefaultStub( dma_ConfigStruct_t * const dmaConfig, int callCnt )
{
    (void)callCnt;

    (void)memset( dmaConfig, 0, sizeof( dma_ConfigStruct_t ) );

    return ( DMA_REQUEST_OK );
}


/**
 * \brief DMA initialization stub - stores the channel configuration (incl. callbacks).
 */
static dma_RequestState_t UtAdc_DmaInitStub( dma_ConfigStruct_t * const dmaConfig, int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_NOT_NULL( dmaConfig );

    utAdc_DmaConfig = *dmaConfig;
    utAdc_DmaInitCnt++;

    return ( DMA_REQUEST_OK );
}


/**
 * \brief Dma_Set_InterruptInactive() stub counting the calls (DMA channel released).
 */
static dma_RequestState_t UtAdc_DmaIrqOffStub( dma_PeriphId_t dmaBus, dma_ChannelId_t dmaChannel, int callCnt )
{
    (void)dmaBus;
    (void)dmaChannel;
    (void)callCnt;

    utAdc_DmaIrqOffCnt++;

    return ( DMA_REQUEST_OK );
}


/**
 * \brief Installs the RCC clock read back stubs (kernel clock, bus clock, bus divider).
 */
static void UtAdc_Set_RccStubs( void )
{
    Rcc_Get_PeriphClk_StubWithCallback( UtAdc_RccGetClkStub );
    Rcc_Get_ClkBusClk_StubWithCallback( UtAdc_RccGetBusClkStub );
    Rcc_Get_ClkBusDivider_StubWithCallback( UtAdc_RccGetBusDivStub );
}


/**
 * \brief Ignores all calls of RCC / NVIC / GPIO / DMA functions used by the module.
 */
static void UtAdc_Ignore_PeriphMocks( void )
{
    UtAdc_Set_RccStubs();
    Rcc_Set_PeriphActive_IgnoreAndReturn( RCC_REQUEST_OK );
    Rcc_Set_PeriphInactive_IgnoreAndReturn( RCC_REQUEST_OK );
    Gpio_Init_StubWithCallback( UtAdc_GpioInitStub );
    Nvic_Set_PeriphIrq_Handler_StubWithCallback( UtAdc_NvicSetHandlerStub );
    Nvic_Set_PeriphIrq_Prio_StubWithCallback( UtAdc_NvicSetPrioStub );
    Nvic_Set_PeriphIrq_Active_IgnoreAndReturn( NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_StubWithCallback( UtAdc_NvicSetInactiveStub );
    Dma_Get_DefaultConfig_StubWithCallback( UtAdc_DmaDefaultStub );
    Dma_Init_StubWithCallback( UtAdc_DmaInitStub );
    Dma_Set_TransferActive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferInactive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_MemoryAddr_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_DataCount_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferCompleteIrqActive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferCompleteIrqInactive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_HalfTransferIrqActive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_HalfTransferIrqInactive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferErrorIrqActive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_TransferErrorIrqInactive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_InterruptActive_IgnoreAndReturn( DMA_REQUEST_OK );
    Dma_Set_InterruptInactive_StubWithCallback( UtAdc_DmaIrqOffStub );
}


/**
 * \brief Removes all expectations and ignores of the mocks.
 */
static void UtAdc_Reset_Mocks( void )
{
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
 * \brief Releases static module context of the previous test (clock source, channel inputs,
 *        sampling time registers, data handling) and re-initializes the mocks. Registers must
 *        be zeroed.
 */
static void UtAdc_Release( void )
{
    utAdc_SysclkHz = UT_ADC_SYSCLK_HZ;
    utAdc_HclkHz   = UT_ADC_HCLK_HZ;
    utAdc_AhbDiv   = (rcc_ClkBusDiv_t)RCC_AHB_DIVIDER_1;
    utAdc_ApbDiv   = (rcc_ClkBusDiv_t)RCC_APB_DIVIDER_1;

    UtAdc_Ignore_PeriphMocks();

    for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        (void)Adc_Deinit( periphIdx );
    }

    (void)Adc_Set_ClockSource( ADC_CLK_SRC_SYSCLK );

    UtAdc_Reset_Mocks();
}


/**
 * \brief Returns ADC1 configuration: one regular VREFINT channel (160.5 cycles), software trigger.
 *
 * \param xferMode   [in]: Data transfer mode
 * \param bufferSize [in]: Count of samples of data buffer (0 - no buffer)
 */
static adc_PeriphConfig_t UtAdc_Get_PeriphConfig( adc_TransferMode_t xferMode, adc_BufferSize_t bufferSize )
{
    adc_PeriphConfig_t periphConfig = { 0 };

    periphConfig.PeriphId       = UT_ADC_PERIPH;
    periphConfig.Resolution     = ADC_RESOLUTION_12BIT;
    periphConfig.RegTriggerMode = ADC_REG_TRIGGER_MODE_SINGLE;
    periphConfig.RegTriggerEdge = ADC_TRIGGER_EDGE_RISING;
    periphConfig.RegTriggerId   = ADC_REG_TRIGGER_SOFTWARE;
    periphConfig.RegChannelsCnt = 1u;
    UtAdc_Set_Rank( &periphConfig,
                    ADC_REG_SEQUENCE_1,
                    UT_ADC_VREF_CHANNEL,
                    ADC_CHANNEL_INPUT_VREF,
                    ADC_CHANNEL_SAMPLING_160_5_CYCLES );

    periphConfig.DataConfig.TransferMode             = xferMode;
    periphConfig.DataConfig.BufferSize               = bufferSize;
    periphConfig.DataConfig.BufferMode               = ADC_BUFFER_MODE_ONE_SHOT;
    periphConfig.DataConfig.DmaPeriphId              = ADC_DMA_PERIPH_1;
    periphConfig.DataConfig.DmaChannelId             = ADC_DMA_CHANNEL_1;
    periphConfig.DataConfig.DmaPriority              = ADC_DMA_PRIORITY_LOW;
    periphConfig.DataConfig.IrqPriority              = UT_ADC_PRIO;
    periphConfig.DataConfig.HalfTransferCallback     = UtAdc_HalfCallback;
    periphConfig.DataConfig.TransferCompleteCallback = UtAdc_CompleteCallback;
    periphConfig.DataConfig.ErrorCallback            = UtAdc_ErrorCallback;

    if( 0u < bufferSize )
    {
        periphConfig.DataConfig.DataBuffer = utAdc_Buffer;
    }
    else
    {
        periphConfig.DataConfig.DataBuffer = ADC_NULL_PTR;
    }

    return ( periphConfig );
}


/**
 * \brief Sets the channel of a rank of the regular sequence.
 *
 * \param periphConfig    [in/out]: Peripheral configuration
 * \param rankId          [in]: Rank (slot of RegChannels[])
 * \param channelId       [in]: Channel
 * \param channelInput    [in]: Channel input
 * \param channelSampling [in]: Sampling time
 */
static void UtAdc_Set_Rank( adc_PeriphConfig_t * const periphConfig,
                            adc_RegSequenceId_t rankId,
                            adc_ChannelId_t channelId,
                            adc_ChannelInput_t channelInput,
                            adc_ChannelSampling_t channelSampling )
{
    periphConfig->RegChannels[ rankId ].ChannelId       = channelId;
    periphConfig->RegChannels[ rankId ].ChannelInput    = channelInput;
    periphConfig->RegChannels[ rankId ].ChannelSampling = channelSampling;
}


/**
 * \brief Initializes ADC1 with HW model and ignored RCC / GPIO / NVIC / DMA calls.
 *
 * \param periphConfig [in]: Peripheral configuration
 */
static void UtAdc_PeriphInit( adc_PeriphConfig_t * const periphConfig )
{
    UtAdc_Ignore_PeriphMocks();
    UtAdc_Set_ModelActive();

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_PeriphInit( periphConfig ) );
}


/**
 * \brief Presets enabled and ready ADC1 (regulator on).
 */
static void UtAdc_Set_Enabled( void )
{
    UT_ADC_REG->CR  = ADC_CR_ADVREGEN | ADC_CR_ADEN;
    UT_ADC_REG->ISR = ADC_ISR_ADRDY;
}


/**
 * \brief Calls the captured ADC ISR with given ISR register flags.
 *
 * \param isrFlags [in]: Value of the ISR register
 */
static void UtAdc_Call_Isr( uint32_t isrFlags )
{
    TEST_ASSERT_NOT_NULL_MESSAGE( utAdc_Isr, "ADC ISR not registered" );

    UT_ADC_REG->ISR = isrFlags;
    utAdc_Isr();
}


/**
 * \brief Checks that the configuration registers of the ADC were not written.
 */
static void UtAdc_Assert_RegsUntouched( void )
{
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->IER );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR1 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CFGR2 );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->SMPR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_REG->CHSELR );
    TEST_ASSERT_EQUAL_HEX32( 0u, UT_ADC_COMMON->CCR );
}


/** \brief Half transfer callback */
static void UtAdc_HalfCallback( void )
{
    utAdc_HalfCnt++;
}


/** \brief Transfer complete callback */
static void UtAdc_CompleteCallback( void )
{
    utAdc_CompleteCnt++;
}


/**
 * \brief Transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void UtAdc_ErrorCallback( adc_ErrorId_t errorId )
{
    utAdc_LastError = errorId;
    utAdc_ErrorCnt++;
}
