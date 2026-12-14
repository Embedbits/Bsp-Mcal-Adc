/**
 * \author Mr.Nobody
 * \file ItTest_Adc.c
 * \ingroup Adc
 * \brief Integration tests of Analog-to-digital converter (ADC) module on target (STM32C0).
 *
 * Adc module runs on the MCU together with real RCC, NVIC, GPIO and DMA modules
 * and hardware. Tests verify behavior which cannot be verified by unit tests
 * (emulated registers): calibration, conversion of internal channels, resolution,
 * sequencer modes and scan direction, common sampling times, data transfer in
 * polling, interrupt and DMA mode, discontinuous mode, analog watchdogs, start /
 * stop of continuous conversion and clock configuration.
 *
 * No external wiring is used - only internal channels are converted:
 * - VREFINT (channel 10) - VREF+ is calculated with the factory calibration value
 *   VREFINT_CAL and must be within the supply range of the device.
 * - temperature sensor (channel 9) - the sensor voltage is compared with the voltage
 *   of the factory calibration value TS_CAL1 (30 degree C). STM32C0 has no TS_CAL2 and
 *   no STM32C0 datasheet (sensor slope) is available: the window covers the room
 *   temperature for the sensor slopes of the STM32 devices.
 * - VDDA (channel 15) and VSSA (channel 16) - full scale and zero (VREF+ is connected
 *   to VDDA internally on packages without VREF+ pin, RM0490 Rev 6 5.1.1). Their
 *   distinct results show the order of the converted ranks.
 *
 * Default clock of StartUp: SYSCLK = HCLK = PCLK = 48 MHz (HSISYS), HSIKER 16 MHz.
 * ADC clock of the tests: SYSCLK / 2 = 24 MHz.
 *
 * Used resources: ADC1, DMA1 channel 1 (DMA mode).
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Adc_Port.h"                       /* Module under test              */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void         ItAdc_Get_Config        ( adc_Config_t * const config,
                                              adc_TransferMode_t transferMode,
                                              adc_BufferSize_t bufferSize,
                                              adc_BufferMode_t bufferMode,
                                              adc_RegTriggerMode_t triggerMode );
static void         ItAdc_Add_RegChannel    ( adc_Config_t * const config,
                                              adc_ChannelId_t channelId,
                                              adc_ChannelInput_t channelInput,
                                              adc_ChannelSampling_t channelSampling );
static void         ItAdc_Clear_Buffer      ( void );
static void         ItAdc_Wait              ( volatile const uint32_t * const counter, uint32_t expectedCnt );
static void         ItAdc_Wait_Sample       ( uint32_t sampleIdx );
static void         ItAdc_Poll              ( uint32_t loopCnt );
static uint32_t     ItAdc_Check_VrefPlus    ( adc_Data_t vrefRaw12 );
static void         ItAdc_Check_Temp        ( adc_Data_t tempRaw12, uint32_t vrefPlus_mV );
static void         ItAdc_Check_Rails       ( adc_Data_t vddaRaw12, adc_Data_t vssaRaw12 );

static void         ItAdc_HalfCallback      ( void );
static void         ItAdc_CompleteCallback  ( void );
static void         ItAdc_ErrorCallback     ( adc_ErrorId_t errorId );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** ADC peripheral under test */
#define IT_ADC_PERIPH                       ( ADC_PERIPH_1 )

/** Internal channels of ADC1 (RM0490 Rev 6 16.4.8) */
#define IT_ADC_CH_TEMP                      ( ADC_CHANNEL_9 )
#define IT_ADC_CH_VREF                      ( ADC_CHANNEL_10 )
#define IT_ADC_CH_VDDA                      ( ADC_CHANNEL_15 )
#define IT_ADC_CH_VSSA                      ( ADC_CHANNEL_16 )

/** Channel without an internal signal */
#define IT_ADC_CH_NO_INTERNAL               ( ADC_CHANNEL_3 )

/** Sampling time satisfying the minimum of the internal channels (TEMP 5 us, VREFINT 4 us):
 *  160.5 cycles = 6.7 us at 24 MHz, 10 us at 16 MHz */
#define IT_ADC_SAMPLING                     ( ADC_CHANNEL_SAMPLING_160_5_CYCLES )

/** Sampling time below the minimum of VREFINT (39.5 cycles = 1.6 us at 24 MHz) */
#define IT_ADC_SAMPLING_TOO_SHORT           ( ADC_CHANNEL_SAMPLING_39_5_CYCLES )

/** Short sampling times of the supply channels VDDA / VSSA (no minimum) */
#define IT_ADC_SAMPLING_SHORT               ( ADC_CHANNEL_SAMPLING_1_5_CYCLES )
#define IT_ADC_SAMPLING_SHORT_2             ( ADC_CHANNEL_SAMPLING_3_5_CYCLES )

/** ADC clock of the tests: SYSCLK / 2 (24 MHz, within 0.14 - 35 MHz) */
#define IT_ADC_CLK_SRC                      ( ADC_CLK_SRC_SYSCLK )
#define IT_ADC_CLK_DIV                      ( ADC_CLK_DIV_2 )

/** ADC / DMA interrupt priority (Cortex-M0+: 0 - 3) */
#define IT_ADC_IRQ_PRIO                     ( 2u )

/** Plausible VREF+ calculated from VREFINT [mV]: BOR level 1 (about 2.0 V, RM0490 Rev 6 PWR) up to 3.6 V
 *  (NUCLEO boards: 3.3 V) */
#define IT_ADC_VREFP_MIN_MV                 ( 2000u )
#define IT_ADC_VREFP_MAX_MV                 ( 3600u )

/** Window of the temperature sensor voltage around the voltage of TS_CAL1 (30 degree C) [mV]: +-150 mV are
 *  +-50 - 60 degree C for the sensor slopes of the STM32 devices (2.5 - 3 mV / degree C) */
#define IT_ADC_TEMP_VOLT_TOL_MV             ( 150u )

/** Maximal difference of repeated conversions of the same signal [LSB, 12-bit] */
#define IT_ADC_NOISE_LSB                    ( 40u )

/** Maximal distance of the VDDA result from the full scale and of the VSSA result from zero [LSB, 12-bit] */
#define IT_ADC_RAIL_TOL_LSB                 ( 64u )

/** Full scale and middle of a 12-bit result [LSB] */
#define IT_ADC_FULL_SCALE_12BIT             ( 4095u )
#define IT_ADC_MID_SCALE_12BIT              ( 2048u )

/** Full scale of an 8-bit result [LSB] and shift of an 8-bit result to 12 bits */
#define IT_ADC_FULL_SCALE_8BIT              ( 255u )
#define IT_ADC_8BIT_TO_12BIT_SHIFT          ( 4u )

/** Maximal difference of an 8-bit result shifted to 12 bits from the 12-bit result [LSB, 12-bit]:
 *  one 8-bit step (16 LSB) and noise */
#define IT_ADC_RES_8BIT_TOL_LSB             ( 64u )

/** Watch-dog thresholds [LSB, 12-bit] around VREFINT (about 1380 - 2480 LSB for VREF+ 3.6 - 2.0 V) */
#define IT_ADC_AWD_LOW_LSB                  ( 100u )
#define IT_ADC_AWD_HIGH_LSB                 ( 4000u )

/** Data buffer size */
#define IT_ADC_BUF_SIZE                     ( 8u )

/** Value of a data buffer item which was not written by the module */
#define IT_ADC_BUF_EMPTY                    ( 0xFFFFu )

/** Buffer indexes of the results of the sequence ranks */
#define IT_ADC_RANK_1                       ( 0u )
#define IT_ADC_RANK_2                       ( 1u )
#define IT_ADC_RANK_3                       ( 2u )
#define IT_ADC_RANK_4                       ( 3u )

/** Sequence lengths (buffer sizes) of the tests */
#define IT_ADC_TWO_RANKS                    ( 2u )
#define IT_ADC_THREE_RANKS                  ( 3u )
#define IT_ADC_FOUR_RANKS                   ( 4u )

/** Count of conversions of the manual polling test */
#define IT_ADC_MANUAL_CONV_CNT              ( 3u )

/** Count of circular buffer completions waited for */
#define IT_ADC_CIRCULAR_CNT                 ( 3u )

/** Maximal count of wait loop iterations (Adc_Task called) */
#define IT_ADC_WAIT_LOOPS                   ( 1000000u )

/** Count of Adc_Task calls after a discontinuous conversion - takes far longer than several conversions */
#define IT_ADC_IDLE_LOOPS                   ( 20000u )

/* ============================== MACROS ==================================== */

/* ========================== LOCAL VARIABLES =============================== */

/** Conversion results */
static adc_Data_t               itAdc_Buffer[ IT_ADC_BUF_SIZE ];

/** Counts of callback calls */
static volatile uint32_t        itAdc_HalfCnt;
static volatile uint32_t        itAdc_CompleteCnt;
static volatile uint32_t        itAdc_ErrorCnt;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    itAdc_HalfCnt     = 0u;
    itAdc_CompleteCnt = 0u;
    itAdc_ErrorCnt    = 0u;

    ItAdc_Clear_Buffer();
}


void tearDown( void )
{
    /* Every test case runs after system reset */
}

/* =============================== TESTS ==================================== */

/*------------------------------ Configuration -------------------------------*/

/**
 * \brief   Adc_Init() on target configures the ADC clock.
 *
 * \details Initializes the module with clock SYSCLK / 2 and one regular VREFINT channel
 *          (polling mode), then reads the clock configuration back.
 *
 * \par Expected results
 * - Adc_Init() returns ADC_REQUEST_OK.
 * - Clock source reads back SYSCLK, clock divider reads back 2.
 */
void It_Adc_Init_ClockConfiguration_ReadBack( void )
{
    adc_Config_t config;
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
    TEST_ASSERT_EQUAL( IT_ADC_CLK_SRC, clkSrc );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
    TEST_ASSERT_EQUAL( IT_ADC_CLK_DIV, clkDiv );
}


/**
 * \brief   Adc_Init() on target rejects invalid configurations.
 *
 * \details Calls Adc_Init() with:
 * 1. ADC_NULL_PTR configuration,
 * 2. VREFINT with 39.5 cycles sampling time (1.6 us, below the VREFINT minimum 4 us),
 * 3. SYSCLK / 1 (48 MHz, ADC clock above the maximum 35 MHz),
 * 4. PCLK / 1 (48 MHz, above the maximum),
 * 5. VREFINT input on channel 3 (channel without internal connection),
 * 6. sequence VDDA (15), VREFINT (10), VSSA (16) - channels above 14 neither ascending nor descending,
 * 7. sequence VREFINT, VDDA, VSSA with 3 different sampling times (2 common sampling times only).
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned in all cases.
 */
void It_Adc_Init_InvalidConfig_ReturnsError( void )
{
    adc_Config_t config;

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( ADC_NULL_PTR ) );

    /* Sampling time below the minimum of VREFINT */
    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING_TOO_SHORT );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    /* ADC clock above the maximum - asynchronous and synchronous clock */
    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    config.ClockDivider = ADC_CLK_DIV_1;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    config.ClockSource = ADC_CLK_SRC_PCLK;
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    /* Internal signal on a channel without the connection */
    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_NO_INTERNAL, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    /* Sequence the sequencer can not convert */
    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_THREE_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    /* Third different sampling time */
    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_THREE_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING_SHORT );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING_SHORT_2 );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );
}


/**
 * \brief   Adc_Deinit() on target allows new initialization of the peripheral.
 *
 * \details
 * 1. Initializes ADC1 (VREFINT, polling mode).
 * 2. Initializes it again while enabled.
 * 3. Deinitializes ADC1 and initializes it again.
 * 4. Starts regular conversion and waits for transfer complete (Adc_Task polled).
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK.
 * 2. ADC_REQUEST_ERROR - clock configuration is refused for the enabled ADC.
 * 3. ADC_REQUEST_OK for both calls.
 * 4. Transfer complete callback is called once, VREF+ within 2.0 - 3.6 V.
 */
void It_Adc_Deinit_InitializedPeripheral_InitializationPossibleAgain( void )
{
    adc_Config_t config;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    /* Peripheral is enabled - clock configuration is refused */
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( IT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
}


/**
 * \brief   Every ADC clock source converts after reinitialization (kernel clock multiplexer
 *          released by the module).
 *
 * \details For SYSCLK / 2 (24 MHz), HSIKER / 1 (16 MHz) and PCLK / 2 (24 MHz, synchronous clock):
 *          initializes ADC1 with VREFINT in polling mode, converts it and deinitializes ADC1.
 *
 * \note    Regression of the STM32H5 module bug AB#1043 (previous source never released, RCC
 *          changes the multiplexer of a released clock only).
 *
 * \par Expected results
 * - Every initialization ADC_REQUEST_OK, clock source and divider read back as configured.
 * - Every conversion gives VREF+ within 2.0 - 3.6 V, no error callback.
 */
void It_Adc_Set_ClockSource_AllSources_ConversionsValid( void )
{
    static const adc_ClkSrc_t clkSrcLut[ ADC_CLK_SRC_CNT ] =
    {
        ADC_CLK_SRC_SYSCLK, ADC_CLK_SRC_HSIKER, ADC_CLK_SRC_PCLK
    };
    static const adc_ClkDiv_t clkDivLut[ ADC_CLK_SRC_CNT ] =
    {
        ADC_CLK_DIV_2, ADC_CLK_DIV_1, ADC_CLK_DIV_2
    };
    adc_Config_t config;
    adc_ClkSrc_t clkSrc = ADC_CLK_SRC_CNT;
    adc_ClkDiv_t clkDiv = ADC_CLK_DIV_CNT;

    for( uint32_t srcIdx = 0u; (uint32_t)ADC_CLK_SRC_CNT > srcIdx; srcIdx++ )
    {
        ItAdc_Get_Config( &config,
                          ADC_TRANSFER_MODE_POLL,
                          1u,
                          ADC_BUFFER_MODE_ONE_SHOT,
                          ADC_REG_TRIGGER_MODE_SINGLE );
        ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
        config.ClockSource  = clkSrcLut[ srcIdx ];
        config.ClockDivider = clkDivLut[ srcIdx ];
        itAdc_CompleteCnt   = 0u;
        ItAdc_Clear_Buffer();

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockSource( &clkSrc ) );
        TEST_ASSERT_EQUAL( clkSrcLut[ srcIdx ], clkSrc );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_ClockDivider( &clkDiv ) );
        TEST_ASSERT_EQUAL( clkDivLut[ srcIdx ], clkDiv );

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
        ItAdc_Wait( &itAdc_CompleteCnt, 1u );
        TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
        (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( IT_ADC_PERIPH ) );
    }

    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
}


/**
 * \brief   The injected group functions are refused - STM32C0 has no injected group.
 *
 * \details Initializes ADC1 (VREFINT, polling mode), then calls Adc_Set_InjStart(),
 *          Adc_Set_InjStop() and Adc_Get_InjData().
 *
 * \par Expected results
 * - ADC_REQUEST_ERROR is returned by all three functions.
 * - A regular conversion afterwards completes (ADC state not changed).
 */
void It_Adc_Set_InjStart_NoInjectedGroup_ReturnsError( void )
{
    adc_Config_t config;
    adc_Data_t   injData = 0u;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStart( IT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Set_InjStop( IT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_ERROR, Adc_Get_InjData( IT_ADC_PERIPH, ADC_INJ_SEQUENCE_1, &injData ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
}

/*-------------------------- Conversion of signals ---------------------------*/

/**
 * \brief   Polling conversion of VREFINT gives a plausible VREF+.
 *
 * \details Initializes ADC1 with VREFINT in polling mode (12-bit, one-shot buffer of 1
 *          sample), starts the conversion and polls Adc_Task() until transfer complete.
 *          VREF+ is calculated with the factory value VREFINT_CAL.
 *
 * \par Expected results
 * - Transfer complete callback 1x, no error callback.
 * - VREF+ within 2.0 - 3.6 V.
 */
void It_Adc_Set_RegStart_VrefPoll_VrefPlusInSupplyRange( void )
{
    adc_Config_t config;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
}


/**
 * \brief   Manual polling: software conversion started repeatedly, result read by Adc_Get_RegData().
 *
 * \details Polling mode without buffer, 3x: start, wait for the EOC flag, read data.
 *
 * \par Expected results
 * - EOC flag active after every start, the data give VREF+ within 2.0 - 3.6 V.
 * - EOC flag cleared by reading of the data.
 */
void It_Adc_Get_RegData_ManualPolling_RepeatedSoftwareStart( void )
{
    adc_Config_t    config;
    adc_FlagState_t eocFlag = ADC_FLAG_INACTIVE;
    adc_Data_t      data    = 0u;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 0u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    config.PeriphConfig[ IT_ADC_PERIPH ].DataConfig.DataBuffer = ADC_NULL_PTR;
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    for( uint32_t convIdx = 0u; IT_ADC_MANUAL_CONV_CNT > convIdx; convIdx++ )
    {
        eocFlag = ADC_FLAG_INACTIVE;

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );

        for( uint32_t loopIdx = 0u; IT_ADC_WAIT_LOOPS > loopIdx; loopIdx++ )
        {
            TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOC, &eocFlag ) );

            if( ADC_FLAG_ACTIVE == eocFlag )
            {
                break;
            }
            else
            {
                /* Conversion is ongoing */
            }
        }

        TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, eocFlag );
        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_RegData( IT_ADC_PERIPH, &data ) );
        (void)ItAdc_Check_VrefPlus( data );

        TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOC, &eocFlag ) );
        TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, eocFlag );
    }
}


/**
 * \brief   8-bit resolution on target scales the conversion result.
 *
 * \details Initializes ADC1 with VREFINT (12-bit, polling mode) and converts it, then
 *          disables the ADC, sets 8-bit resolution, enables the ADC and converts VREFINT again.
 *
 * \par Expected results
 * - Resolution reads back 8-bit, the ADC is enabled again.
 * - The 8-bit result is at most 255; shifted to 12 bits it differs from the 12-bit result by at
 *   most 64 LSB (one 8-bit step and noise).
 */
void It_Adc_Set_Resolution_8Bit_ResultScaled( void )
{
    adc_Config_t     config;
    adc_Resolution_t resolution = ADC_RESOLUTION_12BIT;
    adc_Data_t       raw12      = 0u;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    raw12 = itAdc_Buffer[ IT_ADC_RANK_1 ];

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_Resolution( IT_ADC_PERIPH, ADC_RESOLUTION_8BIT ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Resolution( IT_ADC_PERIPH, &resolution ) );
    TEST_ASSERT_EQUAL( ADC_RESOLUTION_8BIT, resolution );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    itAdc_CompleteCnt = 0u;
    ItAdc_Clear_Buffer();
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );

    TEST_ASSERT_LESS_OR_EQUAL_UINT16( IT_ADC_FULL_SCALE_8BIT, itAdc_Buffer[ IT_ADC_RANK_1 ] );
    TEST_ASSERT_UINT32_WITHIN( IT_ADC_RES_8BIT_TOL_LSB,
                               raw12,
                               (uint32_t)itAdc_Buffer[ IT_ADC_RANK_1 ] << IT_ADC_8BIT_TO_12BIT_SHIFT );
}


/**
 * \brief   Fully configurable sequencer converts the ranks in the given order (ISR mode).
 *
 * \details Initializes ADC1 in ISR mode with a buffer of 3 samples and the regular sequence
 *          VREFINT (10), temperature sensor (9), VREFINT (10) - up to 8 ranks of channels 0 - 14
 *          (CHSELRMOD = 1, repeated channel), starts the conversion and waits for transfer complete.
 *
 * \par Expected results
 * - Transfer complete callback 1x, no error callback.
 * - Ranks 1 and 3: VREF+ within 2.0 - 3.6 V, both results differ by at most 40 LSB.
 * - Rank 2: temperature sensor voltage within +-150 mV of the TS_CAL1 voltage (30 degree C).
 */
void It_Adc_Set_RegStart_ConfigurableSequenceIsr_RanksInGivenOrder( void )
{
    adc_Config_t config;
    uint32_t     vrefPlus_mV = 0u;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_ISR,
                      IT_ADC_THREE_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_TEMP, ADC_CHANNEL_INPUT_TEMP, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );

    vrefPlus_mV = ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
    TEST_ASSERT_UINT16_WITHIN( IT_ADC_NOISE_LSB, itAdc_Buffer[ IT_ADC_RANK_1 ], itAdc_Buffer[ IT_ADC_RANK_3 ] );
    ItAdc_Check_Temp( itAdc_Buffer[ IT_ADC_RANK_2 ], vrefPlus_mV );
}


/**
 * \brief   Channel bitmap sequence converts the channels in the scan direction given by the
 *          order of the ranks (DMA mode).
 *
 * \details Sequences with channels above 14 use the channel bitmap (CHSELRMOD = 0), DMA mode,
 *          one shot buffer of 4 samples:
 *          1. ascending sequence temperature sensor (9), VREFINT (10), VDDA (15), VSSA (16),
 *          2. after Adc_Deinit() the descending sequence VSSA (16), VDDA (15), VREFINT (10),
 *             temperature sensor (9).
 *
 * \par Expected results
 * - Transfer complete callback 1x per sequence, no error callback.
 * - Results in the order of the ranks: VDDA within 64 LSB of the full scale, VSSA at most 64 LSB,
 *   VREF+ within 2.0 - 3.6 V, temperature sensor voltage within +-150 mV of the TS_CAL1 voltage.
 */
void It_Adc_Set_RegStart_BitmapSequenceDma_ScanDirectionByOrder( void )
{
    adc_Config_t config;
    uint32_t     vrefPlus_mV = 0u;

    /* 1. Ascending channels - forward scan */
    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_DMA,
                      IT_ADC_FOUR_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_TEMP, ADC_CHANNEL_INPUT_TEMP, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );

    vrefPlus_mV = ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_2 ] );
    ItAdc_Check_Temp( itAdc_Buffer[ IT_ADC_RANK_1 ], vrefPlus_mV );
    ItAdc_Check_Rails( itAdc_Buffer[ IT_ADC_RANK_3 ], itAdc_Buffer[ IT_ADC_RANK_4 ] );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Deinit( IT_ADC_PERIPH ) );

    /* 2. Descending channels - backward scan */
    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_DMA,
                      IT_ADC_FOUR_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_TEMP, ADC_CHANNEL_INPUT_TEMP, IT_ADC_SAMPLING );
    ItAdc_Clear_Buffer();
    itAdc_CompleteCnt = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );

    ItAdc_Check_Rails( itAdc_Buffer[ IT_ADC_RANK_2 ], itAdc_Buffer[ IT_ADC_RANK_1 ] );
    vrefPlus_mV = ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_3 ] );
    ItAdc_Check_Temp( itAdc_Buffer[ IT_ADC_RANK_4 ], vrefPlus_mV );
}


/**
 * \brief   Two common sampling times are applied to the channels of one sequence.
 *
 * \details Initializes ADC1 in polling mode with the sequence VREFINT (10, 160.5 cycles), VDDA
 *          (15, 1.5 cycles), VSSA (16, 1.5 cycles), reads the sampling times back and converts
 *          the sequence.
 *
 * \par Expected results
 * - Read back sampling times are equal to the configured ones.
 * - Transfer complete 1x, VREF+ within 2.0 - 3.6 V, VDDA within 64 LSB of the full scale, VSSA at
 *   most 64 LSB.
 */
void It_Adc_Set_SamplingTime_TwoCommonTimes_ConversionsValid( void )
{
    adc_Config_t          config;
    adc_ChannelSampling_t samplingTime = ADC_CHANNEL_SAMPLING_CNT;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_THREE_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING_SHORT );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING_SHORT );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( IT_ADC_PERIPH, IT_ADC_CH_VREF, &samplingTime ) );
    TEST_ASSERT_EQUAL( IT_ADC_SAMPLING, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( IT_ADC_PERIPH, IT_ADC_CH_VDDA, &samplingTime ) );
    TEST_ASSERT_EQUAL( IT_ADC_SAMPLING_SHORT, samplingTime );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_SamplingTime( IT_ADC_PERIPH, IT_ADC_CH_VSSA, &samplingTime ) );
    TEST_ASSERT_EQUAL( IT_ADC_SAMPLING_SHORT, samplingTime );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );

    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
    ItAdc_Check_Rails( itAdc_Buffer[ IT_ADC_RANK_2 ], itAdc_Buffer[ IT_ADC_RANK_3 ] );
}


/**
 * \brief   Continuous conversion with circular DMA buffer.
 *
 * \details Initializes ADC1 in DMA mode (DMA1 channel 1, DMAMUX request ADC1) with a circular
 *          buffer of 8 samples and continuous VREFINT conversion, starts it, waits for 3 buffer
 *          completions and stops the conversion.
 *
 * \par Expected results
 * - Complete and half transfer callbacks called at least 3x, no error callback.
 * - All samples differ from the 1st one by at most 40 LSB (noise), VREF+ within 2.0 - 3.6 V.
 * - After the stop no further transfer complete is reported.
 */
void It_Adc_Set_RegStart_ContinuousDmaCircular_HalfAndCompleteCallbacks( void )
{
    adc_Config_t config;
    uint32_t     completeCnt = 0u;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_DMA,
                      IT_ADC_BUF_SIZE,
                      ADC_BUFFER_MODE_CIRCULAR,
                      ADC_REG_TRIGGER_MODE_CONTINUOUS );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, IT_ADC_CIRCULAR_CNT );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( IT_ADC_PERIPH ) );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_ADC_CIRCULAR_CNT, itAdc_CompleteCnt );
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_ADC_CIRCULAR_CNT, itAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );

    for( uint32_t dataIdx = IT_ADC_RANK_2; IT_ADC_BUF_SIZE > dataIdx; dataIdx++ )
    {
        TEST_ASSERT_UINT16_WITHIN( IT_ADC_NOISE_LSB, itAdc_Buffer[ IT_ADC_RANK_1 ], itAdc_Buffer[ dataIdx ] );
    }

    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );

    /* Stopped - no more transfers (wait of a few buffer periods) */
    completeCnt = itAdc_CompleteCnt;
    ItAdc_Wait( &itAdc_CompleteCnt, completeCnt + 1u );
    TEST_ASSERT_EQUAL_UINT32( completeCnt, itAdc_CompleteCnt );
}


/**
 * \brief   One shot DMA buffer can be filled again after restart.
 *
 * \details DMA mode, one shot buffer of 8 samples, continuous VREFINT conversion. Starts the
 *          conversion, waits for transfer complete (conversion stopped by the module), clears
 *          the buffer, restarts it and waits again.
 *
 * \par Expected results
 * - Transfer complete callback 1x after each start, no error callback (no overrun after the
 *   automatic stop).
 * - All samples of the second buffer differ from the last sample by at most 40 LSB, VREF+ within
 *   2.0 - 3.6 V.
 */
void It_Adc_Set_RegStart_DmaOneShotRestart_BufferFilledTwice( void )
{
    adc_Config_t config;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_DMA,
                      IT_ADC_BUF_SIZE,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_CONTINUOUS );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );

    ItAdc_Clear_Buffer();
    itAdc_CompleteCnt = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );

    for( uint32_t dataIdx = 0u; IT_ADC_BUF_SIZE > dataIdx; dataIdx++ )
    {
        TEST_ASSERT_UINT16_WITHIN( IT_ADC_NOISE_LSB,
                                   itAdc_Buffer[ IT_ADC_BUF_SIZE - 1u ],
                                   itAdc_Buffer[ dataIdx ] );
    }

    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_BUF_SIZE - 1u ] );
}


/**
 * \brief   Continuous conversion stopped by software and started again delivers a valid first
 *          sample.
 *
 * \details ISR mode, circular buffer of 8 samples, continuous VREFINT conversion: start, wait for
 *          one buffer, software stop (ADSTP), buffer cleared, start, wait for half buffer.
 *
 * \par Expected results
 * - First sample after the restart gives VREF+ within 2.0 - 3.6 V, half transfer 1x, no error.
 */
void It_Adc_Set_RegStart_AfterSoftwareStop_FirstSampleValid( void )
{
    adc_Config_t config;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_ISR,
                      IT_ADC_BUF_SIZE,
                      ADC_BUFFER_MODE_CIRCULAR,
                      ADC_REG_TRIGGER_MODE_CONTINUOUS );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( IT_ADC_PERIPH ) );

    ItAdc_Clear_Buffer();
    itAdc_HalfCnt = 0u;

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_HalfCnt, 1u );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStop( IT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_HalfCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
}


/**
 * \brief   Discontinuous mode converts one rank per software start.
 *
 * \details Initializes ADC1 in polling mode with a one-shot buffer of 3 samples and the regular
 *          sequence VREFINT, temperature sensor, VREFINT converted one rank per trigger
 *          (ADC_REG_TRIGGER_MODE_DISCONT_1RANK, software trigger), clears the end of sequence
 *          flag and:
 *          1. starts the regular group, waits for the 1st sample and calls Adc_Task() for
 *             IT_ADC_IDLE_LOOPS more iterations (far longer than one conversion),
 *          2. starts the regular group again and waits for the 2nd sample,
 *          3. starts the regular group again and waits for transfer complete.
 *
 * \par Expected results
 * - Conversion mode reads back ADC_REG_TRIGGER_MODE_DISCONT_1RANK.
 * 1. 1 sample stored, the 2nd buffer item is not written, no transfer complete, end of
 *    sequence flag INACTIVE.
 * 2. The start is accepted (ADSTART was cleared by HW after the rank), 2 samples stored, end of
 *    sequence flag INACTIVE.
 * 3. Transfer complete 1x, end of sequence flag ACTIVE, no error.
 * - VREFINT samples: VREF+ within 2.0 - 3.6 V, temperature sensor voltage within +-150 mV of the
 *   TS_CAL1 voltage.
 */
void It_Adc_Set_RegStart_DiscontinuousOneRank_EachStartConvertsOneRank( void )
{
    adc_Config_t         config;
    adc_RegTriggerMode_t triggerMode = ADC_REG_TRIGGER_MODE_CNT;
    adc_FlagState_t      eosFlag     = ADC_FLAG_ACTIVE;
    uint32_t             vrefPlus_mV = 0u;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_THREE_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_DISCONT_1RANK );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_TEMP, ADC_CHANNEL_INPUT_TEMP, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_TriggerMode( IT_ADC_PERIPH, &triggerMode ) );
    TEST_ASSERT_EQUAL( ADC_REG_TRIGGER_MODE_DISCONT_1RANK, triggerMode );

    /* 1. Rank 1 */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOS ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait_Sample( IT_ADC_RANK_1 );
    ItAdc_Poll( IT_ADC_IDLE_LOOPS );

    TEST_ASSERT_NOT_EQUAL( IT_ADC_BUF_EMPTY, itAdc_Buffer[ IT_ADC_RANK_1 ] );
    TEST_ASSERT_EQUAL_HEX16( IT_ADC_BUF_EMPTY, itAdc_Buffer[ IT_ADC_RANK_2 ] );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOS, &eosFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, eosFlag );

    /* 2. Rank 2 */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait_Sample( IT_ADC_RANK_2 );
    ItAdc_Poll( IT_ADC_IDLE_LOOPS );

    TEST_ASSERT_NOT_EQUAL( IT_ADC_BUF_EMPTY, itAdc_Buffer[ IT_ADC_RANK_2 ] );
    TEST_ASSERT_EQUAL_HEX16( IT_ADC_BUF_EMPTY, itAdc_Buffer[ IT_ADC_RANK_3 ] );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOS, &eosFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, eosFlag );

    /* 3. Rank 3 - end of sequence */
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_REG_EOS, &eosFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, eosFlag );

    vrefPlus_mV = ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_1 ] );
    (void)ItAdc_Check_VrefPlus( itAdc_Buffer[ IT_ADC_RANK_3 ] );
    ItAdc_Check_Temp( itAdc_Buffer[ IT_ADC_RANK_2 ], vrefPlus_mV );
}

/*----------------------------- Analog watchdog ------------------------------*/

/**
 * \brief   Analog watchdog 1 detects VREFINT above the window.
 *
 * \details Initializes ADC1 with VREFINT, disables it, initializes AWD1 on all channels with the
 *          window 0 - 100 LSB (VREFINT about 1380 - 2480 LSB), enables the ADC, clears the AWD1
 *          flag and converts VREFINT.
 *
 * \par Expected results
 * - Thresholds read back 0 / 100.
 * - AWD1 flag is ACTIVE after the conversion.
 */
void It_Adc_AwdInit_VrefAboveHighThreshold_AwdFlagActive( void )
{
    adc_Config_t       config;
    adc_AwdConfig_t    awdConfig;
    adc_FlagState_t    awdFlag = ADC_FLAG_INACTIVE;
    adc_AwdThreshold_t lowThr  = IT_ADC_BUF_EMPTY;
    adc_AwdThreshold_t highThr = IT_ADC_BUF_EMPTY;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );

    awdConfig.AwdId            = ADC_AWD_1;
    awdConfig.AwdMode          = ADC_AWD_MODE_ALL;
    awdConfig.AwdChannelId     = IT_ADC_CH_VREF;
    awdConfig.AwdChannelMask   = ADC_AWD_CHANNEL_MASK_NONE;
    awdConfig.AwdLowThreshold  = 0u;
    awdConfig.AwdHighThreshold = IT_ADC_AWD_LOW_LSB;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_AwdThresholds( IT_ADC_PERIPH, ADC_AWD_1, &lowThr, &highThr ) );
    TEST_ASSERT_EQUAL_UINT16( 0u, lowThr );
    TEST_ASSERT_EQUAL_UINT16( IT_ADC_AWD_LOW_LSB, highThr );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, awdFlag );
}


/**
 * \brief   Analog watchdog 1 does not trigger for VREFINT inside the window.
 *
 * \details Initializes ADC1 with VREFINT, disables it, initializes AWD1 on all channels with the
 *          window 100 - 4000 LSB, enables the ADC, clears the AWD1 flag and converts VREFINT.
 *
 * \par Expected results
 * - AWD1 flag is INACTIVE after the conversion.
 */
void It_Adc_AwdInit_VrefInsideWindow_AwdFlagInactive( void )
{
    adc_Config_t    config;
    adc_AwdConfig_t awdConfig;
    adc_FlagState_t awdFlag = ADC_FLAG_ACTIVE;

    ItAdc_Get_Config( &config, ADC_TRANSFER_MODE_POLL, 1u, ADC_BUFFER_MODE_ONE_SHOT, ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VREF, ADC_CHANNEL_INPUT_VREF, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );

    awdConfig.AwdId            = ADC_AWD_1;
    awdConfig.AwdMode          = ADC_AWD_MODE_ALL;
    awdConfig.AwdChannelId     = IT_ADC_CH_VREF;
    awdConfig.AwdChannelMask   = ADC_AWD_CHANNEL_MASK_NONE;
    awdConfig.AwdLowThreshold  = IT_ADC_AWD_LOW_LSB;
    awdConfig.AwdHighThreshold = IT_ADC_AWD_HIGH_LSB;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, awdFlag );
}


/**
 * \brief   Analog watchdog 1 in single channel mode monitors only the selected channel.
 *
 * \details Initializes ADC1 in polling mode with the sequence VDDA (15), VSSA (16) and a window
 *          0 - 2048 LSB (VSSA inside, VDDA above), then:
 *          1. AWD1 on the single channel VSSA, converts the sequence,
 *          2. AWD1 on the single channel VDDA (ADC disabled for the change), converts the sequence.
 *
 * \par Expected results
 * 1. ADC_REQUEST_OK, AWD1 flag INACTIVE (VDDA is outside the window, but not monitored).
 * 2. ADC_REQUEST_OK, AWD1 flag ACTIVE.
 * - Transfer complete 1x per conversion, no error.
 */
void It_Adc_AwdInit_Awd1SingleChannel_OnlySelectedChannelMonitored( void )
{
    adc_Config_t    config;
    adc_AwdConfig_t awdConfig;
    adc_FlagState_t awdFlag = ADC_FLAG_ACTIVE;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_TWO_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );

    /* 1. VSSA only - inside the window */
    awdConfig.AwdId            = ADC_AWD_1;
    awdConfig.AwdMode          = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelId     = IT_ADC_CH_VSSA;
    awdConfig.AwdChannelMask   = ADC_AWD_CHANNEL_MASK_NONE;
    awdConfig.AwdLowThreshold  = 0u;
    awdConfig.AwdHighThreshold = IT_ADC_MID_SCALE_12BIT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    ItAdc_Check_Rails( itAdc_Buffer[ IT_ADC_RANK_1 ], itAdc_Buffer[ IT_ADC_RANK_2 ] );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, awdFlag );

    /* 2. VDDA only - above the window */
    awdConfig.AwdChannelId = IT_ADC_CH_VDDA;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    itAdc_CompleteCnt = 0u;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD1, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, awdFlag );
}


/**
 * \brief   Analog watchdogs 2 and 3 monitor only the channels of their channel sets.
 *
 * \details Initializes ADC1 in polling mode with the sequence VDDA (15), VSSA (16) and a window
 *          0 - 2048 LSB (VSSA inside, VDDA above), with the ADC disabled:
 *          - AWD2 in single mode with the channel set {16},
 *          - AWD3 in single mode with the channel set {15, 16},
 *          then converts the sequence.
 *
 * \par Expected results
 * - Both initializations ADC_REQUEST_OK, transfer complete 1x, no error.
 * - AWD2 flag INACTIVE (VDDA is outside the window, but not in the set), AWD3 flag ACTIVE.
 */
void It_Adc_AwdInit_Awd2Awd3ChannelSets_OnlySelectedChannelsMonitored( void )
{
    adc_Config_t    config;
    adc_AwdConfig_t awdConfig;
    adc_FlagState_t awdFlag = ADC_FLAG_ACTIVE;

    ItAdc_Get_Config( &config,
                      ADC_TRANSFER_MODE_POLL,
                      IT_ADC_TWO_RANKS,
                      ADC_BUFFER_MODE_ONE_SHOT,
                      ADC_REG_TRIGGER_MODE_SINGLE );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VDDA, ADC_CHANNEL_INPUT_VDDA, IT_ADC_SAMPLING );
    ItAdc_Add_RegChannel( &config, IT_ADC_CH_VSSA, ADC_CHANNEL_INPUT_VSSA, IT_ADC_SAMPLING );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Init( &config ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphInactive( IT_ADC_PERIPH ) );

    awdConfig.AwdId            = ADC_AWD_2;
    awdConfig.AwdMode          = ADC_AWD_MODE_SINGLE;
    awdConfig.AwdChannelId     = IT_ADC_CH_VSSA;
    awdConfig.AwdChannelMask   = ADC_AWD_CHANNEL_MASK_16;
    awdConfig.AwdLowThreshold  = 0u;
    awdConfig.AwdHighThreshold = IT_ADC_MID_SCALE_12BIT;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );

    awdConfig.AwdId          = ADC_AWD_3;
    awdConfig.AwdChannelMask = ADC_AWD_CHANNEL_MASK_15 | ADC_AWD_CHANNEL_MASK_16;
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_AwdInit( IT_ADC_PERIPH, &awdConfig ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_PeriphActive( IT_ADC_PERIPH ) );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD2 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Clear_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD3 ) );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Set_RegStart( IT_ADC_PERIPH ) );
    ItAdc_Wait( &itAdc_CompleteCnt, 1u );

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdc_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, itAdc_ErrorCnt );
    ItAdc_Check_Rails( itAdc_Buffer[ IT_ADC_RANK_1 ], itAdc_Buffer[ IT_ADC_RANK_2 ] );

    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD2, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_INACTIVE, awdFlag );
    TEST_ASSERT_EQUAL( ADC_REQUEST_OK, Adc_Get_Flag( IT_ADC_PERIPH, ADC_FLAG_AWD3, &awdFlag ) );
    TEST_ASSERT_EQUAL( ADC_FLAG_ACTIVE, awdFlag );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Fills the module configuration: software trigger, 12-bit, data handling with callbacks
 *        and no channel (peripheral not used until a channel is added), clock SYSCLK / 2.
 *
 * \param config       [out]: Module configuration
 * \param transferMode  [in]: Data transfer mode
 * \param bufferSize    [in]: Data buffer size
 * \param bufferMode    [in]: Data buffer mode
 * \param triggerMode   [in]: Regular group single / continuous / discontinuous conversion
 */
static void ItAdc_Get_Config( adc_Config_t * const config,
                              adc_TransferMode_t transferMode,
                              adc_BufferSize_t bufferSize,
                              adc_BufferMode_t bufferMode,
                              adc_RegTriggerMode_t triggerMode )
{
    for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx++ )
    {
        adc_PeriphConfig_t * const periphCfg = &config->PeriphConfig[ periphIdx ];

        periphCfg->PeriphId       = periphIdx;
        periphCfg->Resolution     = ADC_RESOLUTION_12BIT;
        periphCfg->RegTriggerMode = triggerMode;
        periphCfg->RegTriggerEdge = ADC_TRIGGER_EDGE_RISING;
        periphCfg->RegTriggerId   = ADC_REG_TRIGGER_SOFTWARE;
        periphCfg->RegChannelsCnt = 0u;

        periphCfg->DataConfig.TransferMode             = transferMode;
        periphCfg->DataConfig.DataBuffer               = itAdc_Buffer;
        periphCfg->DataConfig.BufferSize               = bufferSize;
        periphCfg->DataConfig.BufferMode               = bufferMode;
        periphCfg->DataConfig.DmaPeriphId              = ADC_DMA_PERIPH_1;
        periphCfg->DataConfig.DmaChannelId             = ADC_DMA_CHANNEL_1;
        periphCfg->DataConfig.DmaPriority              = ADC_DMA_PRIORITY_HIGH;
        periphCfg->DataConfig.IrqPriority              = IT_ADC_IRQ_PRIO;
        periphCfg->DataConfig.HalfTransferCallback     = ItAdc_HalfCallback;
        periphCfg->DataConfig.TransferCompleteCallback = ItAdc_CompleteCallback;
        periphCfg->DataConfig.ErrorCallback            = ItAdc_ErrorCallback;
    }

    config->ClockSource  = IT_ADC_CLK_SRC;
    config->ClockDivider = IT_ADC_CLK_DIV;
}


/**
 * \brief Appends a channel to the regular sequence of the peripheral under test.
 *
 * \param config      [in,out]: Module configuration
 * \param channelId       [in]: Channel
 * \param channelInput    [in]: Channel input
 * \param channelSampling [in]: Sampling time of the channel
 */
static void ItAdc_Add_RegChannel( adc_Config_t * const config,
                                  adc_ChannelId_t channelId,
                                  adc_ChannelInput_t channelInput,
                                  adc_ChannelSampling_t channelSampling )
{
    adc_PeriphConfig_t * const periphCfg = &config->PeriphConfig[ IT_ADC_PERIPH ];

    periphCfg->RegChannels[ periphCfg->RegChannelsCnt ].ChannelId       = channelId;
    periphCfg->RegChannels[ periphCfg->RegChannelsCnt ].ChannelInput    = channelInput;
    periphCfg->RegChannels[ periphCfg->RegChannelsCnt ].ChannelSampling = channelSampling;
    periphCfg->RegChannelsCnt++;
}


/**
 * \brief Marks all data buffer items as not written.
 */
static void ItAdc_Clear_Buffer( void )
{
    for( uint32_t dataIdx = 0u; IT_ADC_BUF_SIZE > dataIdx; dataIdx++ )
    {
        itAdc_Buffer[ dataIdx ] = IT_ADC_BUF_EMPTY;
    }
}


/**
 * \brief Waits until a counter reaches the required value or timeout (Adc_Task called - data
 *        transfer in polling mode).
 *
 * \param counter     [in]: Callback call counter
 * \param expectedCnt [in]: Required count
 */
static void ItAdc_Wait( volatile const uint32_t * const counter, uint32_t expectedCnt )
{
    for( uint32_t loopIdx = 0u; IT_ADC_WAIT_LOOPS > loopIdx; loopIdx++ )
    {
        if( expectedCnt <= *counter )
        {
            break;
        }
        else
        {
            Adc_Task();
        }
    }
}


/**
 * \brief Waits until a data buffer item is written or timeout (Adc_Task called - data
 *        transfer in polling mode).
 *
 * \param sampleIdx [in]: Index of the data buffer item (< IT_ADC_BUF_SIZE)
 */
static void ItAdc_Wait_Sample( uint32_t sampleIdx )
{
    for( uint32_t loopIdx = 0u; IT_ADC_WAIT_LOOPS > loopIdx; loopIdx++ )
    {
        if( IT_ADC_BUF_EMPTY != itAdc_Buffer[ sampleIdx ] )
        {
            break;
        }
        else
        {
            Adc_Task();
        }
    }
}


/**
 * \brief Calls Adc_Task() a given count of times (data transfer in polling mode continues).
 *
 * \param loopCnt [in]: Count of Adc_Task() calls
 */
static void ItAdc_Poll( uint32_t loopCnt )
{
    for( uint32_t loopIdx = 0u; loopCnt > loopIdx; loopIdx++ )
    {
        Adc_Task();
    }
}


/**
 * \brief Checks a VREFINT conversion: VREF+ calculated with the factory calibration VREFINT_CAL
 *        is within the plausible range.
 *
 * \param vrefRaw12 [in]: VREFINT conversion result (12-bit)
 *
 * \return VREF+ [mV]
 */
static uint32_t ItAdc_Check_VrefPlus( adc_Data_t vrefRaw12 )
{
    uint32_t vrefPlus_mV = 0u;

    TEST_ASSERT_NOT_EQUAL_UINT16( 0u, vrefRaw12 );
    TEST_ASSERT_NOT_EQUAL_UINT16( IT_ADC_BUF_EMPTY, vrefRaw12 );

    vrefPlus_mV = __LL_ADC_CALC_VREFANALOG_VOLTAGE( vrefRaw12, LL_ADC_RESOLUTION_12B );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( IT_ADC_VREFP_MIN_MV, vrefPlus_mV );
    TEST_ASSERT_LESS_OR_EQUAL_UINT32( IT_ADC_VREFP_MAX_MV, vrefPlus_mV );

    return ( vrefPlus_mV );
}


/**
 * \brief Checks a temperature sensor conversion: the sensor voltage is within the window around
 *        the voltage of the factory calibration TS_CAL1 (30 degree C, VREF+ = 3.0 V).
 *
 * \param tempRaw12   [in]: Temperature sensor conversion result (12-bit)
 * \param vrefPlus_mV [in]: VREF+ of the conversion [mV]
 */
static void ItAdc_Check_Temp( adc_Data_t tempRaw12, uint32_t vrefPlus_mV )
{
    const uint32_t cal1_mV = ( (uint32_t)( *TEMPSENSOR_CAL1_ADDR ) * TEMPSENSOR_CAL_VREFANALOG ) /
                             IT_ADC_FULL_SCALE_12BIT;
    const uint32_t temp_mV = ( (uint32_t)tempRaw12 * vrefPlus_mV ) / IT_ADC_FULL_SCALE_12BIT;

    TEST_ASSERT_UINT32_WITHIN( IT_ADC_TEMP_VOLT_TOL_MV, cal1_mV, temp_mV );
}


/**
 * \brief Checks the conversions of the supply channels: VDDA near the full scale, VSSA near zero.
 *
 * \param vddaRaw12 [in]: VDDA conversion result (12-bit)
 * \param vssaRaw12 [in]: VSSA conversion result (12-bit)
 */
static void ItAdc_Check_Rails( adc_Data_t vddaRaw12, adc_Data_t vssaRaw12 )
{
    TEST_ASSERT_GREATER_OR_EQUAL_UINT16( IT_ADC_FULL_SCALE_12BIT - IT_ADC_RAIL_TOL_LSB, vddaRaw12 );
    TEST_ASSERT_LESS_OR_EQUAL_UINT16( IT_ADC_FULL_SCALE_12BIT, vddaRaw12 );
    TEST_ASSERT_LESS_OR_EQUAL_UINT16( IT_ADC_RAIL_TOL_LSB, vssaRaw12 );
}


/** \brief Data buffer half filled callback */
static void ItAdc_HalfCallback( void )
{
    itAdc_HalfCnt++;
}


/** \brief Data buffer filled callback */
static void ItAdc_CompleteCallback( void )
{
    itAdc_CompleteCnt++;
}


/**
 * \brief Data transfer error callback.
 *
 * \param errorId [in]: Error identification
 */
static void ItAdc_ErrorCallback( adc_ErrorId_t errorId )
{
    (void)errorId;
    itAdc_ErrorCnt++;
}
