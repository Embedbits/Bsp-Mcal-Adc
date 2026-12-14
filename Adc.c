/**
 * \author Mr.Nobody
 * \file Adc.c
 * \ingroup Adc
 * \brief Adc module common functionality (STM32C0)
 *
 */
/* ============================== INCLUDES ================================== */
#include "Adc.h"                            /* Self include                   */
#include "Adc_Port.h"                       /* Own port file include          */
#include "Adc_Types.h"                      /* Module types definitions       */
#include "Adc_Dma.h"                        /* DMA data transfer handler      */
#include "Adc_Isr.h"                        /* ISR data transfer handler      */
#include "Adc_Poll.h"                       /* Polling data transfer handler  */
#include "Rcc_Port.h"                       /* RCC Mcal layer include         */
#include "Gpio_Port.h"                      /* GPIO Mcal layer include        */
#include "Nvic_Port.h"                      /* NVIC Mcal layer include        */
#include "Dma_Port.h"                       /* DMA Mcal layer include         */
#include "Stm32.h"                          /* MCU common functionality (ADC instance pointers) */
/* ============================== TYPEDEFS ================================== */

typedef struct
{
    gpio_PortId_t PortId;
    gpio_PinId_t  PinId;
}   adc_GpioConfig_t;


typedef struct
{
    ADC_TypeDef *PeriphReg; /**< CMSIS ADC instance register pointer */
}   adc_PeriphConfigStruct_t;


typedef struct
{
    adc_PeriphId_t  PeriphId;
    adc_ChannelId_t ChannelId[ ADC_CHANNEL_INPUT_CNT ];
}   adc_InputConfigStruct_t;


/** Data transfer mode handler interface (implemented in Adc_Dma.c / Adc_Isr.c / Adc_Poll.c) */
typedef struct
{
    adc_RequestState_t ( *CheckConfig )( adc_PeriphId_t periphId, const adc_DataConfig_t * const dataConfig );
    adc_RequestState_t ( *Init        )( adc_PeriphId_t periphId ); /**< Mode resources initialization   */
    adc_RequestState_t ( *Deinit      )( adc_PeriphId_t periphId ); /**< Mode resources deinitialization */
    adc_RequestState_t ( *Start       )( adc_PeriphId_t periphId ); /**< Regular data transfer start     */
    adc_RequestState_t ( *Stop        )( adc_PeriphId_t periphId ); /**< Regular data transfer stop      */
}   adc_XferModeIf_t;


/** Register settings of a regular group conversion mode (\ref adc_RegTriggerMode_t) */
typedef struct
{
    uint32_t ConvMode; /**< Continuous conversion mode LL_ADC_REG_CONV_x (CONT)    */
    uint32_t Discont;  /**< Discontinuous mode LL_ADC_REG_SEQ_DISCONT_x (DISCEN)  */
}   adc_RegTriggerModeConfig_t;


/** Register settings of the regular sequencer derived from the configured sequence (RM0490 Rev 6 16.4.8) */
typedef struct
{
    uint32_t SeqMode; /**< LL_ADC_REG_SEQ_FIXED / LL_ADC_REG_SEQ_CONFIGURABLE (CHSELRMOD)               */
    uint32_t ScanDir; /**< LL_ADC_REG_SEQ_SCAN_DIR_FORWARD / LL_ADC_REG_SEQ_SCAN_DIR_BACKWARD (SCANDIR) */
    uint32_t Chselr;  /**< ADC_CHSELR value: channel bitmap (fixed) or ranks SQ1 - SQ8 (configurable)   */
}   adc_SeqConfig_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static adc_RequestState_t Adc_Set_InternalInput       ( adc_ChannelInput_t channelInput );
static adc_RequestState_t Adc_Check_ConversionStopped ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Check_PeriphDisabled    ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Check_AllPeriphsDisabled( void );
static adc_RequestState_t Adc_Check_ChannelInput      ( adc_PeriphId_t periphId,
                                                        adc_ChannelId_t channelId,
                                                        adc_ChannelInput_t channelInput );
static adc_RequestState_t Adc_Check_ChannelSlot       ( adc_PeriphId_t periphId,
                                                        const adc_ChannelConfig_t * const channelSlot,
                                                        const adc_ChannelConfig_t ** const channelTable );
static adc_RequestState_t Adc_Check_SamplingSlots     ( const adc_PeriphConfig_t * const adcConfig );
static adc_RequestState_t Adc_Check_PeriphConfig      ( const adc_PeriphConfig_t * const adcConfig );
static adc_RequestState_t Adc_Get_SeqConfig           ( const adc_PeriphConfig_t * const adcConfig,
                                                        adc_SeqConfig_t * const seqConfig );
static adc_RequestState_t Adc_Set_SeqMode             ( adc_PeriphId_t periphId,
                                                        const adc_SeqConfig_t * const seqConfig );
static adc_RequestState_t Adc_Set_RegSequencer        ( adc_PeriphId_t periphId, uint32_t chselr );
static adc_RequestState_t Adc_Set_Regulator           ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Set_Calibration         ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Set_DmaMode             ( adc_PeriphId_t periphId, uint32_t llDmaMode );
static adc_RequestState_t Adc_Set_PinAnalog           ( const adc_GpioConfig_t * const pinConfig );
static adc_RequestState_t Adc_Set_RegContMode         ( adc_PeriphId_t periphId, uint32_t llConvMode );
static adc_RequestState_t Adc_Set_RegDiscontMode      ( adc_PeriphId_t periphId, uint32_t llDiscont );
static adc_RequestState_t Adc_Set_Delay               ( adc_TimeUs_t delayUs );
static adc_RequestState_t Adc_Get_ClockFreq           ( adc_ClkSrc_t clkSource,
                                                        adc_ClkDiv_t clkDiv,
                                                        adc_FreqHz_t * const clkFreqHz );
static adc_RequestState_t Adc_Get_ActiveClockFreq     ( adc_FreqHz_t * const clkFreqHz );
static adc_RequestState_t Adc_Check_ClockFreq         ( adc_ClkSrc_t clkSource, adc_ClkDiv_t clkDiv );
static adc_RequestState_t Adc_Check_BusPrescalers     ( void );
static adc_RequestState_t Adc_Check_SamplingTime      ( adc_ChannelInput_t channelInput,
                                                        adc_ChannelSampling_t samplingTime );
static adc_RequestState_t Adc_Get_SamplingSlot        ( adc_PeriphId_t periphId,
                                                        adc_ChannelId_t channelId,
                                                        adc_ChannelSampling_t samplingTime,
                                                        uint32_t * const llSlot );
static adc_RequestState_t Adc_Check_DataConfig        ( adc_PeriphId_t periphId,
                                                        const adc_DataConfig_t * const dataConfig );
static adc_RequestState_t Adc_Set_XferInit            ( adc_PeriphId_t periphId,
                                                        const adc_DataConfig_t * const dataConfig );
static adc_RequestState_t Adc_Set_XferStart           ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Set_XferStop            ( adc_PeriphId_t periphId );
static adc_RequestState_t Adc_Get_AwdChannels         ( adc_PeriphId_t periphId,
                                                        const adc_AwdConfig_t * const awdConfig,
                                                        uint32_t * const awdChannels );
static adc_RequestState_t Adc_Set_AwdChannels         ( adc_PeriphId_t periphId,
                                                        adc_AwdId_t awdId,
                                                        uint32_t awdChannels );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Value of major version of SW module */
#define ADC_MAJOR_VERSION           ( 1u )

/** Value of minor version of SW module */
#define ADC_MINOR_VERSION           ( 0u )

/** Value of patch version of SW module */
#define ADC_PATCH_VERSION           ( 0u )


/** Count of ADC clock dividers available in synchronous (PCLK) clock mode: ADC_CLK_DIV_1 / 2 / 4 */
#define ADC_CLK_DIV_SYNC_CNT         ( ADC_CLK_DIV_6 )


/** Minimum ADC kernel clock frequency after divider (fADC min 0.14 MHz, STM32C071 datasheet DS14693 Rev 2
 *  Table 56) */
#define ADC_CLK_FREQ_MIN_HZ          ( (adc_FreqHz_t)140000u )

/** Maximum ADC kernel clock frequency after divider (fADC max 35 MHz, STM32C071 datasheet DS14693 Rev 2
 *  Table 56; the conversion timing examples of RM0490 Rev 6 16.4.13) */
#define ADC_CLK_FREQ_MAX_HZ          ( (adc_FreqHz_t)35000000u )


/** Minimum sampling time of temperature sensor channel in ns (tS_temp min 5 us, STM32C071 datasheet DS14693
 *  Rev 2 Table 59) */
#define ADC_SAMPLING_MIN_TEMP_NS     ( 5000u )

/** Minimum sampling time of internal reference voltage channel in ns (tS_vrefint min 4 us, STM32C071 datasheet
 *  DS14693 Rev 2 Table 27) */
#define ADC_SAMPLING_MIN_VREF_NS     ( 4000u )

/** Channel input without minimum sampling time requirement */
#define ADC_SAMPLING_MIN_NONE_NS     ( 0u )


/** Maximal threshold of the analog watch-dogs (12 bit comparison, RM0490 Rev 6 16.8.4) */
#define ADC_AWD_THRESHOLD_MAX        ( 0x0FFFu )

/** Shift of 12 bit value to the configured resolution (0 - 12 bit, 2 - 10 bit, 4 - 8 bit, 6 - 6 bit) */
#define ADC_AWD_RES_SHIFT( llRes )   ( ( (llRes) >> ADC_CFGR1_RES_Pos ) * 2u )


/** Count of ranks of the fully configurable sequencer (SQ1 - SQ8, CHSELRMOD = 1) */
#define ADC_SEQ_CONFIGURABLE_RANK_CNT    ( 8u )

/** Highest channel of the fully configurable sequencer (RM0490 Rev 6 16.4.8: channel 0 to 14) */
#define ADC_SEQ_CONFIGURABLE_CHANNEL_MAX ( ADC_CHANNEL_14 )

/** Width of one rank field SQx[3:0] of ADC_CHSELR in bits */
#define ADC_SEQ_RANK_WIDTH           ( ADC_CHSELR_SQ2_Pos )

/** Mask of one rank field SQx[3:0] of ADC_CHSELR (aligned to bit 0) */
#define ADC_SEQ_RANK_MASK            ( ADC_CHSELR_SQ1_Msk )


/** Count of microseconds in one second */
#define ADC_US_PER_S                 ( 1000000u )

/** Count of nanoseconds in one second */
#define ADC_NS_PER_S                 ( 1000000000u )

/** Divider of the buffer size giving the half transfer position */
#define ADC_BUFFER_HALF_DIVIDER      ( 2u )

/** Count of half clock cycles in one clock cycle (sampling times are defined in half cycles) */
#define ADC_HALF_CYCLES_PER_CYCLE    ( 2u )

/** Count of common sampling time registers (SMP1, SMP2) */
#define ADC_SAMPLING_SLOT_CNT        ( 2u )

/* =============================== MACROS =================================== */

/** Integer division rounded up (e.g. CPU cycles per microsecond, the delay is never shorter) */
#define ADC_DIV_ROUND_UP( dividend, divisor )    ( ( (dividend) + (divisor) - 1u ) / (divisor) )

/** Channel set (\ref adc_AwdChannelMask_t) holding one channel (\ref adc_ChannelId_t) */
#define ADC_CHANNEL_TO_AWD_MASK( channelId )     ( (adc_AwdChannelMask_t)( 1uL << (uint32_t)(channelId) ) )

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** Channel without GPIO pin */
#define ADC_PIN_NONE                 { .PortId = GPIO_PORT_CNT, .PinId = GPIO_PIN_ID_CNT }

/** Pins of channels 11 / 12: PC4 / PC5 on STM32C071 / C091 / C092, PA11 / PA12 on the other lines
 *  (STM32CubeMX database) */
#if defined(STM32C071xx) || \
    defined(STM32C091xx) || \
    defined(STM32C092xx)
#define ADC_PIN_IN11                 { .PortId = GPIO_PORT_C,   .PinId = GPIO_PIN_ID_4   }
#define ADC_PIN_IN12                 { .PortId = GPIO_PORT_C,   .PinId = GPIO_PIN_ID_5   }
#else
#define ADC_PIN_IN11                 { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_11  }
#define ADC_PIN_IN12                 { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_12  }
#endif /* STM32C071xx || STM32C091xx || STM32C092xx */

/** Pins of channels 17 - 22 (PB0, PB1, PB2, PB10, PB11, PB12) do not exist on STM32C011 (STM32CubeMX database) */
#if defined(STM32C011xx)
#define ADC_PIN_IN17                 ADC_PIN_NONE
#define ADC_PIN_IN18                 ADC_PIN_NONE
#define ADC_PIN_IN19                 ADC_PIN_NONE
#define ADC_PIN_IN20                 ADC_PIN_NONE
#define ADC_PIN_IN21                 ADC_PIN_NONE
#define ADC_PIN_IN22                 ADC_PIN_NONE
#else
#define ADC_PIN_IN17                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_0   }
#define ADC_PIN_IN18                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_1   }
#define ADC_PIN_IN19                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_2   }
#define ADC_PIN_IN20                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_10  }
#define ADC_PIN_IN21                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_11  }
#define ADC_PIN_IN22                 { .PortId = GPIO_PORT_B,   .PinId = GPIO_PIN_ID_12  }
#endif /* STM32C011xx */

/** ADC channel -> GPIO pin, indexed by adc_PeriphId_t / adc_ChannelId_t. Generated from the
 *  STM32CubeMX database (signals ADC1_INy). Channels 9, 10, 15 and 16 are internal (temperature
 *  sensor, VREFINT, VDDA, VSSA) and have no pin. ADC_PIN_NONE == no pin. */
static const adc_GpioConfig_t adc_GpioPeriphConfig[ ADC_PERIPH_CNT ][ ADC_CHANNEL_CNT ] =
{
    [ADC_PERIPH_1] =
    {
        [ADC_CHANNEL_0]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_0   },
        [ADC_CHANNEL_1]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_1   },
        [ADC_CHANNEL_2]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_2   },
        [ADC_CHANNEL_3]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_3   },
        [ADC_CHANNEL_4]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_4   },
        [ADC_CHANNEL_5]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_5   },
        [ADC_CHANNEL_6]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_6   },
        [ADC_CHANNEL_7]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_7   },
        [ADC_CHANNEL_8]  = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_8   },
        [ADC_CHANNEL_9]  = ADC_PIN_NONE,
        [ADC_CHANNEL_10] = ADC_PIN_NONE,
        [ADC_CHANNEL_11] = ADC_PIN_IN11,
        [ADC_CHANNEL_12] = ADC_PIN_IN12,
        [ADC_CHANNEL_13] = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_13  },
        [ADC_CHANNEL_14] = { .PortId = GPIO_PORT_A,   .PinId = GPIO_PIN_ID_14  },
        [ADC_CHANNEL_15] = ADC_PIN_NONE,
        [ADC_CHANNEL_16] = ADC_PIN_NONE,
        [ADC_CHANNEL_17] = ADC_PIN_IN17,
        [ADC_CHANNEL_18] = ADC_PIN_IN18,
        [ADC_CHANNEL_19] = ADC_PIN_IN19,
        [ADC_CHANNEL_20] = ADC_PIN_IN20,
        [ADC_CHANNEL_21] = ADC_PIN_IN21,
        [ADC_CHANNEL_22] = ADC_PIN_IN22,
    },
};

/** CMSIS instance lookup, indexed by adc_PeriphId_t */
static const adc_PeriphConfigStruct_t adc_PeriphConf[ ] =
{
    { .PeriphReg = ADC1 },
};

_Static_assert( ADC_PERIPH_CNT == ( sizeof(adc_PeriphConf) / sizeof(adc_PeriphConfigStruct_t) ),
                "Adc: adc_PeriphConf has incorrect size." );


/** Internal channel mapping per peripheral (ADC_CHANNEL_CNT == input not available), taken over
 *  from LL_ADC_CHANNEL_TEMPSENSOR / VREFINT / VDDA / VSSA definitions (RM0490 Rev 6 16.4.1). */
static const adc_InputConfigStruct_t adc_InputConfig[ ] =
{
 { .PeriphId = ADC_PERIPH_1,
   .ChannelId[ ADC_CHANNEL_INPUT_PIN_SINGLE ] = ADC_CHANNEL_CNT,
   .ChannelId[ ADC_CHANNEL_INPUT_TEMP       ] = ADC_CHANNEL_9  ,
   .ChannelId[ ADC_CHANNEL_INPUT_VREF       ] = ADC_CHANNEL_10 ,
   .ChannelId[ ADC_CHANNEL_INPUT_VDDA       ] = ADC_CHANNEL_15 ,
   .ChannelId[ ADC_CHANNEL_INPUT_VSSA       ] = ADC_CHANNEL_16 ,
 },
};

_Static_assert( ADC_PERIPH_CNT == ( sizeof(adc_InputConfig) / sizeof(adc_InputConfigStruct_t) ),
                "Adc: adc_InputConfig has incorrect size." );


/** adc_ClkSrc_t -> rcc_PeriphId_t. Rcc.c models each asynchronous kernel clock source as its own
 *  rcc_PeriphId_t value sharing the ADC clock enable (see Rcc_Types.h). The synchronous PCLK mode
 *  uses no kernel clock multiplexer - the ADC clock enable is requested through the reset source
 *  of the multiplexer (SYSCLK), the PCLK frequency is taken from the APB bus. */
static const rcc_PeriphId_t adc_ClkSrcRccLut[ ADC_CLK_SRC_CNT ] =
{
    [ADC_CLK_SRC_SYSCLK] = RCC_PERIPH_ADC_SYSCLK,
    [ADC_CLK_SRC_HSIKER] = RCC_PERIPH_ADC_HSIKER,
    [ADC_CLK_SRC_PCLK]   = RCC_PERIPH_ADC_SYSCLK,
};


/** adc_ClkDiv_t -> LL_ADC_CLOCK_SYNC_PCLK_DIVx (CKMODE). Only the first 3 adc_ClkDiv_t values
 *  apply while ClockSource == PCLK ("Only if ClkSrc != PCLK" Doxygen notes on adc_ClkDiv_t). */
static const uint32_t adc_ClkDivSyncLut[ ADC_CLK_DIV_SYNC_CNT ] =
{
    [ADC_CLK_DIV_1] = LL_ADC_CLOCK_SYNC_PCLK_DIV1,
    [ADC_CLK_DIV_2] = LL_ADC_CLOCK_SYNC_PCLK_DIV2,
    [ADC_CLK_DIV_4] = LL_ADC_CLOCK_SYNC_PCLK_DIV4,
};


/** adc_ClkDiv_t -> LL_ADC_CLOCK_ASYNC_DIVx (ADC_CCR PRESC), valid while ClockSource != PCLK. */
static const uint32_t adc_ClkDivAsyncLut[ ADC_CLK_DIV_CNT ] =
{
    [ADC_CLK_DIV_1]   = LL_ADC_CLOCK_ASYNC_DIV1,
    [ADC_CLK_DIV_2]   = LL_ADC_CLOCK_ASYNC_DIV2,
    [ADC_CLK_DIV_4]   = LL_ADC_CLOCK_ASYNC_DIV4,
    [ADC_CLK_DIV_6]   = LL_ADC_CLOCK_ASYNC_DIV6,
    [ADC_CLK_DIV_8]   = LL_ADC_CLOCK_ASYNC_DIV8,
    [ADC_CLK_DIV_10]  = LL_ADC_CLOCK_ASYNC_DIV10,
    [ADC_CLK_DIV_12]  = LL_ADC_CLOCK_ASYNC_DIV12,
    [ADC_CLK_DIV_16]  = LL_ADC_CLOCK_ASYNC_DIV16,
    [ADC_CLK_DIV_32]  = LL_ADC_CLOCK_ASYNC_DIV32,
    [ADC_CLK_DIV_64]  = LL_ADC_CLOCK_ASYNC_DIV64,
    [ADC_CLK_DIV_128] = LL_ADC_CLOCK_ASYNC_DIV128,
    [ADC_CLK_DIV_256] = LL_ADC_CLOCK_ASYNC_DIV256,
};


/** adc_RegTriggerId_t -> LL_ADC_REG_TRIG_* (EXTSEL, RM0490 Rev 6 16.4.1 Table 69). Entries follow the order
 *  and \#if guarding of adc_RegTriggerId_t. */
static const uint32_t adc_RegTriggerSrcLut[ ADC_REG_TRIGGER_CNT ] =
{
    [ADC_REG_TRIGGER_SOFTWARE]         = LL_ADC_REG_TRIG_SOFTWARE,
    [ADC_REG_TRIGGER_EXT_TIM1_TRGO2]   = LL_ADC_REG_TRIG_EXT_TIM1_TRGO2,
    [ADC_REG_TRIGGER_EXT_TIM1_CH4]     = LL_ADC_REG_TRIG_EXT_TIM1_CH4,
#if defined(TIM2)
    [ADC_REG_TRIGGER_EXT_TIM2_TRGO]    = LL_ADC_REG_TRIG_EXT_TIM2_TRGO,
#endif /* TIM2 */
    [ADC_REG_TRIGGER_EXT_TIM3_TRGO]    = LL_ADC_REG_TRIG_EXT_TIM3_TRGO,
#if defined(TIM15)
    [ADC_REG_TRIGGER_EXT_TIM15_TRGO]   = LL_ADC_REG_TRIG_EXT_TIM15_TRGO,
#endif /* TIM15 */
    [ADC_REG_TRIGGER_EXT_EXTI_LINE11]  = LL_ADC_REG_TRIG_EXT_EXTI_LINE11,
};


/** adc_TriggerEdge_t -> LL_ADC_REG_TRIG_EXT_* edge selector (EXTEN) */
static const uint32_t adc_RegTriggerEdgeLut[ ADC_TRIGGER_EDGE_CNT ] =
{
    [ADC_TRIGGER_EDGE_RISING]  = LL_ADC_REG_TRIG_EXT_RISING,
    [ADC_TRIGGER_EDGE_FALLING] = LL_ADC_REG_TRIG_EXT_FALLING,
    [ADC_TRIGGER_EDGE_BOTH]    = LL_ADC_REG_TRIG_EXT_RISINGFALLING,
};


/** adc_Resolution_t -> LL_ADC_RESOLUTION_x */
static const uint32_t adc_ResolutionLut[ ADC_RESOLUTION_CNT ] =
{
    [ADC_RESOLUTION_12BIT] = LL_ADC_RESOLUTION_12B,
    [ADC_RESOLUTION_10BIT] = LL_ADC_RESOLUTION_10B,
    [ADC_RESOLUTION_8BIT]  = LL_ADC_RESOLUTION_8B,
    [ADC_RESOLUTION_6BIT]  = LL_ADC_RESOLUTION_6B,
};


/** adc_ChannelSampling_t -> LL_ADC_SAMPLINGTIME_x (SMP1 / SMP2 value) */
static const uint32_t adc_SamplingTimeLut[ ADC_CHANNEL_SAMPLING_CNT ] =
{
    [ADC_CHANNEL_SAMPLING_1_5_CYCLES]   = LL_ADC_SAMPLINGTIME_1CYCLE_5,
    [ADC_CHANNEL_SAMPLING_3_5_CYCLES]   = LL_ADC_SAMPLINGTIME_3CYCLES_5,
    [ADC_CHANNEL_SAMPLING_7_5_CYCLES]   = LL_ADC_SAMPLINGTIME_7CYCLES_5,
    [ADC_CHANNEL_SAMPLING_12_5_CYCLES]  = LL_ADC_SAMPLINGTIME_12CYCLES_5,
    [ADC_CHANNEL_SAMPLING_19_5_CYCLES]  = LL_ADC_SAMPLINGTIME_19CYCLES_5,
    [ADC_CHANNEL_SAMPLING_39_5_CYCLES]  = LL_ADC_SAMPLINGTIME_39CYCLES_5,
    [ADC_CHANNEL_SAMPLING_79_5_CYCLES]  = LL_ADC_SAMPLINGTIME_79CYCLES_5,
    [ADC_CHANNEL_SAMPLING_160_5_CYCLES] = LL_ADC_SAMPLINGTIME_160CYCLES_5,
};


/** Common sampling time register index (0 = SMP1, 1 = SMP2) -> LL_ADC_SAMPLINGTIME_COMMON_x (SMPSELx value) */
static const uint32_t adc_SamplingSlotLut[ ADC_SAMPLING_SLOT_CNT ] =
{
    LL_ADC_SAMPLINGTIME_COMMON_1,
    LL_ADC_SAMPLINGTIME_COMMON_2,
};


/** adc_AwdId_t -> LL_ADC_AWDx */
static const uint32_t adc_AwdIdLut[ ADC_AWD_CNT ] =
{
    [ADC_AWD_1] = LL_ADC_AWD1,
    [ADC_AWD_2] = LL_ADC_AWD2,
    [ADC_AWD_3] = LL_ADC_AWD3,
};


/** adc_ChannelId_t -> LL encoding of the channel monitored by analog watch-dog 1 (AWD1CH, AWD1SGL, AWD1EN) */
static const uint32_t adc_Awd1ChannelLut[ ADC_CHANNEL_CNT ] =
{
    [ADC_CHANNEL_0]  = LL_ADC_AWD_CHANNEL_0_REG,
    [ADC_CHANNEL_1]  = LL_ADC_AWD_CHANNEL_1_REG,
    [ADC_CHANNEL_2]  = LL_ADC_AWD_CHANNEL_2_REG,
    [ADC_CHANNEL_3]  = LL_ADC_AWD_CHANNEL_3_REG,
    [ADC_CHANNEL_4]  = LL_ADC_AWD_CHANNEL_4_REG,
    [ADC_CHANNEL_5]  = LL_ADC_AWD_CHANNEL_5_REG,
    [ADC_CHANNEL_6]  = LL_ADC_AWD_CHANNEL_6_REG,
    [ADC_CHANNEL_7]  = LL_ADC_AWD_CHANNEL_7_REG,
    [ADC_CHANNEL_8]  = LL_ADC_AWD_CHANNEL_8_REG,
    [ADC_CHANNEL_9]  = LL_ADC_AWD_CHANNEL_9_REG,
    [ADC_CHANNEL_10] = LL_ADC_AWD_CHANNEL_10_REG,
    [ADC_CHANNEL_11] = LL_ADC_AWD_CHANNEL_11_REG,
    [ADC_CHANNEL_12] = LL_ADC_AWD_CHANNEL_12_REG,
    [ADC_CHANNEL_13] = LL_ADC_AWD_CHANNEL_13_REG,
    [ADC_CHANNEL_14] = LL_ADC_AWD_CHANNEL_14_REG,
    [ADC_CHANNEL_15] = LL_ADC_AWD_CHANNEL_15_REG,
    [ADC_CHANNEL_16] = LL_ADC_AWD_CHANNEL_16_REG,
    [ADC_CHANNEL_17] = LL_ADC_AWD_CHANNEL_17_REG,
    [ADC_CHANNEL_18] = LL_ADC_AWD_CHANNEL_18_REG,
    [ADC_CHANNEL_19] = LL_ADC_AWD_CHANNEL_19_REG,
    [ADC_CHANNEL_20] = LL_ADC_AWD_CHANNEL_20_REG,
    [ADC_CHANNEL_21] = LL_ADC_AWD_CHANNEL_21_REG,
    [ADC_CHANNEL_22] = LL_ADC_AWD_CHANNEL_22_REG,
};

/* AWD2CH / AWD3CH are 23 bits wide like CHSEL (AWDxCH[22:0], RM0490 Rev 6 16.12.13 / 16.12.14).
 * CMSIS defines ADC_AWD2CR_AWD2CH / ADC_AWD3CR_AWD3CH as 19 bits (0x7FFFF), so the field is written
 * with ADC_AWD_CHANNEL_MASK_ALL and verified by read-back in Adc_Set_AwdChannels(). */
_Static_assert( ADC_CHSELR_CHSEL == ADC_AWD_CHANNEL_MASK_ALL,
                "Adc: ADC_AWD_CHANNEL_MASK_ALL differs from ADC_CHSELR.CHSEL." );


/** adc_RegTriggerMode_t -> LL_ADC_REG_CONV_x (CONT) and LL_ADC_REG_SEQ_DISCONT_x (DISCEN).
 *  CONT = 1 is used only without DISCEN (RM0490 Rev 6 16.4.11: DISCEN = 1 and CONT = 1 is forbidden). */
static const adc_RegTriggerModeConfig_t adc_RegTriggerModeLut[ ADC_REG_TRIGGER_MODE_CNT ] =
{
    [ADC_REG_TRIGGER_MODE_SINGLE]        = { .ConvMode = LL_ADC_REG_CONV_SINGLE,
                                             .Discont  = LL_ADC_REG_SEQ_DISCONT_DISABLE },
    [ADC_REG_TRIGGER_MODE_CONTINUOUS]    = { .ConvMode = LL_ADC_REG_CONV_CONTINUOUS,
                                             .Discont  = LL_ADC_REG_SEQ_DISCONT_DISABLE },
    [ADC_REG_TRIGGER_MODE_DISCONT_1RANK] = { .ConvMode = LL_ADC_REG_CONV_SINGLE,
                                             .Discont  = LL_ADC_REG_SEQ_DISCONT_1RANK },
};


/** adc_ClkDiv_t -> numeric value of the ADC kernel clock divider */
static const uint32_t adc_ClkDivValueLut[ ADC_CLK_DIV_CNT ] =
{
    [ADC_CLK_DIV_1]   = 1u,
    [ADC_CLK_DIV_2]   = 2u,
    [ADC_CLK_DIV_4]   = 4u,
    [ADC_CLK_DIV_6]   = 6u,
    [ADC_CLK_DIV_8]   = 8u,
    [ADC_CLK_DIV_10]  = 10u,
    [ADC_CLK_DIV_12]  = 12u,
    [ADC_CLK_DIV_16]  = 16u,
    [ADC_CLK_DIV_32]  = 32u,
    [ADC_CLK_DIV_64]  = 64u,
    [ADC_CLK_DIV_128] = 128u,
    [ADC_CLK_DIV_256] = 256u,
};


/** adc_ChannelSampling_t -> sampling time in ADC clock half cycles (1.5 cycles == 3 half cycles) */
static const uint32_t adc_SamplingHalfCyclesLut[ ADC_CHANNEL_SAMPLING_CNT ] =
{
    [ADC_CHANNEL_SAMPLING_1_5_CYCLES]   = 3u,
    [ADC_CHANNEL_SAMPLING_3_5_CYCLES]   = 7u,
    [ADC_CHANNEL_SAMPLING_7_5_CYCLES]   = 15u,
    [ADC_CHANNEL_SAMPLING_12_5_CYCLES]  = 25u,
    [ADC_CHANNEL_SAMPLING_19_5_CYCLES]  = 39u,
    [ADC_CHANNEL_SAMPLING_39_5_CYCLES]  = 79u,
    [ADC_CHANNEL_SAMPLING_79_5_CYCLES]  = 159u,
    [ADC_CHANNEL_SAMPLING_160_5_CYCLES] = 321u,
};


/** adc_ChannelInput_t -> minimum sampling time in ns required by the connected signal */
static const adc_TimeNs_t adc_SamplingMinNsLut[ ADC_CHANNEL_INPUT_CNT ] =
{
    [ADC_CHANNEL_INPUT_PIN_SINGLE] = ADC_SAMPLING_MIN_NONE_NS,
    [ADC_CHANNEL_INPUT_TEMP]       = ADC_SAMPLING_MIN_TEMP_NS,
    [ADC_CHANNEL_INPUT_VREF]       = ADC_SAMPLING_MIN_VREF_NS,
    [ADC_CHANNEL_INPUT_VDDA]       = ADC_SAMPLING_MIN_NONE_NS,
    [ADC_CHANNEL_INPUT_VSSA]       = ADC_SAMPLING_MIN_NONE_NS,
};


/** adc_TransferMode_t -> data transfer mode handler */
static const adc_XferModeIf_t adc_XferModeLut[ ADC_TRANSFER_MODE_CNT ] =
{
    [ADC_TRANSFER_MODE_DMA]  = { .CheckConfig = Adc_Dma_Check_Config,
                                 .Init        = Adc_Dma_Init,
                                 .Deinit      = Adc_Dma_Deinit,
                                 .Start       = Adc_Dma_Start,
                                 .Stop        = Adc_Dma_Stop },
    [ADC_TRANSFER_MODE_ISR]  = { .CheckConfig = Adc_Isr_Check_Config,
                                 .Init        = Adc_Isr_Init,
                                 .Deinit      = Adc_Isr_Deinit,
                                 .Start       = Adc_Isr_Start,
                                 .Stop        = Adc_Isr_Stop },
    [ADC_TRANSFER_MODE_POLL] = { .CheckConfig = Adc_Poll_Check_Config,
                                 .Init        = Adc_Poll_Init,
                                 .Deinit      = Adc_Poll_Deinit,
                                 .Start       = Adc_Poll_Start,
                                 .Stop        = Adc_Poll_Stop },
};


/** adc_TransferMode_t -> regular group overrun behavior. DMA keeps the unread result, so a lost
 *  sample is reported as overrun error; ISR / POLL keep the latest result in DR. */
static const uint32_t adc_OvrModeLut[ ADC_TRANSFER_MODE_CNT ] =
{
    [ADC_TRANSFER_MODE_DMA]  = LL_ADC_REG_OVR_DATA_PRESERVED,
    [ADC_TRANSFER_MODE_ISR]  = LL_ADC_REG_OVR_DATA_OVERWRITTEN,
    [ADC_TRANSFER_MODE_POLL] = LL_ADC_REG_OVR_DATA_OVERWRITTEN,
};


/** adc_FlagId_t -> LL_ADC_FLAG_x (ADC_ISR bit) */
static const uint32_t adc_FlagLut[ ADC_FLAG_CNT ] =
{
    [ADC_FLAG_REG_EOC] = LL_ADC_FLAG_EOC,
    [ADC_FLAG_REG_EOS] = LL_ADC_FLAG_EOS,
    [ADC_FLAG_REG_OVR] = LL_ADC_FLAG_OVR,
    [ADC_FLAG_AWD1]    = LL_ADC_FLAG_AWD1,
    [ADC_FLAG_AWD2]    = LL_ADC_FLAG_AWD2,
    [ADC_FLAG_AWD3]    = LL_ADC_FLAG_AWD3,
};


/** Shadow copy of the last clock source selected via Adc_Set_ClockSource(). The source is
 *  given by the RCC kernel clock multiplexer and the CKMODE field - the Rcc abstraction
 *  provides no read-back of the multiplexer, so a shadow is kept (same approach as the
 *  STM32H5 module). SYSCLK is the reset state (ADCSEL = 0, CKMODE = 0). */
static adc_ClkSrc_t adc_ShadowClkSrc = ADC_CLK_SRC_SYSCLK;


/** Shadow copy of the last input type selected via Adc_Set_ChannelInput(), per
 *  peripheral/channel. The internal channels have no input selection in HW (the
 *  channel number selects the signal), so a shadow is kept for the read-back. */
static adc_ChannelInput_t adc_ShadowChannelInput[ ADC_PERIPH_CNT ][ ADC_CHANNEL_CNT ];


/** Channels of the regular sequence configured by the last successful Adc_PeriphInit(), per
 *  peripheral (ADC_AWD_CHANNEL_MASK_NONE after Adc_Deinit()). Adc_AwdInit() accepts only
 *  monitored channels which are converted. */
static adc_AwdChannelMask_t adc_ShadowRegChannels[ ADC_PERIPH_CNT ];


/** Channels whose sampling time was selected by Adc_Set_SamplingTime() since the last
 *  Adc_PeriphInit() / Adc_Deinit(), per peripheral. The channels share two common sampling
 *  time registers (SMP1 / SMP2, RM0490 Rev 6 16.4.9) - a register used by one of these
 *  channels is not rewritten for another sampling time. */
static adc_AwdChannelMask_t adc_ShadowSamplingChannels[ ADC_PERIPH_CNT ];


/** Regular group data transfer runtime context per peripheral (shared with mode handlers
 *  through Adc_Get_XferContext()) */
static adc_XferContext_t adc_XferContext[ ADC_PERIPH_CNT ];

/* ========================= EXPORTED FUNCTIONS ============================= */


/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
adc_ModuleVersion_t Adc_Get_ModuleVersion( void )
{
    adc_ModuleVersion_t retVersion;

    retVersion.Major = ADC_MAJOR_VERSION;
    retVersion.Minor = ADC_MINOR_VERSION;
    retVersion.Patch = ADC_PATCH_VERSION;

    return (retVersion);
}


/**
 * \brief Initializes module Adc
 *
 * Configures the ADC clock source and clock divider, then initializes every peripheral from
 * adcConfig->PeriphConfig[] that is in use (see \ref Adc_PeriphInit()).
 *
 * \note  adcConfig->PeriphConfig[] is indexed by \ref adc_PeriphId_t. A slot with
 *        RegChannelsCnt == 0 is treated as "peripheral not used" and is skipped. For a used slot,
 *        PeriphConfig[ i ].PeriphId must be equal to i, otherwise \ref ADC_REQUEST_ERROR is returned.
 *
 * \note  ADC kernel clock frequency (source frequency / divider) must be within
 *        ADC_CLK_FREQ_MIN_HZ - ADC_CLK_FREQ_MAX_HZ, it is checked before any register is modified.
 *
 * \note  If initialization of any peripheral fails, all peripherals initialized by this call
 *        are deinitialized (see \ref Adc_Deinit()) and \ref ADC_REQUEST_ERROR is returned.
 *
 * \pre   All ADC peripherals must be disabled (ADEN = 0). Otherwise \ref ADC_REQUEST_ERROR is
 *        returned and no register is modified (checked by Adc_Set_ClockSource() / Adc_Set_ClockDivider()).
 *
 * \param adcConfig [in]: Pointer to module configuration structure \ref adc_Config_t (clock source,
 *                        clock divider, per-peripheral configuration). Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Init( adc_Config_t * const adcConfig )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    adc_FunctionState_t clkConfOk = ADC_FUNCTION_INACTIVE;

    if( ADC_NULL_PTR != adcConfig )
    {
        /* ------------------------------------------------------------------ */
        /* ---------------------- Clock configuration ----------------------- */
        /* ------------------------------------------------------------------ */

        /* Resulting ADC kernel clock frequency is validated before any register is modified */
        retState = Adc_Check_ClockFreq( adcConfig->ClockSource, adcConfig->ClockDivider );

        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_ClockSource( adcConfig->ClockSource );
        }
        else
        {
            /* Previous step failed */
        }

        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_ClockDivider( adcConfig->ClockDivider );
        }
        else
        {
            /* Previous step failed */
        }

        if( ADC_REQUEST_OK == retState )
        {
            /* All ADC peripherals were disabled (checked by clock configuration) - every
             * peripheral touched from now on is owned by this initialization */
            clkConfOk = ADC_FUNCTION_ACTIVE;
        }
        else
        {
            /* Clock configuration failed, peripherals are not initialized */
            clkConfOk = ADC_FUNCTION_INACTIVE;
        }

        /* ------------------------------------------------------------------ */
        /* -------------------- Peripherals configuration ------------------- */
        /* ------------------------------------------------------------------ */

        for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx ++ )
        {
            adc_PeriphConfig_t * const periphCfg = &adcConfig->PeriphConfig[ periphIdx ];

            if( ADC_REQUEST_OK != retState )
            {
                /* Previous step failed - remaining peripherals are not configured */
            }
            else if( 0u == periphCfg->RegChannelsCnt )
            {
                /* Peripheral is not used - nothing to configure */
            }
            else if( periphIdx != periphCfg->PeriphId )
            {
                /* PeriphConfig[] slot does not match its peripheral identification */
                retState = ADC_REQUEST_ERROR;
            }
            else
            {
                retState = Adc_PeriphInit( periphCfg );
            }
        }

        /* ------------------------------------------------------------------ */
        /* --------------------- Initialization result ---------------------- */
        /* ------------------------------------------------------------------ */

        if( ( ADC_REQUEST_OK      != retState  ) &&
            ( ADC_FUNCTION_ACTIVE == clkConfOk )    )
        {
            /* Initialization failed - all used peripherals are returned to the disabled state */
            for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx ++ )
            {
                if( 0u != adcConfig->PeriphConfig[ periphIdx ].RegChannelsCnt )
                {
                    /* Result is intentionally not evaluated, initialization is already reported as failed */
                    (void)Adc_Deinit( periphIdx );
                }
                else
                {
                    /* Peripheral is not used - nothing to deinitialize */
                }
            }
        }
        else
        {
            /* Initialization succeeded or no peripheral was touched */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Initializes a single Adc channel (channel input and sampling time)
 *
 * \note  ADC resolution is an instance-wide HW setting; it is modeled in
 *        adc_PeriphConfig_t.Resolution and applied once per peripheral by Adc_PeriphInit()
 *        (via Adc_Set_Resolution()), not here.
 *
 * \note  Channel input is applied first (see Adc_Set_ChannelInput()), sampling time only if the
 *        channel input was applied successfully (see Adc_Set_SamplingTime(): the channels share
 *        two common sampling time registers SMP1 / SMP2).
 *
 * \note  Sampling time must satisfy the minimum sampling time of the channel input
 *        (internal channels, see Adc_Check_SamplingTime()) at the active ADC kernel clock.
 *
 * \pre   No conversion may be ongoing on the peripheral (ADSTART = 0). Otherwise
 *        \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param periphId      [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelConfig [in]: Pointer to channel configuration structure \ref adc_ChannelConfig_t.
 *                            Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_ChannelInit( adc_PeriphId_t periphId, adc_ChannelConfig_t * const channelConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId      ) &&
        ( ADC_NULL_PTR   != channelConfig )    )
    {
        const adc_RequestState_t convState     = Adc_Check_ConversionStopped( periphId );
        const adc_RequestState_t samplingState = Adc_Check_SamplingTime( channelConfig->ChannelInput,
                                                                         channelConfig->ChannelSampling );

        if( ADC_REQUEST_OK != convState )
        {
            /* Conversion is ongoing, channel configuration is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_REQUEST_OK != samplingState )
        {
            /* Sampling time is shorter than required by the channel input */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            /* Register write and read-back verification is done by Adc_Set_ChannelInput() */
            retState = Adc_Set_ChannelInput( periphId, channelConfig->ChannelId, channelConfig->ChannelInput );
        }

        if( ADC_REQUEST_OK == retState )
        {
            /* Register write and read-back verification is done by Adc_Set_SamplingTime() */
            retState = Adc_Set_SamplingTime( periphId, channelConfig->ChannelId, channelConfig->ChannelSampling );
        }
        else
        {
            /* Channel input was not applied, sampling time is not configured */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Deinitializes ADC peripheral
 *
 * Stops the ongoing regular conversion (Adc_Set_RegStop()), disables the peripheral
 * (Adc_Set_PeriphInactive()), releases data transfer handler resources (DMA request and channel,
 * interrupts) and disables the internal voltage regulator.
 *
 * \note  The data transfer handler is released after the disable, because the DMA request bits
 *        (DMAEN, DMACFG) are writable only while ADEN = 0 (RM0490 Rev 6 16.12.4).
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Deinit( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

        /* --- Stop ongoing conversion (register access verified by called function) --- */
        retState = Adc_Set_RegStop( periphId );

        /* --- Disable ADC --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_PeriphInactive( periphId );
        }
        else
        {
            /* Conversion could not be stopped, ADC is not disabled */
        }

        /* --- Release data transfer handler resources (DMA request and channel, interrupts) --- */
        if( ( ADC_REQUEST_OK      == retState                              ) &&
            ( ADC_FUNCTION_ACTIVE == adc_XferContext[ periphId ].InitState )    )
        {
            const adc_TransferMode_t xferMode = adc_XferContext[ periphId ].Config.TransferMode;

            retState = adc_XferModeLut[ xferMode ].Deinit( periphId );

            if( ADC_REQUEST_OK == retState )
            {
                adc_XferContext[ periphId ].InitState = ADC_FUNCTION_INACTIVE;
            }
            else
            {
                /* Data transfer handler resources could not be released */
            }
        }
        else
        {
            /* ADC could not be disabled or data transfer handler is not initialized */
        }

        /* --- Disable internal voltage regulator --- */
        if( ADC_REQUEST_OK == retState )
        {
            LL_ADC_DisableInternalRegulator( periphReg );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t regulatorOn = LL_ADC_IsInternalRegulatorEnabled( periphReg );

                if( 0u == regulatorOn )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Internal regulator disable has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Previous step failed, internal voltage regulator is not disabled */
        }

        if( ADC_REQUEST_OK == retState )
        {
            for( adc_ChannelId_t channelIdx = ADC_CHANNEL_0; ADC_CHANNEL_CNT > channelIdx; channelIdx ++ )
            {
                adc_ShadowChannelInput[ periphId ][ channelIdx ] = ADC_CHANNEL_INPUT_PIN_SINGLE;
            }

            /* No channel is converted - single channel analog watch-dog modes are rejected */
            adc_ShadowRegChannels[ periphId ] = ADC_AWD_CHANNEL_MASK_NONE;

            /* No channel keeps a common sampling time register */
            adc_ShadowSamplingChannels[ periphId ] = ADC_AWD_CHANNEL_MASK_NONE;
        }
        else
        {
            /* Previous step failed, stored channel configuration is kept */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Main task of module Adc
 *
 * This function shall be called in the main loop of the application or the task
 * scheduler. It shall be called periodically, depending on the module's
 * requirements.
 *
 * Services every peripheral initialized in ADC_TRANSFER_MODE_POLL (see Adc_Poll_Task()):
 * collects regular results into DataBuffer and reports overrun through the configured
 * callbacks. DMA and ISR modes need no periodic service.
 *
 * \note  In polling mode the task has to be called at least once per regular conversion,
 *        otherwise an overrun is reported (ADC_ERROR_OVERRUN).
 */
void Adc_Task( void )
{
    for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx ++ )
    {
        const adc_XferContext_t * const xferCtx = &adc_XferContext[ periphIdx ];

        if( ( ADC_FUNCTION_ACTIVE    == xferCtx->InitState           ) &&
            ( ADC_TRANSFER_MODE_POLL == xferCtx->Config.TransferMode )    )
        {
            /* Result is reported through the configured callbacks */
            (void)Adc_Poll_Task( periphIdx );
        }
        else
        {
            /* Peripheral is not serviced by polling */
        }
    }
}


/* -------------------------------------------------------------------------- */
/* -------------------------- Clock configuration --------------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Selects the ADC clock source (common for all ADC peripherals)
 *
 * The source is applied to the RCC kernel clock multiplexer (ADCSEL) and the ADC clock enable.
 * A source with a different RCC kernel clock than the active one releases the active source
 * first (Rcc_Set_PeriphInactive() returns the multiplexer to its reset value), because RCC
 * changes the multiplexer of a released clock only (STM32H5 module bug AB#1043).
 *
 * \note  PCLK selects the synchronous clock mode - the CKMODE field is written by
 *        Adc_Set_ClockDivider() (ADC_CLK_DIV_1 / 2 / 4 only). SYSCLK and HSIKER select the
 *        asynchronous clock mode with the ADC_CCR PRESC divider.
 *
 * \pre   All ADC peripherals must be disabled (ADEN = 0). Otherwise \ref ADC_REQUEST_ERROR is
 *        returned and RCC is not accessed.
 *
 * \param clkSource [in]: Required clock source, value from \ref adc_ClkSrc_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_ClockSource( adc_ClkSrc_t clkSource )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_CLK_SRC_CNT > clkSource )
    {
        const adc_RequestState_t periphsState = Adc_Check_AllPeriphsDisabled( );

        if( ADC_REQUEST_OK == periphsState )
        {
            const rcc_PeriphId_t rccActive = adc_ClkSrcRccLut[ adc_ShadowClkSrc ];
            const rcc_PeriphId_t rccNew    = adc_ClkSrcRccLut[ clkSource ];
            rcc_RequestState_t   rccState  = RCC_REQUEST_OK;

            if( rccActive != rccNew )
            {
                /* Active source is released - multiplexer returns to its reset value */
                rccState = Rcc_Set_PeriphInactive( rccActive );
            }
            else
            {
                /* Same RCC kernel clock (source already selected or SYSCLK <-> PCLK), clock enable is
                 * requested again */
            }

            if( RCC_REQUEST_OK == rccState )
            {
                rccState = Rcc_Set_PeriphActive( rccNew );
            }
            else
            {
                /* Active source could not be released, new source is not selected */
            }

            if( RCC_REQUEST_OK == rccState )
            {
                adc_ShadowClkSrc = clkSource;
                retState         = ADC_REQUEST_OK;
            }
            else
            {
                /* Clock source was not applied - shadow keeps the previous source */
                retState = ADC_REQUEST_ERROR;
            }
        }
        else
        {
            /* At least one ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the last clock source selected via Adc_Set_ClockSource()
 *
 * \note See the comment on adc_ShadowClkSrc: this is a shadow value, not a HW
 *       read-back, since the Rcc abstraction used here provides no read-back of the
 *       kernel clock multiplexer.
 *
 * \param clkSource [out]: Pointer to store the last selected clock source (\ref adc_ClkSrc_t).
 *                         Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_ClockSource( adc_ClkSrc_t * const clkSource )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_NULL_PTR != clkSource )
    {
        *clkSource = adc_ShadowClkSrc;
        retState   = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures the ADC clock divider
 *
 * - Clock source PCLK (synchronous mode): CKMODE = PCLK / 1, 2 or 4 (ADC_CLK_DIV_1 / 2 / 4 only).
 *   PCLK / 1 requires the AHB and APB prescalers in bypass (RCC dividers 1, RM0490 Rev 6 16.4.5).
 * - Clock source SYSCLK / HSIKER (asynchronous mode): CKMODE = 0, ADC_CCR PRESC = 1 - 256.
 *
 * \note  Resulting ADC kernel clock frequency (clock source selected by Adc_Set_ClockSource()
 *        / divider) must be within ADC_CLK_FREQ_MIN_HZ - ADC_CLK_FREQ_MAX_HZ. Otherwise
 *        \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \pre   All ADC peripherals must be disabled (ADEN = 0, ADC_CFGR2 and ADC_CCR PRESC are writable
 *        only while the ADC is disabled). Otherwise \ref ADC_REQUEST_ERROR is returned and no
 *        register is modified.
 *
 * \param clkDiv [in]: Required ADC clock divider, value from \ref adc_ClkDiv_t.
 *                     While clock source is PCLK only ADC_CLK_DIV_1/2/4 are allowed.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_ClockDivider( adc_ClkDiv_t clkDiv )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_CLK_DIV_CNT > clkDiv )
    {
        const adc_RequestState_t periphsState = Adc_Check_AllPeriphsDisabled( );
        const adc_RequestState_t clkState     = Adc_Check_ClockFreq( adc_ShadowClkSrc, clkDiv );

        if( ADC_REQUEST_OK != clkState )
        {
            /* Divider is not available for the clock source or the resulting ADC kernel clock
             * frequency is out of the allowed range */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_REQUEST_OK != periphsState )
        {
            /* At least one ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            uint32_t llClkMode = LL_ADC_CLOCK_ASYNC;

            if( ADC_CLK_SRC_PCLK == adc_ShadowClkSrc )
            {
                /* Synchronous clock mode - divider in CKMODE, ADC_CCR PRESC is not used */
                llClkMode = adc_ClkDivSyncLut[ clkDiv ];
            }
            else
            {
                /* Asynchronous clock mode - divider in ADC_CCR PRESC */
                llClkMode = LL_ADC_CLOCK_ASYNC;
                LL_ADC_SetCommonClock( ADC1_COMMON, adc_ClkDivAsyncLut[ clkDiv ] );
            }

            for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx ++ )
            {
                LL_ADC_SetClock( adc_PeriphConf[ periphIdx ].PeriphReg, llClkMode );
            }

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                adc_ClkDiv_t             clkDivReg = ADC_CLK_DIV_CNT;
                const adc_RequestState_t readState = Adc_Get_ClockDivider( &clkDivReg );

                if( ( ADC_REQUEST_OK == readState ) &&
                    ( clkDiv         == clkDivReg )    )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Clock divider has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back the ADC clock divider
 *
 * CKMODE of ADC1 selects the decoding: asynchronous mode (CKMODE = 0) returns the ADC_CCR PRESC
 * divider, synchronous mode returns the PCLK divider of CKMODE.
 *
 * \param clkDiv [out]: Pointer to store the current clock divider (\ref adc_ClkDiv_t).
 *                      Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise (also for a reserved PRESC value)
 *         returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_ClockDivider( adc_ClkDiv_t * const clkDiv )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_NULL_PTR != clkDiv )
    {
        const uint32_t llClkMode = LL_ADC_GetClock( adc_PeriphConf[ ADC_PERIPH_1 ].PeriphReg );
        const uint32_t llPresc   = LL_ADC_GetCommonClock( ADC1_COMMON );

        if( LL_ADC_CLOCK_ASYNC == llClkMode )
        {
            for( adc_ClkDiv_t divIdx = ADC_CLK_DIV_1; ADC_CLK_DIV_CNT > divIdx; divIdx ++ )
            {
                if( adc_ClkDivAsyncLut[ divIdx ] == llPresc )
                {
                    *clkDiv  = divIdx;
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Register holds another divider */
                }
            }
        }
        else
        {
            for( adc_ClkDiv_t divIdx = ADC_CLK_DIV_1; ADC_CLK_DIV_SYNC_CNT > divIdx; divIdx ++ )
            {
                if( adc_ClkDivSyncLut[ divIdx ] == llClkMode )
                {
                    *clkDiv  = divIdx;
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Register holds another divider */
                }
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/* -------------------------------------------------------------------------- */
/* ------------------------ Peripheral configuration ------------------------ */
/* -------------------------------------------------------------------------- */

/**
 * \brief Initializes an ADC peripheral: internal regulator, channel inputs and sampling times,
 *        resolution, trigger source / edge / conversion mode, sequencer mode, data transfer
 *        handler, calibration + enable (Adc_Set_PeriphActive()) and channel selection
 *
 * Configuration rules (the whole configuration is validated before any register is modified):
 * - RegChannelsCnt: 1 - 23. Only the first RegChannelsCnt slots of RegChannels[] are used, the
 *   remaining slots are ignored. Slot index selects the rank (RegChannels[ 0 ] == rank 1).
 * - Every used slot must have a valid ChannelId, ChannelInput and ChannelSampling. ChannelInput
 *   must be available for the channel (GPIO pin wired for PIN_SINGLE, internal signal connected
 *   to ChannelId for TEMP / VREF / VDDA / VSSA).
 * - ChannelSampling must satisfy the minimum sampling time of the channel input at the active
 *   ADC kernel clock (see Adc_Check_SamplingTime()). The channels of the sequence may use at
 *   most 2 different sampling times (common registers SMP1 / SMP2, RM0490 Rev 6 16.4.9).
 * - The same channel may be used in several ranks, but always with the same ChannelInput and
 *   ChannelSampling - both are per-channel HW settings, not per-rank ones.
 * - Sequence (RM0490 Rev 6 16.4.8): up to 8 ranks with channels 0 - 14 are converted in any order
 *   (fully configurable sequencer, CHSELRMOD = 1). Other sequences must convert every channel once
 *   in strictly ascending (SCANDIR = 0) or strictly descending (SCANDIR = 1) channel order
 *   (CHSELRMOD = 0). Other sequences are rejected.
 * - RegTriggerEdge must be valid, but is ignored for a software trigger.
 * - DataConfig: see Adc_Check_DataConfig(). Regular data transfer starts with Adc_Set_RegStart().
 *
 * \note  ADC_CFGR1 / ADC_CFGR2 are written while the ADC is disabled (RM0490 Rev 6 16.4.7), the
 *        channel selection ADC_CHSELR after the enable (channel configuration ready flag CCRDY).
 *
 * \note  If any initialization step fails after the peripheral was taken over (ADC disabled at
 *        entry), the peripheral is deinitialized (see \ref Adc_Deinit()) and \ref ADC_REQUEST_ERROR
 *        is returned.
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, no disable or calibration ongoing).
 *        Otherwise \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param adcConfig [in]: Pointer to peripheral configuration structure \ref adc_PeriphConfig_t.
 *                        Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_PeriphInit( adc_PeriphConfig_t * const adcConfig )
{
    adc_RequestState_t  retState    = ADC_REQUEST_ERROR;
    adc_FunctionState_t initStarted = ADC_FUNCTION_INACTIVE;
    adc_SeqConfig_t     seqConfig   = { .SeqMode = LL_ADC_REG_SEQ_FIXED,
                                        .ScanDir = LL_ADC_REG_SEQ_SCAN_DIR_FORWARD,
                                        .Chselr  = 0u };

    /* Complete configuration is validated before any register is modified (ADC_NULL_PTR included) */
    retState = Adc_Check_PeriphConfig( adcConfig );

    /* Sequencer settings of the sequence (sequences not supported by the HW are rejected) */
    if( ADC_REQUEST_OK == retState )
    {
        retState = Adc_Get_SeqConfig( adcConfig, &seqConfig );
    }
    else
    {
        /* Configuration is already invalid */
    }

    if( ADC_REQUEST_OK == retState )
    {
        const adc_PeriphId_t periphId = adcConfig->PeriphId;

        /* ADC_CFGR1 / ADC_CFGR2 and calibration require ADEN = 0 - ADC has to be disabled before (re)initialization */
        retState = Adc_Check_PeriphDisabled( periphId );

        if( ADC_REQUEST_OK == retState )
        {
            /* Peripheral is taken over by this initialization, it is deinitialized on failure */
            initStarted = ADC_FUNCTION_ACTIVE;
        }
        else
        {
            /* Peripheral is running - it is not touched */
            initStarted = ADC_FUNCTION_INACTIVE;
        }

        /* --- Internal voltage regulator start-up --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_Regulator( periphId );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Channel input and sampling time of every slot --- */
        if( ADC_REQUEST_OK == retState )
        {
            /* Common sampling time registers are assigned again to the channels of the sequence */
            adc_ShadowSamplingChannels[ periphId ] = ADC_AWD_CHANNEL_MASK_NONE;

            for( adc_RegSequenceId_t slotIdx = ADC_REG_SEQUENCE_1; adcConfig->RegChannelsCnt > slotIdx; slotIdx ++ )
            {
                if( ADC_REQUEST_OK == retState )
                {
                    retState = Adc_ChannelInit( periphId, &adcConfig->RegChannels[ slotIdx ] );
                }
                else
                {
                    /* Previous slot failed, remaining slots are not configured */
                }
            }
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Resolution, trigger source, trigger edge and conversion mode (ADEN = 0) --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_Resolution( periphId, adcConfig->Resolution );
        }
        else
        {
            /* Previous step failed */
        }

        if( ADC_REQUEST_OK == retState )
        {
            /* Trigger source change keeps the previous edge, configured edge is written afterwards */
            retState = Adc_Set_TriggerSrc( periphId, adcConfig->RegTriggerId );
        }
        else
        {
            /* Previous step failed */
        }

        if( ( ADC_REQUEST_OK           == retState                ) &&
            ( ADC_REG_TRIGGER_SOFTWARE != adcConfig->RegTriggerId )    )
        {
            retState = Adc_Set_TriggerEdge( periphId, adcConfig->RegTriggerEdge );
        }
        else
        {
            /* Previous step failed or software trigger has no edge */
        }

        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_TriggerMode( periphId, adcConfig->RegTriggerMode );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Sequencer mode and scan direction (ADEN = 0) --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_SeqMode( periphId, &seqConfig );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Data transfer handler (DMA / ISR / POLL) incl. overrun behavior and DMA request (ADEN = 0) --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_XferInit( periphId, &adcConfig->DataConfig );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Calibration and enable (register access verified by called function) --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_PeriphActive( periphId );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Channel selection (ADEN = 1, channel configuration ready flag) --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_RegSequencer( periphId, seqConfig.Chselr );
        }
        else
        {
            /* Previous step failed */
        }

        /* --- Channels converted by the sequence (analog watch-dog channel check) --- */
        if( ADC_REQUEST_OK == retState )
        {
            adc_AwdChannelMask_t regChannels = ADC_AWD_CHANNEL_MASK_NONE;

            for( adc_RegSequenceId_t slotIdx = ADC_REG_SEQUENCE_1; adcConfig->RegChannelsCnt > slotIdx; slotIdx ++ )
            {
                regChannels |= ADC_CHANNEL_TO_AWD_MASK( adcConfig->RegChannels[ slotIdx ].ChannelId );
            }

            adc_ShadowRegChannels[ periphId ] = regChannels;
        }
        else
        {
            /* Initialization failed - a taken over peripheral is deinitialized below (channels are cleared) */
        }

        /* --- Initialization result --- */
        if( ( ADC_REQUEST_OK      != retState    ) &&
            ( ADC_FUNCTION_ACTIVE == initStarted )    )
        {
            /* Result is intentionally not evaluated, initialization is already reported as failed */
            (void)Adc_Deinit( periphId );
        }
        else
        {
            /* Initialization succeeded or the peripheral was not touched */
        }
    }
    else
    {
        /* Invalid configuration - no register is modified */
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the regular group conversion trigger source
 *
 * \note  If the required trigger source is already selected, no register is modified
 *        (trigger edge is kept).
 *
 * \note  On change to an external trigger source the currently configured trigger edge is
 *        kept. If the current trigger source is software (no edge configured), rising edge
 *        is used - call Adc_Set_TriggerEdge() afterwards if another edge is needed.
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, ADC_CFGR1 is writable only while the ADC is
 *        disabled, RM0490 Rev 6 16.12.4). Otherwise \ref ADC_REQUEST_ERROR is returned and no
 *        register is modified.
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerSrc [in]: Required regular group trigger source, value from \ref adc_RegTriggerId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_TriggerSrc( adc_PeriphId_t periphId, adc_RegTriggerId_t triggerSrc )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT      > periphId   ) &&
        ( ADC_REG_TRIGGER_CNT > triggerSrc )    )
    {
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );

        if( ADC_REQUEST_OK == periphState )
        {
            ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;
            const uint32_t      llSource  = adc_RegTriggerSrcLut[ triggerSrc ];
            const uint32_t      curSource = LL_ADC_REG_GetTriggerSource( periphReg );
            const uint32_t      curEdge   = LL_ADC_REG_GetTriggerEdge( periphReg );
            uint32_t            llEdge    = LL_ADC_REG_TRIG_SOFTWARE;

            if( llSource == curSource )
            {
                /* Trigger source is already selected, no change - trigger edge is kept */
                retState = ADC_REQUEST_OK;
            }
            else
            {
                if( ADC_REG_TRIGGER_SOFTWARE == triggerSrc )
                {
                    /* Software trigger - no edge (EXTEN = 0) */
                    llEdge = LL_ADC_REG_TRIG_SOFTWARE;
                }
                else if( LL_ADC_REG_TRIG_SOFTWARE == curEdge )
                {
                    /* Change from software trigger - no edge configured yet, rising edge is used */
                    llEdge = LL_ADC_REG_TRIG_EXT_RISING;
                }
                else
                {
                    /* Change between external triggers - current edge is kept */
                    llEdge = curEdge;
                }

                /* Trigger source and edge are written at once (EXTSEL + EXTEN), LL literal carries rising edge */
                LL_ADC_REG_SetTriggerSource( periphReg,
                                             ( llSource & ( ~LL_ADC_REG_TRIG_EXT_RISINGFALLING ) ) | llEdge );

                for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
                {
                    const uint32_t sourceReg = LL_ADC_REG_GetTriggerSource( periphReg );
                    const uint32_t edgeReg   = LL_ADC_REG_GetTriggerEdge( periphReg );

                    if( ( llSource == sourceReg ) &&
                        ( llEdge   == edgeReg   )    )
                    {
                        retState = ADC_REQUEST_OK;
                        break;
                    }
                    else
                    {
                        /* Trigger source has not yet been applied, keep return state as error */
                        retState = ADC_REQUEST_ERROR;
                    }
                }
            }
        }
        else
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back the regular group conversion trigger source
 *
 * \note  Only the trigger source is compared, the configured edge does not influence the result.
 *
 * \param periphId    [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerSrc [out]: Pointer to store the current trigger source (\ref adc_RegTriggerId_t).
 *                          Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise (also for a trigger reserved on the device)
 *         returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_TriggerSrc( adc_PeriphId_t periphId, adc_RegTriggerId_t * const triggerSrc )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId   ) &&
        ( ADC_NULL_PTR   != triggerSrc )    )
    {
        const uint32_t llTriggerSrc = LL_ADC_REG_GetTriggerSource( adc_PeriphConf[ periphId ].PeriphReg );

        for( adc_RegTriggerId_t triggerId = ADC_REG_TRIGGER_SOFTWARE; ADC_REG_TRIGGER_CNT > triggerId; triggerId ++ )
        {
            if( adc_RegTriggerSrcLut[ triggerId ] == llTriggerSrc )
            {
                *triggerSrc = triggerId;
                retState    = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Register holds another trigger source */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the regular group conversion mode: single, continuous or discontinuous
 *        (CONT, DISCEN)
 *
 * - ADC_REG_TRIGGER_MODE_SINGLE:        CONT = 0, DISCEN = 0 - every trigger converts the whole sequence
 * - ADC_REG_TRIGGER_MODE_CONTINUOUS:    CONT = 1, DISCEN = 0 - the sequence is converted repeatedly
 *                                       after the first trigger
 * - ADC_REG_TRIGGER_MODE_DISCONT_1RANK: CONT = 0, DISCEN = 1 - every trigger converts the next rank
 *                                       of the sequence (the trigger after the end of sequence starts
 *                                       with rank 1)
 *
 * \note  CONT and DISCEN are never set at the same time (forbidden by RM0490 Rev 6 16.4.11): the bit,
 *        which is cleared, is written and verified first.
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, ADC_CFGR1 is writable only while the ADC is
 *        disabled). Otherwise \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param periphId    [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerMode [in]: Required conversion mode, value from \ref adc_RegTriggerMode_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_TriggerMode( adc_PeriphId_t periphId, adc_RegTriggerMode_t triggerMode )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT           > periphId    ) &&
        ( ADC_REG_TRIGGER_MODE_CNT > triggerMode )    )
    {
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );
        const uint32_t           llConvMode  = adc_RegTriggerModeLut[ triggerMode ].ConvMode;
        const uint32_t           llDiscont   = adc_RegTriggerModeLut[ triggerMode ].Discont;

        if( ADC_REQUEST_OK != periphState )
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else if( LL_ADC_REG_CONV_CONTINUOUS == llConvMode )
        {
            /* DISCEN is cleared before CONT is set */
            retState = Adc_Set_RegDiscontMode( periphId, llDiscont );

            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Set_RegContMode( periphId, llConvMode );
            }
            else
            {
                /* Discontinuous mode could not be cleared, CONT is not set */
            }
        }
        else
        {
            /* CONT is cleared before DISCEN is set */
            retState = Adc_Set_RegContMode( periphId, llConvMode );

            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Set_RegDiscontMode( periphId, llDiscont );
            }
            else
            {
                /* Continuous mode could not be cleared, DISCEN is not set */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back the regular group conversion mode (single / continuous / discontinuous)
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerMode [out]: Pointer to store the current conversion mode (\ref adc_RegTriggerMode_t).
 *                           Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise (also for CONT = 1 together with DISCEN = 1,
 *         a state not configured by the module) returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_TriggerMode( adc_PeriphId_t periphId, adc_RegTriggerMode_t * const triggerMode )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId    ) &&
        ( ADC_NULL_PTR   != triggerMode )    )
    {
        ADC_TypeDef * const periphReg  = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      llConvMode = LL_ADC_REG_GetContinuousMode( periphReg );
        const uint32_t      llDiscont  = LL_ADC_REG_GetSequencerDiscont( periphReg );

        for( adc_RegTriggerMode_t modeIdx = ADC_REG_TRIGGER_MODE_SINGLE;
             ADC_REG_TRIGGER_MODE_CNT > modeIdx;
             modeIdx ++ )
        {
            if( ( adc_RegTriggerModeLut[ modeIdx ].ConvMode == llConvMode ) &&
                ( adc_RegTriggerModeLut[ modeIdx ].Discont  == llDiscont  )    )
            {
                *triggerMode = modeIdx;
                retState     = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Register state is not the one of this mode */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the regular group external trigger active edge
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, ADC_CFGR1 is writable only while the ADC is
 *        disabled). Otherwise \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \pre   Regular group trigger source must be external (see Adc_Set_TriggerSrc()).
 *        For software trigger (EXTEN = 0) the request is rejected: \ref ADC_REQUEST_ERROR
 *        is returned and no register is modified (writing an edge would enable the
 *        external trigger).
 *
 * \param periphId    [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerEdge [in]: Required external trigger edge, value from \ref adc_TriggerEdge_t
 *                          (ADC_TRIGGER_EDGE_RISING / ADC_TRIGGER_EDGE_FALLING / ADC_TRIGGER_EDGE_BOTH)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_TriggerEdge( adc_PeriphId_t periphId, adc_TriggerEdge_t triggerEdge )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT       > periphId    ) &&
        ( ADC_TRIGGER_EDGE_CNT > triggerEdge )    )
    {
        ADC_TypeDef * const      periphReg   = adc_PeriphConf[ periphId ].PeriphReg;
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );
        const uint32_t           swTrigger   = LL_ADC_REG_IsTriggerSourceSWStart( periphReg );

        if( ADC_REQUEST_OK != periphState )
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else if( 0u != swTrigger )
        {
            /* Software trigger is selected, trigger edge is not applicable */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            LL_ADC_REG_SetTriggerEdge( periphReg, adc_RegTriggerEdgeLut[ triggerEdge ] );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t regValue = LL_ADC_REG_GetTriggerEdge( periphReg );

                if( adc_RegTriggerEdgeLut[ triggerEdge ] == regValue )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Trigger edge has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back the regular group external trigger active edge
 *
 * \note  For software trigger (EXTEN = 0) no edge is configured and \ref ADC_REQUEST_ERROR
 *        is returned.
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param triggerEdge [out]: Pointer to store the current external trigger edge (\ref adc_TriggerEdge_t).
 *                           Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_TriggerEdge( adc_PeriphId_t periphId, adc_TriggerEdge_t * const triggerEdge )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId    ) &&
        ( ADC_NULL_PTR   != triggerEdge )    )
    {
        const uint32_t llEdge = LL_ADC_REG_GetTriggerEdge( adc_PeriphConf[ periphId ].PeriphReg );

        for( adc_TriggerEdge_t edgeIdx = ADC_TRIGGER_EDGE_RISING; ADC_TRIGGER_EDGE_CNT > edgeIdx; edgeIdx ++ )
        {
            if( adc_RegTriggerEdgeLut[ edgeIdx ] == llEdge )
            {
                *triggerEdge = edgeIdx;
                retState     = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Register holds another edge or software trigger */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}



/* -------------------------------------------------------------------------- */
/* -------------------------- Peripheral control ---------------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Calibrates and enables an ADC peripheral (ADEN = 1, waits for ADRDY)
 *
 * Calibration is run on every enable (the calibration factor is lost when the ADC supply is
 * removed, e.g. in Standby mode, RM0490 Rev 6 16.4.3). DMA requests are disabled during the
 * calibration (DMAEN = 0 required) and the DMA configuration of the data transfer handler
 * (DMAEN, DMACFG) is restored before the enable.
 *
 * \note  ADEN set less than 4 ADC clock cycles after end of calibration is ignored by the
 *        calibration logic - ADEN is set again until ADRDY is raised (no fixed delay).
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, no disable or calibration ongoing), its
 *        internal voltage regulator enabled (see Adc_PeriphInit()) and the active ADC kernel
 *        clock frequency within ADC_CLK_FREQ_MIN_HZ - ADC_CLK_FREQ_MAX_HZ. Otherwise
 *        \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_PeriphActive( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        ADC_TypeDef * const      periphReg   = adc_PeriphConf[ periphId ].PeriphReg;
        adc_ClkDiv_t             clkDiv      = ADC_CLK_DIV_CNT;
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );
        const uint32_t           regulatorOn = LL_ADC_IsInternalRegulatorEnabled( periphReg );
        const adc_RequestState_t divState    = Adc_Get_ClockDivider( &clkDiv );
        const adc_RequestState_t clkState    = Adc_Check_ClockFreq( adc_ShadowClkSrc, clkDiv );

        if( ADC_REQUEST_OK != periphState )
        {
            /* ADC is already enabled or disable/calibration procedure is ongoing */
            retState = ADC_REQUEST_ERROR;
        }
        else if( 0u == regulatorOn )
        {
            /* Internal regulator is not enabled, peripheral was not initialized */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ( ADC_REQUEST_OK != divState ) ||
                 ( ADC_REQUEST_OK != clkState )    )
        {
            /* ADC kernel clock frequency is out of the allowed range */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            /* DMA configuration of the data transfer handler, restored after the calibration */
            const uint32_t llDmaMode = LL_ADC_REG_GetDMATransfer( periphReg );

            /* --- Self-calibration with DMA requests disabled (DMAEN = 0) --- */
            retState = Adc_Set_DmaMode( periphId, LL_ADC_REG_DMA_TRANSFER_NONE );

            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Set_Calibration( periphId );
            }
            else
            {
                /* DMA requests could not be disabled, calibration is not started */
            }

            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Set_DmaMode( periphId, llDmaMode );
            }
            else
            {
                /* Previous step failed */
            }

            /* --- Enable ADC and wait for ready flag --- */
            if( ADC_REQUEST_OK == retState )
            {
                LL_ADC_ClearFlag_ADRDY( periphReg );
                LL_ADC_Enable( periphReg );

                for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
                {
                    const uint32_t readyFlag     = LL_ADC_IsActiveFlag_ADRDY( periphReg );
                    const uint32_t periphEnabled = LL_ADC_IsEnabled( periphReg );

                    if( 0u != readyFlag )
                    {
                        retState = ADC_REQUEST_OK;
                        break;
                    }
                    else if( 0u == periphEnabled )
                    {
                        /* ADEN set less than 4 ADC clock cycles after end of calibration is ignored
                         * by the calibration logic - set it again until ADRDY is raised */
                        LL_ADC_Enable( periphReg );
                        retState = ADC_REQUEST_ERROR;
                    }
                    else
                    {
                        /* ADC is not yet ready, keep return state as error */
                        retState = ADC_REQUEST_ERROR;
                    }
                }
            }
            else
            {
                /* Calibration failed, ADC is not enabled */
                retState = ADC_REQUEST_ERROR;
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Disables an ADC peripheral (ADDIS, waits until ADEN = 0)
 *
 * \note  Already disabled peripheral is accepted (waits only for a pending disable procedure).
 *
 * \pre   No regular conversion may be ongoing on the peripheral (ADSTART = 0, see
 *        Adc_Set_RegStop()). Otherwise \ref ADC_REQUEST_ERROR is returned and no register
 *        is modified.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_PeriphInactive( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        const adc_RequestState_t convState = Adc_Check_ConversionStopped( periphId );

        if( ADC_REQUEST_OK == convState )
        {
            ADC_TypeDef * const periphReg     = adc_PeriphConf[ periphId ].PeriphReg;
            const uint32_t      periphEnabled = LL_ADC_IsEnabled( periphReg );

            if( 0u != periphEnabled )
            {
                LL_ADC_Disable( periphReg );
            }
            else
            {
                /* ADC is already disabled, only a pending disable procedure is waited for */
            }

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t enabledReg     = LL_ADC_IsEnabled( periphReg );
                const uint32_t disableOngoing = LL_ADC_IsDisableOngoing( periphReg );

                if( ( 0u == enabledReg     ) &&
                    ( 0u == disableOngoing )    )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* ADC disable has not yet been finished, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Conversion is ongoing, ADC can not be disabled */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts the regular group conversion (ADSTART = 1)
 *
 * For software trigger the conversion starts immediately, for an external trigger the ADC
 * starts to accept trigger events.
 *
 * \note  Regular data transfer (DataConfig) is armed first: if it is not running, the buffer is
 *        filled from DataBuffer[ 0 ]. If it is already running (buffer not yet full, e.g. single
 *        mode with several software starts), it continues at the current position.
 *
 * \note  ADSTART is cleared by HW at the end of the conversion sequence (single mode), so the
 *        write can not be verified by read-back. Conversion progress is signalled by
 *        \ref ADC_FLAG_REG_EOC / \ref ADC_FLAG_REG_EOS (see Adc_Get_Flag()).
 *
 * \pre   ADC peripheral must be enabled and ready (ADEN = 1, ADRDY = 1, no disable ongoing) and
 *        no regular conversion may be ongoing (ADSTART = 0). Otherwise \ref ADC_REQUEST_ERROR
 *        is returned and no register is modified.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_RegStart( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        ADC_TypeDef * const periphReg      = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      periphEnabled  = LL_ADC_IsEnabled( periphReg );
        const uint32_t      periphReady    = LL_ADC_IsActiveFlag_ADRDY( periphReg );
        const uint32_t      disableOngoing = LL_ADC_IsDisableOngoing( periphReg );
        const uint32_t      convOngoing    = LL_ADC_REG_IsConversionOngoing( periphReg );

        if( ( 0u != periphEnabled  ) &&
            ( 0u != periphReady    ) &&
            ( 0u == disableOngoing ) &&
            ( 0u == convOngoing    )    )
        {
            /* Regular data transfer (DMA / ISR / POLL) is armed before the conversion starts */
            retState = Adc_Set_XferStart( periphId );

            if( ADC_REQUEST_OK == retState )
            {
                LL_ADC_REG_StartConversion( periphReg );
            }
            else
            {
                /* Data transfer could not be armed, conversion is not started */
            }
        }
        else
        {
            /* ADC must be enabled and idle before a new conversion can be started */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Stops the regular group conversion (ADSTP, waits until ADSTART = 0) and the regular
 *        data transfer (DMA / ISR / POLL)
 *
 * \note  If no regular conversion is ongoing, the conversion is not touched and only the data
 *        transfer is stopped.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_RegStop( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        ADC_TypeDef * const periphReg   = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      convOngoing = LL_ADC_REG_IsConversionOngoing( periphReg );

        if( 0u != convOngoing )
        {
            LL_ADC_REG_StopConversion( periphReg );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t stopOngoing = LL_ADC_REG_IsStopConversionOngoing( periphReg );
                const uint32_t startReg    = LL_ADC_REG_IsConversionOngoing( periphReg );

                if( ( 0u == stopOngoing ) &&
                    ( 0u == startReg    )    )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Conversion stop has not yet been finished, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* No regular conversion is ongoing, nothing to stop */
            retState = ADC_REQUEST_OK;
        }

        /* Regular data transfer (DMA / ISR / POLL) is stopped after the conversion */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_XferStop( periphId );
        }
        else
        {
            /* Conversion could not be stopped, data transfer is kept running */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts the injected group conversion - not supported (no injected group on STM32C0).
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_InjStart( adc_PeriphId_t periphId )
{
    (void)periphId;

    return ( ADC_REQUEST_ERROR );
}


/**
 * \brief Stops the injected group conversion - not supported (no injected group on STM32C0).
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_InjStop( adc_PeriphId_t periphId )
{
    (void)periphId;

    return ( ADC_REQUEST_ERROR );
}


/* -------------------------------------------------------------------------- */
/* ---------------------------- Conversion data ----------------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Reads the last regular group conversion result
 *
 * \note  Reading of the data register clears \ref ADC_FLAG_REG_EOC. The function does not wait
 *        for the conversion end - use Adc_Get_Flag() to check \ref ADC_FLAG_REG_EOC before.
 *
 * \note  While the regular data transfer is running (DMA / ISR / POLL with DataBuffer), the
 *        result belongs to the transfer - 0 and \ref ADC_REQUEST_ERROR are returned and the
 *        data register is not read.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param data    [out]: Pointer to store the conversion result (RAW value). Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_RegData( adc_PeriphId_t periphId, adc_Data_t * const data )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId ) &&
        ( ADC_NULL_PTR   != data     )    )
    {
        if( ADC_FUNCTION_ACTIVE == adc_XferContext[ periphId ].XferState )
        {
            /* Result is owned by the running data transfer */
            *data    = 0u;
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            *data    = (adc_Data_t)LL_ADC_REG_ReadConversionData32( adc_PeriphConf[ periphId ].PeriphReg );
            retState = ADC_REQUEST_OK;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the last injected group conversion result of a rank - not supported
 *        (no injected group on STM32C0).
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param rankId   [in]: Injected rank, value from \ref adc_InjSequenceId_t
 * \param data    [out]: Pointer to store the conversion result (not written)
 *
 * \return Returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_InjData( adc_PeriphId_t periphId, adc_InjSequenceId_t rankId, adc_Data_t * const data )
{
    (void)periphId;
    (void)rankId;
    (void)data;

    return ( ADC_REQUEST_ERROR );
}


/**
 * \brief Changes the regular group data transfer configuration (mode, buffer, callbacks)
 *
 * The previous data transfer handler is released (DMA request and channel, interrupts), overrun
 * behavior of the new mode is set and the new handler is initialized. The transfer starts with
 * the next Adc_Set_RegStart().
 *
 * \note  DMA / ISR mode require DataBuffer, POLL mode allows DataBuffer == ADC_NULL_PTR (manual polling by
 *        Adc_Get_RegData()). The configuration is copied, dataConfig may be a temporary variable.
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, overrun mode and DMA request bits of ADC_CFGR1
 *        are writable only while the ADC is disabled, see Adc_Set_PeriphInactive()) and the regular
 *        data transfer must not be running (see Adc_Set_RegStop()). Otherwise \ref ADC_REQUEST_ERROR
 *        is returned and nothing is changed.
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param dataConfig [in]: Pointer to data transfer configuration \ref adc_DataConfig_t.
 *                         Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_DataConfig( adc_PeriphId_t periphId, const adc_DataConfig_t * const dataConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId   ) &&
        ( ADC_NULL_PTR   != dataConfig )    )
    {
        adc_XferContext_t * const xferCtx     = &adc_XferContext[ periphId ];
        const adc_RequestState_t  periphState = Adc_Check_PeriphDisabled( periphId );
        const adc_RequestState_t  configState = Adc_Check_DataConfig( periphId, dataConfig );

        if( ADC_REQUEST_OK != periphState )
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_FUNCTION_ACTIVE == xferCtx->XferState )
        {
            /* Data transfer is running (buffer not yet full), Adc_Set_RegStop() is required first */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_REQUEST_OK != configState )
        {
            /* New configuration is invalid */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            /* --- Release resources of the previous transfer mode --- */
            if( ADC_FUNCTION_ACTIVE == xferCtx->InitState )
            {
                retState = adc_XferModeLut[ xferCtx->Config.TransferMode ].Deinit( periphId );

                if( ADC_REQUEST_OK == retState )
                {
                    xferCtx->InitState = ADC_FUNCTION_INACTIVE;
                }
                else
                {
                    /* Previous transfer mode resources could not be released */
                }
            }
            else
            {
                /* No transfer mode is initialized */
                retState = ADC_REQUEST_OK;
            }

            /* --- Initialize the new transfer mode --- */
            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Set_XferInit( periphId, dataConfig );
            }
            else
            {
                /* New transfer mode is not initialized */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the active regular group data transfer configuration
 *
 * \param periphId    [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param dataConfig [out]: Pointer to store the data transfer configuration \ref adc_DataConfig_t.
 *                          Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request was processed
 *         without problems. Otherwise (also if no data transfer is initialized) returns
 *         \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_DataConfig( adc_PeriphId_t periphId, adc_DataConfig_t * const dataConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId   ) &&
        ( ADC_NULL_PTR   != dataConfig )    )
    {
        if( ADC_FUNCTION_ACTIVE == adc_XferContext[ periphId ].InitState )
        {
            *dataConfig = adc_XferContext[ periphId ].Config;
            retState    = ADC_REQUEST_OK;
        }
        else
        {
            /* Data transfer is not initialized */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the state of an ADC event flag
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param flagId     [in]: Event flag identification, value from \ref adc_FlagId_t
 * \param flagState [out]: Pointer to store the flag state (\ref adc_FlagState_t). Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_Flag( adc_PeriphId_t periphId, adc_FlagId_t flagId, adc_FlagState_t * const flagState )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId  ) &&
        ( ADC_FLAG_CNT   >  flagId    ) &&
        ( ADC_NULL_PTR   != flagState )    )
    {
        const uint32_t flagReg = READ_BIT( adc_PeriphConf[ periphId ].PeriphReg->ISR, adc_FlagLut[ flagId ] );

        if( 0u != flagReg )
        {
            *flagState = ADC_FLAG_ACTIVE;
        }
        else
        {
            *flagState = ADC_FLAG_INACTIVE;
        }

        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Clears an ADC event flag
 *
 * \note  Event flags are set by HW at any time (e.g. every conversion end in continuous mode),
 *        so the clear can not be verified by read-back.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param flagId   [in]: Event flag identification, value from \ref adc_FlagId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Clear_Flag( adc_PeriphId_t periphId, adc_FlagId_t flagId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT > periphId ) &&
        ( ADC_FLAG_CNT   > flagId   )    )
    {
        /* ISR bits are cleared by writing 1, other bits are not affected */
        WRITE_REG( adc_PeriphConf[ periphId ].PeriphReg->ISR, adc_FlagLut[ flagId ] );
        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/* -------------------------------------------------------------------------- */
/* -------------------------- Channel configuration -------------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Selects the ADC resolution (common for all channels of the peripheral)
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, ADC_CFGR1 is writable only while the ADC is
 *        disabled). Otherwise \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelRes [in]: Required resolution, value from \ref adc_Resolution_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_Resolution( adc_PeriphId_t periphId, adc_Resolution_t channelRes )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT     > periphId   ) &&
        ( ADC_RESOLUTION_CNT > channelRes )    )
    {
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );

        if( ADC_REQUEST_OK == periphState )
        {
            ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

            LL_ADC_SetResolution( periphReg, adc_ResolutionLut[ channelRes ] );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t regValue = LL_ADC_GetResolution( periphReg );

                if( adc_ResolutionLut[ channelRes ] == regValue )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Resolution has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back the ADC resolution (common for all channels of the peripheral)
 *
 * \param periphId    [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelRes [out]: Pointer to store the current resolution (\ref adc_Resolution_t).
 *                          Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_Resolution( adc_PeriphId_t periphId, adc_Resolution_t * const channelRes )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId   ) &&
        ( ADC_NULL_PTR   != channelRes )    )
    {
        const uint32_t llResolution = LL_ADC_GetResolution( adc_PeriphConf[ periphId ].PeriphReg );

        for( adc_Resolution_t resIdx = ADC_RESOLUTION_12BIT; ADC_RESOLUTION_CNT > resIdx; resIdx ++ )
        {
            if( adc_ResolutionLut[ resIdx ] == llResolution )
            {
                *channelRes = resIdx;
                retState    = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Register holds another resolution */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects a channel's sampling time
 *
 * The channels share two common sampling time registers SMP1 / SMP2, every channel selects one
 * of them (SMPSELx, RM0490 Rev 6 16.4.9):
 * - a register already holding the sampling time is selected without change,
 * - otherwise a register not selected by another channel configured since the last
 *   Adc_PeriphInit() is written with the sampling time,
 * - otherwise (both registers are used by other channels with other sampling times)
 *   \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \note  Sampling time must satisfy the minimum sampling time of the input currently selected
 *        for the channel (see Adc_Set_ChannelInput(), Adc_Check_SamplingTime()) at the active
 *        ADC kernel clock. Otherwise \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \pre   No conversion may be ongoing on the peripheral (ADSTART = 0). Otherwise
 *        \ref ADC_REQUEST_ERROR is returned and no register is modified.
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId    [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param samplingTime [in]: Required sampling time, value from \ref adc_ChannelSampling_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_SamplingTime( adc_PeriphId_t periphId,
                                         adc_ChannelId_t channelId,
                                         adc_ChannelSampling_t samplingTime )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT           > periphId     ) &&
        ( ADC_CHANNEL_CNT          > channelId    ) &&
        ( ADC_CHANNEL_SAMPLING_CNT > samplingTime )    )
    {
        const adc_ChannelInput_t channelInput  = adc_ShadowChannelInput[ periphId ][ channelId ];
        const adc_RequestState_t convState     = Adc_Check_ConversionStopped( periphId );
        const adc_RequestState_t samplingState = Adc_Check_SamplingTime( channelInput, samplingTime );
        uint32_t                 llSlot        = LL_ADC_SAMPLINGTIME_COMMON_1;

        if( ADC_REQUEST_OK != samplingState )
        {
            /* Sampling time is shorter than required by the channel input */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_REQUEST_OK != convState )
        {
            /* Conversion is ongoing, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            /* Common register holding the sampling time (written by the called function if needed) */
            retState = Adc_Get_SamplingSlot( periphId, channelId, samplingTime, &llSlot );
        }

        if( ADC_REQUEST_OK == retState )
        {
            ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;
            const uint32_t      llChannel = __LL_ADC_DECIMAL_NB_TO_CHANNEL( channelId );

            LL_ADC_SetChannelSamplingTime( periphReg, llChannel, llSlot );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t slotReg = LL_ADC_GetChannelSamplingTime( periphReg, llChannel );

                if( llSlot == slotReg )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Sampling time selection has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Sampling time is not applicable - no register is modified */
        }

        if( ADC_REQUEST_OK == retState )
        {
            /* Common register selected by the channel is kept for its sampling time */
            adc_ShadowSamplingChannels[ periphId ] |= ADC_CHANNEL_TO_AWD_MASK( channelId );
        }
        else
        {
            /* Channel keeps its previous sampling time register */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back a channel's sampling time (common register SMP1 / SMP2 selected by the channel)
 *
 * \param periphId      [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId     [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param samplingTime [out]: Pointer to store the current sampling time (\ref adc_ChannelSampling_t).
 *                            Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_SamplingTime( adc_PeriphId_t periphId,
                                         adc_ChannelId_t channelId,
                                         adc_ChannelSampling_t * const samplingTime )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT  >  periphId     ) &&
        ( ADC_CHANNEL_CNT >  channelId    ) &&
        ( ADC_NULL_PTR    != samplingTime )    )
    {
        ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      llChannel = __LL_ADC_DECIMAL_NB_TO_CHANNEL( channelId );
        const uint32_t      llSlot    = LL_ADC_GetChannelSamplingTime( periphReg, llChannel );
        const uint32_t      llTime    = LL_ADC_GetSamplingTimeCommonChannels( periphReg, llSlot );

        for( adc_ChannelSampling_t timeIdx = ADC_CHANNEL_SAMPLING_1_5_CYCLES;
             ADC_CHANNEL_SAMPLING_CNT > timeIdx;
             timeIdx ++ )
        {
            if( adc_SamplingTimeLut[ timeIdx ] == llTime )
            {
                *samplingTime = timeIdx;
                retState      = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Register holds another sampling time */
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects which physical/internal signal a channel samples
 *
 * For ADC_CHANNEL_INPUT_PIN_SINGLE the GPIO pin wired to the channel (adc_GpioPeriphConfig[]) is
 * configured to analog mode with no pull. For the internal signals (TEMP / VREF / VDDA / VSSA),
 * see Adc_Set_InternalInput().
 *
 * \note  Input must be available for the channel (see Adc_Check_ChannelInput()): GPIO pin wired
 *        for PIN_SINGLE, internal signal connected to channelId for the internal inputs.
 *        Otherwise \ref ADC_REQUEST_ERROR is returned.
 *
 * \pre   No conversion may be ongoing on the peripheral (ADSTART = 0, ADC_CCR TSEN / VREFEN are
 *        writable only while ADSTART = 0). Otherwise \ref ADC_REQUEST_ERROR is returned and no
 *        register is modified.
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId    [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param channelInput [in]: Required channel input, value from \ref adc_ChannelInput_t
 *                           (external pin or internal TEMP / VREF / VDDA / VSSA)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_ChannelInput( adc_PeriphId_t periphId,
                                         adc_ChannelId_t channelId,
                                         adc_ChannelInput_t channelInput )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    /* Range check of all parameters and availability of the input for the channel */
    const adc_RequestState_t inputState = Adc_Check_ChannelInput( periphId, channelId, channelInput );

    if( ADC_REQUEST_OK == inputState )
    {
        const adc_RequestState_t convState = Adc_Check_ConversionStopped( periphId );

        if( ADC_REQUEST_OK != convState )
        {
            /* Conversion is ongoing, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_CHANNEL_INPUT_PIN_SINGLE == channelInput )
        {
            /* Input pin (availability checked by Adc_Check_ChannelInput()) */
            retState = Adc_Set_PinAnalog( &adc_GpioPeriphConfig[ periphId ][ channelId ] );
        }
        else
        {
            retState = Adc_Set_InternalInput( channelInput );
        }

        if( ADC_REQUEST_OK == retState )
        {
            adc_ShadowChannelInput[ periphId ][ channelId ] = channelInput;
        }
        else
        {
            /* Input was not applied - shadow keeps the previous input */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the last input type selected via Adc_Set_ChannelInput()
 *
 * \note See the comment on adc_ShadowChannelInput: this is a shadow value.
 *
 * \param periphId      [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId     [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param channelInput [out]: Pointer to store the last selected channel input (\ref adc_ChannelInput_t).
 *                            Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_ChannelInput( adc_PeriphId_t periphId,
                                         adc_ChannelId_t channelId,
                                         adc_ChannelInput_t * const channelInput )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT  >  periphId     ) &&
        ( ADC_CHANNEL_CNT >  channelId    ) &&
        ( ADC_NULL_PTR    != channelInput )    )
    {
        *channelInput = adc_ShadowChannelInput[ periphId ][ channelId ];
        retState      = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/* -------------------------------------------------------------------------- */
/* --------------------- Analog Watch-Dog configuration --------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Initializes an Analog Watch-dog: monitored channels and thresholds
 *
 * Supported modes (\ref adc_AwdConfig_t, RM0490 Rev 6 16.8):
 * - ADC_AWD_1: ADC_AWD_MODE_ALL (all converted channels, AWD1SGL = 0) and ADC_AWD_MODE_SINGLE
 *   (channel AwdChannelId, AWD1CH + AWD1SGL).
 * - ADC_AWD_2 / ADC_AWD_3: ADC_AWD_MODE_ALL (all channels of the regular sequence) and
 *   ADC_AWD_MODE_SINGLE (channels of AwdChannelMask, AWDxCH[22:0]).
 *
 * The monitored channels must be converted by the regular sequence configured by the last
 * Adc_PeriphInit() (RM0490 Rev 6 16.12.13 / 16.12.14: the channels selected through ADC_AWDxCR
 * must be also configured into ADC_CHSELR). An empty channel set (it would disable AWD2 / AWD3)
 * is rejected.
 *
 * \pre   ADC peripheral must be disabled (ADEN = 0, AWD1 bits of ADC_CFGR1 and ADC_AWDxCR are
 *        writable only while the ADC is disabled). Otherwise \ref ADC_REQUEST_ERROR is returned
 *        and no register is modified.
 *
 * \param periphId  [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param awdConfig [in]: Pointer to Analog Watch-dog configuration structure \ref adc_AwdConfig_t.
 *                        Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_AwdInit( adc_PeriphId_t periphId, adc_AwdConfig_t * const awdConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId  ) &&
        ( ADC_NULL_PTR   != awdConfig )    )
    {
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphId );
        uint32_t                 awdChannels = LL_ADC_AWD_DISABLE;

        if( ADC_REQUEST_OK == periphState )
        {
            /* Watch-dog, mode and monitored channels are validated before any register is modified */
            retState = Adc_Get_AwdChannels( periphId, awdConfig, &awdChannels );
        }
        else
        {
            /* ADC peripheral is enabled, configuration change is not allowed */
            retState = ADC_REQUEST_ERROR;
        }

        /* Register write and read-back verification is done by called functions */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_AwdChannels( periphId, awdConfig->AwdId, awdChannels );
        }
        else
        {
            /* ADC is enabled or the configuration is invalid - no register is modified */
        }

        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_AwdThresholds( periphId,
                                              awdConfig->AwdId,
                                              awdConfig->AwdLowThreshold,
                                              awdConfig->AwdHighThreshold );
        }
        else
        {
            /* Monitored channels are not configured */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Sets an Analog Watch-dog's low/high comparison thresholds
 *
 * Thresholds are raw ADC values of the configured resolution. All watch-dogs compare the
 * 12 bit result (RM0490 Rev 6 16.8.4) - thresholds are left aligned to 12 bits (lower bits
 * of the threshold registers are kept cleared for 10 / 8 / 6 bit resolution).
 *
 * \note  Thresholds are writable at any time (also during conversions).
 *
 * \pre   Resolution of the peripheral shall be configured, conversion is done with
 *        the resolution at the time of the call.
 *
 * \param periphId      [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param awdId         [in]: Analog Watch-dog identification, value from \ref adc_AwdId_t
 * \param lowThreshold  [in]: Lower comparison threshold as raw ADC value (\ref adc_AwdThreshold_t)
 * \param highThreshold [in]: Upper comparison threshold as raw ADC value (\ref adc_AwdThreshold_t)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise (also threshold above the
 *         maximal value of the resolution) returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_AwdThresholds( adc_PeriphId_t periphId,
                                          adc_AwdId_t awdId,
                                          adc_AwdThreshold_t lowThreshold,
                                          adc_AwdThreshold_t highThreshold )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT > periphId ) &&
        ( ADC_AWD_CNT    > awdId    )    )
    {
        ADC_TypeDef * const periphReg  = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      llAwd      = adc_AwdIdLut[ awdId ];
        const uint32_t      resShift   = ADC_AWD_RES_SHIFT( LL_ADC_GetResolution( periphReg ) );
        const uint32_t      rawMax     = ADC_AWD_THRESHOLD_MAX >> resShift;
        const uint32_t      highRegVal = (uint32_t)highThreshold << resShift;
        const uint32_t      lowRegVal  = (uint32_t)lowThreshold << resShift;

        if( ( rawMax >= (uint32_t)highThreshold ) &&
            ( rawMax >= (uint32_t)lowThreshold  )    )
        {
            LL_ADC_ConfigAnalogWDThresholds( periphReg, llAwd, highRegVal, lowRegVal );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t highThresholdReg = LL_ADC_GetAnalogWDThresholds( periphReg,
                                                                                llAwd,
                                                                                LL_ADC_AWD_THRESHOLD_HIGH );
                const uint32_t lowThresholdReg  = LL_ADC_GetAnalogWDThresholds( periphReg,
                                                                                llAwd,
                                                                                LL_ADC_AWD_THRESHOLD_LOW );

                if( ( highRegVal == highThresholdReg ) &&
                    ( lowRegVal  == lowThresholdReg  )    )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Thresholds have not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }
        }
        else
        {
            /* Threshold out of range of the resolution */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back an Analog Watch-dog's low/high comparison thresholds
 *
 * Thresholds are returned as raw ADC values of the current resolution (see
 * \ref Adc_Set_AwdThresholds).
 *
 * \param periphId       [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param awdId          [in]: Analog Watch-dog identification, value from \ref adc_AwdId_t
 * \param lowThreshold  [out]: Pointer to store the lower comparison threshold. Must not be ADC_NULL_PTR.
 * \param highThreshold [out]: Pointer to store the upper comparison threshold. Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_AwdThresholds( adc_PeriphId_t periphId,
                                          adc_AwdId_t awdId,
                                          adc_AwdThreshold_t * const lowThreshold,
                                          adc_AwdThreshold_t * const highThreshold )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId      ) &&
        ( ADC_AWD_CNT    >  awdId         ) &&
        ( ADC_NULL_PTR   != lowThreshold  ) &&
        ( ADC_NULL_PTR   != highThreshold )    )
    {
        ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      llAwd     = adc_AwdIdLut[ awdId ];
        const uint32_t      resShift  = ADC_AWD_RES_SHIFT( LL_ADC_GetResolution( periphReg ) );
        const uint32_t      highReg   = LL_ADC_GetAnalogWDThresholds( periphReg, llAwd, LL_ADC_AWD_THRESHOLD_HIGH );
        const uint32_t      lowReg    = LL_ADC_GetAnalogWDThresholds( periphReg, llAwd, LL_ADC_AWD_THRESHOLD_LOW );

        *highThreshold = (adc_AwdThreshold_t)( highReg >> resShift );
        *lowThreshold  = (adc_AwdThreshold_t)( lowReg >> resShift );
        retState       = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures an Analog Watch-dog's event filtering - STM32C0 has no analog watch-dog
 *        filter: only ADC_AWD_FILTER_NONE exists and is accepted without register access
 *
 * \param periphId  [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param awdId     [in]: Analog Watch-dog identification, value from \ref adc_AwdId_t
 * \param awdFilter [in]: Required event filtering, value from \ref adc_AwdFilter_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK for valid parameters.
 *         Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_AwdFilter( adc_PeriphId_t periphId,
                                      adc_AwdId_t awdId,
                                      adc_AwdFilter_t awdFilter )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT     > periphId  ) &&
        ( ADC_AWD_CNT        > awdId     ) &&
        ( ADC_AWD_FILTER_CNT > awdFilter )    )
    {
        /* No filtering HW - "no filtering" is the only (and current) state */
        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads back an Analog Watch-dog's event filtering configuration - always
 *        ADC_AWD_FILTER_NONE (no analog watch-dog filter on STM32C0)
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param awdId      [in]: Analog Watch-dog identification, value from \ref adc_AwdId_t
 * \param awdFilter [out]: Pointer to store the current event filtering (\ref adc_AwdFilter_t).
 *                         Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_AwdFilter( adc_PeriphId_t periphId, adc_AwdId_t awdId, adc_AwdFilter_t * const awdFilter )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId  ) &&
        ( ADC_AWD_CNT    >  awdId     ) &&
        ( ADC_NULL_PTR   != awdFilter )    )
    {
        *awdFilter = ADC_AWD_FILTER_NONE;
        retState   = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Validates the watch-dog, the mode and the monitored channels of an analog watch-dog
 *        configuration and returns the monitored channels in the register encoding
 *
 * - ADC_AWD_1: LL encoding of LL_ADC_SetAnalogWDMonitChannels() (LL_ADC_AWD_ALL_CHANNELS_REG or
 *   LL_ADC_AWD_CHANNEL_x_REG).
 * - ADC_AWD_2 / ADC_AWD_3: channel set AWDxCH[22:0].
 *
 * See \ref Adc_AwdInit() for the supported modes and the channel rules.
 *
 * \param periphId     [in]: ADC peripheral identification (validated by the caller)
 * \param awdConfig    [in]: Analog watch-dog configuration (not ADC_NULL_PTR, validated here)
 * \param awdChannels [out]: Monitored channels, written only for a valid configuration
 *
 * \return Returns \ref ADC_REQUEST_OK for a valid configuration. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Get_AwdChannels( adc_PeriphId_t periphId,
                                               const adc_AwdConfig_t * const awdConfig,
                                               uint32_t * const awdChannels )
{
    adc_RequestState_t         retState    = ADC_REQUEST_ERROR;
    const adc_AwdChannelMask_t regChannels = adc_ShadowRegChannels[ periphId ];
    const adc_AwdChannelMask_t awdMask     = awdConfig->AwdChannelMask;
    const adc_ChannelId_t      channelId   = awdConfig->AwdChannelId;

    if( ( ADC_AWD_CNT      <= awdConfig->AwdId   ) ||
        ( ADC_AWD_MODE_CNT <= awdConfig->AwdMode )    )
    {
        /* Invalid analog watch-dog or mode */
        retState = ADC_REQUEST_ERROR;
    }
    else if( ( ADC_AWD_1        == awdConfig->AwdId   ) &&
             ( ADC_AWD_MODE_ALL == awdConfig->AwdMode )    )
    {
        /* AWD1 monitors all converted channels (AWD1SGL = 0) */
        *awdChannels = LL_ADC_AWD_ALL_CHANNELS_REG;
        retState     = ADC_REQUEST_OK;
    }
    else if( ADC_AWD_1 == awdConfig->AwdId )
    {
        if( ( ADC_CHANNEL_CNT           >  channelId                                              ) &&
            ( ADC_AWD_CHANNEL_MASK_NONE != ( ADC_CHANNEL_TO_AWD_MASK( channelId ) & regChannels ) )    )
        {
            /* AWD1 monitors one channel of the sequence (AWD1SGL = 1, AWD1CH) */
            *awdChannels = adc_Awd1ChannelLut[ channelId ];
            retState     = ADC_REQUEST_OK;
        }
        else
        {
            /* Invalid channel or channel not converted by the sequence */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else if( ADC_AWD_MODE_ALL == awdConfig->AwdMode )
    {
        if( ADC_AWD_CHANNEL_MASK_NONE != regChannels )
        {
            /* AWD2 / AWD3 monitor all channels of the sequence */
            *awdChannels = (uint32_t)regChannels;
            retState     = ADC_REQUEST_OK;
        }
        else
        {
            /* No channel is converted - empty channel set would disable the watch-dog */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else if( ADC_AWD_CHANNEL_MASK_NONE == awdMask )
    {
        /* Empty channel set would disable the watch-dog (AWDxCH[22:0] = 0) */
        retState = ADC_REQUEST_ERROR;
    }
    else if( ADC_AWD_CHANNEL_MASK_NONE != ( awdMask & ( ~regChannels ) ) )
    {
        /* A channel of the set is not converted by the sequence (also a bit above channel 22) */
        retState = ADC_REQUEST_ERROR;
    }
    else
    {
        /* AWD2 / AWD3: the channel set is the register value of AWDxCH[22:0] */
        *awdChannels = (uint32_t)awdMask;
        retState     = ADC_REQUEST_OK;
    }

    return ( retState );
}


/**
 * \brief Writes the monitored channels of an analog watch-dog and verifies them by read-back
 *
 * - ADC_AWD_1: AWD1CH / AWD1SGL / AWD1EN of ADC_CFGR1 through LL_ADC_SetAnalogWDMonitChannels().
 * - ADC_AWD_2 / ADC_AWD_3: AWDxCH[22:0] of ADC_AWDxCR, written and read back directly -
 *   LL_ADC_SetAnalogWDMonitChannels() limits the field to the 19 bit CMSIS mask (channels
 *   19 - 22 dropped) and LL_ADC_GetAnalogWDMonitChannels() adds AWD1 style flags to a channel
 *   set (AWD1SGL is bit 22, the bit of channel 22).
 *
 * \param periphId    [in]: ADC peripheral identification (validated by the caller)
 * \param awdId       [in]: Analog watch-dog identification (validated by the caller)
 * \param awdChannels [in]: Monitored channels from Adc_Get_AwdChannels()
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_AwdChannels( adc_PeriphId_t periphId,
                                               adc_AwdId_t awdId,
                                               uint32_t awdChannels )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    if( ADC_AWD_1 == awdId )
    {
        LL_ADC_SetAnalogWDMonitChannels( periphReg, LL_ADC_AWD1, awdChannels );

        for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
        {
            const uint32_t regValue = LL_ADC_GetAnalogWDMonitChannels( periphReg, LL_ADC_AWD1 );

            if( awdChannels == regValue )
            {
                retState = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Monitored channels have not yet been applied, keep return state as error */
                retState = ADC_REQUEST_ERROR;
            }
        }
    }
    else
    {
        volatile uint32_t * awdCrReg = &periphReg->AWD3CR;

        if( ADC_AWD_2 == awdId )
        {
            awdCrReg = &periphReg->AWD2CR;
        }
        else
        {
            /* Analog watch-dog 3 */
        }

        MODIFY_REG( *awdCrReg, ADC_AWD_CHANNEL_MASK_ALL, awdChannels );

        for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
        {
            const uint32_t regValue = READ_BIT( *awdCrReg, ADC_AWD_CHANNEL_MASK_ALL );

            if( awdChannels == regValue )
            {
                retState = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Monitored channels have not yet been applied, keep return state as error */
                retState = ADC_REQUEST_ERROR;
            }
        }
    }

    return ( retState );
}


/**
 * \brief Checks that no regular conversion is ongoing (ADSTART = 0)
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Returns \ref ADC_REQUEST_OK if no conversion is ongoing. Otherwise (or for an
 *         invalid periphId) returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_ConversionStopped( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        const uint32_t convOngoing = LL_ADC_REG_IsConversionOngoing( adc_PeriphConf[ periphId ].PeriphReg );

        if( 0u == convOngoing )
        {
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* Regular conversion is ongoing */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that the ADC peripheral is disabled (ADEN = 0) and that neither disable
 *        nor calibration procedure is ongoing (ADDIS = 0, ADCAL = 0)
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the peripheral is disabled. Otherwise (or for an
 *         invalid periphId) returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_PeriphDisabled( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        ADC_TypeDef * const periphReg      = adc_PeriphConf[ periphId ].PeriphReg;
        const uint32_t      periphEnabled  = LL_ADC_IsEnabled( periphReg );
        const uint32_t      disableOngoing = LL_ADC_IsDisableOngoing( periphReg );
        const uint32_t      calOngoing     = LL_ADC_IsCalibrationOnGoing( periphReg );

        if( ( 0u == periphEnabled  ) &&
            ( 0u == disableOngoing ) &&
            ( 0u == calOngoing     )    )
        {
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* ADC is enabled or disable/calibration procedure is still ongoing */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that all ADC peripherals are disabled - required for the clock settings
 *        (CKMODE of ADC_CFGR2, PRESC of ADC_CCR, RCC kernel clock)
 *
 * \return Returns \ref ADC_REQUEST_OK if all ADC peripherals are disabled. Otherwise
 *         returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_AllPeriphsDisabled( void )
{
    adc_RequestState_t retState = ADC_REQUEST_OK;

    for( adc_PeriphId_t periphIdx = ADC_PERIPH_1; ADC_PERIPH_CNT > periphIdx; periphIdx ++ )
    {
        const adc_RequestState_t periphState = Adc_Check_PeriphDisabled( periphIdx );

        if( ADC_REQUEST_OK != periphState )
        {
            retState = ADC_REQUEST_ERROR;
        }
        else
        {
            /* Peripheral is disabled */
        }
    }

    return ( retState );
}


/**
 * \brief Checks that the channel input is available for the channel
 *
 * - ADC_CHANNEL_INPUT_PIN_SINGLE: GPIO pin is wired to the channel
 * - internal inputs:              internal signal is connected to channelId
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId    [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param channelInput [in]: Channel input, value from \ref adc_ChannelInput_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the input is available for the channel. Otherwise (or for
 *         a parameter out of range) returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_ChannelInput( adc_PeriphId_t periphId,
                                                  adc_ChannelId_t channelId,
                                                  adc_ChannelInput_t channelInput )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT        > periphId     ) &&
        ( ADC_CHANNEL_CNT       > channelId    ) &&
        ( ADC_CHANNEL_INPUT_CNT > channelInput )    )
    {
        const gpio_PortId_t   pinPort         = adc_GpioPeriphConfig[ periphId ][ channelId ].PortId;
        const adc_ChannelId_t internalChannel = adc_InputConfig[ periphId ].ChannelId[ channelInput ];

        if( ADC_CHANNEL_INPUT_PIN_SINGLE == channelInput )
        {
            if( GPIO_PORT_CNT != pinPort )
            {
                retState = ADC_REQUEST_OK;
            }
            else
            {
                /* Channel has no external pin on this device */
                retState = ADC_REQUEST_ERROR;
            }
        }
        else if( channelId == internalChannel )
        {
            /* Internal signal is connected to the requested channel */
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* Internal signal is connected to another channel */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Validates one used sequencer slot of adc_PeriphConfig_t (RegChannels[])
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelSlot  [in]: Pointer to validated slot
 * \param channelTable [in/out]: Per-channel pointer to the first slot using the channel, collected
 *                               so far (ADC_NULL_PTR == channel not used yet)
 *
 * \return Returns \ref ADC_REQUEST_OK if the slot channel, input and sampling time are valid (sampling
 *         time satisfies the minimum of the input at the active ADC kernel clock) and the
 *         channel has no conflicting input or sampling time in previously checked slots.
 *         Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_ChannelSlot( adc_PeriphId_t periphId,
                                                 const adc_ChannelConfig_t * const channelSlot,
                                                 const adc_ChannelConfig_t ** const channelTable )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_CHANNEL_CNT          > channelSlot->ChannelId       ) &&
        ( ADC_CHANNEL_SAMPLING_CNT > channelSlot->ChannelSampling )    )
    {
        const adc_RequestState_t          inputState    = Adc_Check_ChannelInput( periphId,
                                                                                  channelSlot->ChannelId,
                                                                                  channelSlot->ChannelInput );
        const adc_RequestState_t          samplingState = Adc_Check_SamplingTime( channelSlot->ChannelInput,
                                                                                  channelSlot->ChannelSampling );
        const adc_ChannelConfig_t * const usedSlot      = channelTable[ channelSlot->ChannelId ];

        if( ADC_REQUEST_OK != inputState )
        {
            /* Channel input is not available for the channel */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_REQUEST_OK != samplingState )
        {
            /* Sampling time is shorter than required by the channel input */
            retState = ADC_REQUEST_ERROR;
        }
        else if( ADC_NULL_PTR == usedSlot )
        {
            /* First use of the channel */
            channelTable[ channelSlot->ChannelId ] = channelSlot;
            retState                               = ADC_REQUEST_OK;
        }
        else if( ( channelSlot->ChannelInput    == usedSlot->ChannelInput    ) &&
                 ( channelSlot->ChannelSampling == usedSlot->ChannelSampling )    )
        {
            /* Channel already used with the same input and sampling time */
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* Channel already used with a different input or sampling time - both are per channel */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that the channels of the sequence use at most 2 different sampling times
 *        (common sampling time registers SMP1 / SMP2, RM0490 Rev 6 16.4.9)
 *
 * \param adcConfig [in]: Peripheral configuration with a validated sequence length
 *
 * \return Returns \ref ADC_REQUEST_OK if the sampling times fit into the common registers.
 *         Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_SamplingSlots( const adc_PeriphConfig_t * const adcConfig )
{
    adc_RequestState_t    retState = ADC_REQUEST_OK;
    adc_ChannelSampling_t slotTime[ ADC_SAMPLING_SLOT_CNT ];
    uint32_t              slotCnt  = 0u;

    for( adc_RegSequenceId_t slotIdx = ADC_REG_SEQUENCE_1; adcConfig->RegChannelsCnt > slotIdx; slotIdx ++ )
    {
        const adc_ChannelSampling_t samplingTime = adcConfig->RegChannels[ slotIdx ].ChannelSampling;
        adc_FlagState_t             timeKnown    = ADC_FLAG_INACTIVE;

        for( uint32_t timeIdx = 0u; slotCnt > timeIdx; timeIdx ++ )
        {
            if( samplingTime == slotTime[ timeIdx ] )
            {
                timeKnown = ADC_FLAG_ACTIVE;
            }
            else
            {
                /* Another sampling time */
            }
        }

        if( ADC_FLAG_ACTIVE == timeKnown )
        {
            /* Sampling time shares a common register with a previous slot */
        }
        else if( ADC_SAMPLING_SLOT_CNT > slotCnt )
        {
            /* New sampling time takes a free common register */
            slotTime[ slotCnt ] = samplingTime;
            slotCnt ++;
        }
        else
        {
            /* Third different sampling time - no common register left */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Validates complete peripheral configuration before any register is modified
 *
 * See \ref Adc_PeriphInit() for the configuration rules (the channel order of the sequence is
 * validated by Adc_Get_SeqConfig()).
 *
 * \param adcConfig [in]: Pointer to peripheral configuration structure \ref adc_PeriphConfig_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the configuration is valid. Otherwise (or for ADC_NULL_PTR pointer)
 *         returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_PeriphConfig( const adc_PeriphConfig_t * const adcConfig )
{
    adc_RequestState_t          retState = ADC_REQUEST_ERROR;
    const adc_ChannelConfig_t * channelTable[ ADC_CHANNEL_CNT ];

    if( ADC_NULL_PTR != adcConfig )
    {
        const adc_RegSequenceLen_t regLen = adcConfig->RegChannelsCnt;

        if( ( ADC_PERIPH_CNT           >  adcConfig->PeriphId       ) &&
            ( ADC_RESOLUTION_CNT       >  adcConfig->Resolution     ) &&
            ( ADC_REG_TRIGGER_MODE_CNT >  adcConfig->RegTriggerMode ) &&
            ( ADC_TRIGGER_EDGE_CNT     >  adcConfig->RegTriggerEdge ) &&
            ( ADC_REG_TRIGGER_CNT      >  adcConfig->RegTriggerId   ) &&
            ( ADC_REG_SEQUENCE_CNT     >= regLen                    ) &&
            ( 0u                       <  regLen                    )    )
        {
            retState = ADC_REQUEST_OK;
        }
        else
        {
            retState = ADC_REQUEST_ERROR;
        }

        for( adc_ChannelId_t channelIdx = ADC_CHANNEL_0; ADC_CHANNEL_CNT > channelIdx; channelIdx ++ )
        {
            channelTable[ channelIdx ] = ADC_NULL_PTR;
        }

        /* Slots - slot index is the rank */
        for( adc_RegSequenceId_t slotIdx = ADC_REG_SEQUENCE_1; regLen > slotIdx; slotIdx ++ )
        {
            if( ADC_REQUEST_OK == retState )
            {
                retState = Adc_Check_ChannelSlot( adcConfig->PeriphId,
                                                  &adcConfig->RegChannels[ slotIdx ],
                                                  channelTable );
            }
            else
            {
                /* Configuration is already invalid */
            }
        }

        /* Common sampling time registers */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Check_SamplingSlots( adcConfig );
        }
        else
        {
            /* Configuration is already invalid */
        }

        /* Data transfer configuration */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Check_DataConfig( adcConfig->PeriphId, &adcConfig->DataConfig );
        }
        else
        {
            /* Configuration is already invalid */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Derives the regular sequencer settings from the configured sequence (RM0490 Rev 6 16.4.8)
 *
 * - Up to 8 ranks with channels 0 - 14: fully configurable sequencer (CHSELRMOD = 1), ranks in any
 *   order (repeated channels allowed), SQx = 0xF ends a shorter sequence.
 * - Otherwise not fully configurable sequencer (CHSELRMOD = 0): every channel is converted once in
 *   channel number order - the ranks must be strictly ascending (SCANDIR = 0) or strictly
 *   descending (SCANDIR = 1).
 * - Other sequences can not be converted by the HW and are rejected.
 *
 * \param adcConfig  [in]: Peripheral configuration validated by Adc_Check_PeriphConfig()
 * \param seqConfig [out]: Sequencer settings, written only for a supported sequence
 *
 * \return Returns \ref ADC_REQUEST_OK for a supported sequence. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Get_SeqConfig( const adc_PeriphConfig_t * const adcConfig,
                                             adc_SeqConfig_t * const seqConfig )
{
    adc_RequestState_t         retState     = ADC_REQUEST_ERROR;
    const adc_RegSequenceLen_t regLen       = adcConfig->RegChannelsCnt;
    adc_FlagState_t            lowChannels  = ADC_FLAG_ACTIVE;
    adc_FlagState_t            ascending    = ADC_FLAG_ACTIVE;
    adc_FlagState_t            descending   = ADC_FLAG_ACTIVE;
    adc_ChannelId_t            prevChannel  = ADC_CHANNEL_CNT;
    uint32_t                   chselrRanks  = ADC_CHSELR_SQ_ALL;
    uint32_t                   chselrBitmap = 0u;

    for( adc_RegSequenceId_t slotIdx = ADC_REG_SEQUENCE_1; regLen > slotIdx; slotIdx ++ )
    {
        const adc_ChannelId_t channelId = adcConfig->RegChannels[ slotIdx ].ChannelId;

        if( ADC_SEQ_CONFIGURABLE_CHANNEL_MAX < channelId )
        {
            /* Channel can not be selected by a rank of the fully configurable sequencer */
            lowChannels = ADC_FLAG_INACTIVE;
        }
        else
        {
            /* Channel 0 - 14 */
        }

        if( ADC_CHANNEL_CNT == prevChannel )
        {
            /* First rank */
        }
        else if( prevChannel < channelId )
        {
            descending = ADC_FLAG_INACTIVE;
        }
        else if( prevChannel > channelId )
        {
            ascending = ADC_FLAG_INACTIVE;
        }
        else
        {
            /* Channel repeated in consecutive ranks */
            ascending  = ADC_FLAG_INACTIVE;
            descending = ADC_FLAG_INACTIVE;
        }

        if( ADC_SEQ_CONFIGURABLE_RANK_CNT > (uint32_t)slotIdx )
        {
            /* Rank SQx of the fully configurable sequencer */
            const uint32_t rankShift = (uint32_t)slotIdx * ADC_SEQ_RANK_WIDTH;

            chselrRanks &= ~( ADC_SEQ_RANK_MASK << rankShift );
            chselrRanks |= ( (uint32_t)channelId & ADC_SEQ_RANK_MASK ) << rankShift;
        }
        else
        {
            /* Rank above SQ8 - only the not fully configurable sequencer applies */
        }

        chselrBitmap |= (uint32_t)ADC_CHANNEL_TO_AWD_MASK( channelId );
        prevChannel   = channelId;
    }

    if( ( ADC_SEQ_CONFIGURABLE_RANK_CNT >= (uint32_t)regLen ) &&
        ( ADC_FLAG_ACTIVE               == lowChannels      )    )
    {
        seqConfig->SeqMode = LL_ADC_REG_SEQ_CONFIGURABLE;
        seqConfig->ScanDir = LL_ADC_REG_SEQ_SCAN_DIR_FORWARD;
        seqConfig->Chselr  = chselrRanks;
        retState           = ADC_REQUEST_OK;
    }
    else if( ADC_FLAG_ACTIVE == ascending )
    {
        seqConfig->SeqMode = LL_ADC_REG_SEQ_FIXED;
        seqConfig->ScanDir = LL_ADC_REG_SEQ_SCAN_DIR_FORWARD;
        seqConfig->Chselr  = chselrBitmap;
        retState           = ADC_REQUEST_OK;
    }
    else if( ADC_FLAG_ACTIVE == descending )
    {
        seqConfig->SeqMode = LL_ADC_REG_SEQ_FIXED;
        seqConfig->ScanDir = LL_ADC_REG_SEQ_SCAN_DIR_BACKWARD;
        seqConfig->Chselr  = chselrBitmap;
        retState           = ADC_REQUEST_OK;
    }
    else
    {
        /* More than 8 ranks or channels above 14 in an order the HW can not convert */
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the sequencer mode (CHSELRMOD) and the scan direction (SCANDIR)
 *
 * \pre   ADC peripheral is disabled (called from Adc_PeriphInit() only).
 *
 * \param periphId  [in]: ADC peripheral identification (validated by the caller)
 * \param seqConfig [in]: Sequencer settings from Adc_Get_SeqConfig()
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_SeqMode( adc_PeriphId_t periphId,
                                           const adc_SeqConfig_t * const seqConfig )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_REG_SetSequencerConfigurable( periphReg, seqConfig->SeqMode );
    LL_ADC_REG_SetSequencerScanDirection( periphReg, seqConfig->ScanDir );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t seqModeReg = LL_ADC_REG_GetSequencerConfigurable( periphReg );
        const uint32_t scanDirReg = LL_ADC_REG_GetSequencerScanDirection( periphReg );

        if( ( seqConfig->SeqMode == seqModeReg ) &&
            ( seqConfig->ScanDir == scanDirReg )    )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Sequencer mode has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Writes the channel selection ADC_CHSELR and waits for the channel configuration ready
 *        flag (CCRDY)
 *
 * The channel configuration (ADC_CHSELR, CHSELRMOD, SCANDIR) is applied by the HW when CCRDY
 * rises; a conversion start (ADSTART) before CCRDY is ignored (RM0490 Rev 6 16.4.8, 16.12.1).
 * CCRDY is cleared before the write.
 *
 * \pre   ADC peripheral is enabled and no conversion is ongoing (called from Adc_PeriphInit() only).
 *
 * \param periphId [in]: ADC peripheral identification (validated by the caller)
 * \param chselr   [in]: ADC_CHSELR value from Adc_Get_SeqConfig()
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if the channel selection was
 *         applied (CCRDY = 1, read-back) within the timeout. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_RegSequencer( adc_PeriphId_t periphId, uint32_t chselr )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_ClearFlag_CCRDY( periphReg );
    WRITE_REG( periphReg->CHSELR, chselr );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t configReady = LL_ADC_IsActiveFlag_CCRDY( periphReg );
        const uint32_t chselrReg   = READ_REG( periphReg->CHSELR );

        if( ( 0u     != configReady ) &&
            ( chselr == chselrReg   )    )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Channel configuration has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Enables the internal voltage regulator (ADVREGEN) and waits for its start-up time
 *
 * \note  HW provides no regulator ready flag - stabilization time tADCVREG_STUP
 *        (LL_ADC_DELAY_INTERNAL_REGUL_STAB_US) is waited (RM0490 Rev 6 16.4.2).
 *
 * \pre   ADC peripheral is disabled (called from Adc_PeriphInit() only).
 *
 * \param periphId [in]: ADC peripheral identification (validated by the caller)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_Regulator( adc_PeriphId_t periphId )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_EnableInternalRegulator( periphReg );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t regulatorOn = LL_ADC_IsInternalRegulatorEnabled( periphReg );

        if( 0u != regulatorOn )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Internal regulator enable has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    if( ADC_REQUEST_OK == retState )
    {
        retState = Adc_Set_Delay( LL_ADC_DELAY_INTERNAL_REGUL_STAB_US );
    }
    else
    {
        /* Regulator is not enabled, no stabilization time */
    }

    return ( retState );
}


/**
 * \brief Runs the ADC self-calibration (ADCAL, waits until ADCAL = 0)
 *
 * \pre   ADC peripheral is disabled with internal regulator started and DMA requests disabled
 *        (DMAEN = 0, RM0490 Rev 6 16.4.3; called from Adc_Set_PeriphActive() only).
 *
 * \param periphId [in]: ADC peripheral identification (validated by the caller)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if calibration was finished
 *         within the timeout. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_Calibration( adc_PeriphId_t periphId )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_StartCalibration( periphReg );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t calOngoing = LL_ADC_IsCalibrationOnGoing( periphReg );

        if( 0u == calOngoing )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Calibration has not yet been finished, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Writes the DMA request configuration of the regular group (DMAEN, DMACFG)
 *
 * \pre   ADC peripheral is disabled (called from Adc_Set_PeriphActive() only).
 *
 * \param periphId  [in]: ADC peripheral identification (validated by the caller)
 * \param llDmaMode [in]: LL_ADC_REG_DMA_TRANSFER_NONE / _LIMITED / _UNLIMITED
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_DmaMode( adc_PeriphId_t periphId, uint32_t llDmaMode )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_REG_SetDMATransfer( periphReg, llDmaMode );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t dmaModeReg = LL_ADC_REG_GetDMATransfer( periphReg );

        if( llDmaMode == dmaModeReg )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* DMA request configuration has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Configures a GPIO pin as analog input without pull (GPIO port clock is enabled by Gpio_Init())
 *
 * \param pinConfig [in]: Pointer to pin identification from adc_GpioPeriphConfig[] (pin wired,
 *                        checked by the caller)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_PinAnalog( const adc_GpioConfig_t * const pinConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;
    gpio_Config_t      gpioConfig;

    gpioConfig.PortId         = pinConfig->PortId;
    gpioConfig.PinId          = pinConfig->PinId;
    gpioConfig.PinMode        = GPIO_PIN_MODE_ANALOG;
    gpioConfig.PinPull        = GPIO_PIN_PULL_NONE;
    gpioConfig.PinSpeed       = GPIO_PIN_SPEED_LOW;
    gpioConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    gpioConfig.PinAltFunction = GPIO_ALT_FUNC_0;
    gpioConfig.PinActiveLevel = GPIO_PIN_LEVEL_HIGH;

    /* Port clock activation, pin configuration and read-back verification is done by Gpio_Init() */
    const gpio_RequestState_t gpioState = Gpio_Init( &gpioConfig );

    if( GPIO_REQUEST_OK == gpioState )
    {
        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures one of the internal (non-pin) channel inputs: TEMP, VREF, VDDA or VSSA
 *
 * - VREFINT / temperature sensor require the path enable bit VREFEN / TSEN of ADC_CCR; after
 *   the enable the stabilization time is waited (LL_ADC_DELAY_VREFINT_STAB_US /
 *   LL_ADC_DELAY_TEMPSENSOR_STAB_US).
 * - VDDA / VSSA have no enable bit (channel selection only).
 * - The path enable bits are in the common block ADC1_COMMON (single ADC).
 *
 * \pre   Parameters validated by Adc_Check_ChannelInput(), no conversion ongoing (called from
 *        Adc_Set_ChannelInput() only).
 *
 * \param channelInput [in]: Required internal input, value from \ref adc_ChannelInput_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_InternalInput( adc_ChannelInput_t channelInput )
{
    adc_RequestState_t         retState  = ADC_REQUEST_ERROR;
    ADC_Common_TypeDef * const commonReg = ADC1_COMMON;
    uint32_t                   llPath    = LL_ADC_PATH_INTERNAL_NONE;
    adc_TimeUs_t               stabUs    = 0u;

    if( ADC_CHANNEL_INPUT_VREF == channelInput )
    {
        llPath = LL_ADC_PATH_INTERNAL_VREFINT;
        stabUs = LL_ADC_DELAY_VREFINT_STAB_US;
    }
    else if( ADC_CHANNEL_INPUT_TEMP == channelInput )
    {
        llPath = LL_ADC_PATH_INTERNAL_TEMPSENSOR;
        stabUs = LL_ADC_DELAY_TEMPSENSOR_STAB_US;
    }
    else
    {
        /* VDDA / VSSA are connected without path enable */
        llPath = LL_ADC_PATH_INTERNAL_NONE;
        stabUs = 0u;
    }

    if( LL_ADC_PATH_INTERNAL_NONE != llPath )
    {
        /* Activate internal component path (other enabled paths are kept) */
        LL_ADC_SetCommonPathInternalChAdd( commonReg, llPath );

        for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
        {
            const uint32_t pathReg = LL_ADC_GetCommonPathInternalCh( commonReg );

            if( llPath == ( pathReg & llPath ) )
            {
                retState = ADC_REQUEST_OK;
                break;
            }
            else
            {
                /* Internal path has not yet been applied, keep return state as error */
                retState = ADC_REQUEST_ERROR;
            }
        }

        /* --- Stabilization time of the enabled measurement path --- */
        if( ADC_REQUEST_OK == retState )
        {
            retState = Adc_Set_Delay( stabUs );
        }
        else
        {
            /* Path is not enabled, no stabilization time */
        }
    }
    else
    {
        /* Channel without path enable */
        retState = ADC_REQUEST_OK;
    }

    return ( retState );
}


/**
 * \brief Selects regular group continuous conversion mode (CONT)
 *
 * \pre   Called from Adc_Set_TriggerMode() only (validated parameters, ADC disabled).
 *        DISCEN must be cleared before CONT is set.
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param llConvMode [in]: LL_ADC_REG_CONV_SINGLE / LL_ADC_REG_CONV_CONTINUOUS
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_RegContMode( adc_PeriphId_t periphId, uint32_t llConvMode )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_REG_SetContinuousMode( periphReg, llConvMode );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t regValue = LL_ADC_REG_GetContinuousMode( periphReg );

        if( llConvMode == regValue )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Conversion mode has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Selects regular group discontinuous mode (DISCEN, one rank per trigger)
 *
 * \pre   Called from Adc_Set_TriggerMode() only (validated parameters, ADC disabled).
 *        CONT must be cleared before DISCEN is set.
 *
 * \param periphId  [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param llDiscont [in]: LL_ADC_REG_SEQ_DISCONT_DISABLE / LL_ADC_REG_SEQ_DISCONT_1RANK
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_RegDiscontMode( adc_PeriphId_t periphId, uint32_t llDiscont )
{
    adc_RequestState_t  retState  = ADC_REQUEST_ERROR;
    ADC_TypeDef * const periphReg = adc_PeriphConf[ periphId ].PeriphReg;

    LL_ADC_REG_SetSequencerDiscont( periphReg, llDiscont );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t regValue = LL_ADC_REG_GetSequencerDiscont( periphReg );

        if( llDiscont == regValue )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Discontinuous mode has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    return ( retState );
}


/**
 * \brief Busy-wait delay in microseconds derived from the actual CPU (HCLK) frequency
 *
 * \note  One loop iteration takes at least one CPU clock cycle, so the delay is never shorter
 *        than required (it is longer, depending on the compiler optimization).
 *
 * \param delayUs [in]: Required delay in microseconds
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise (HCLK frequency not available) returns
 *         \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_Delay( adc_TimeUs_t delayUs )
{
    adc_RequestState_t       retState = ADC_REQUEST_ERROR;
    rcc_FreqHz_t             hclkFreq = 0u;
    const rcc_RequestState_t rccState = Rcc_Get_ClkBusClk( RCC_CLK_BUS_AHB, &hclkFreq );

    if( ( RCC_REQUEST_OK == rccState ) &&
        ( 0u             != hclkFreq )    )
    {
        /* CPU clock cycles per microsecond, rounded up */
        const adc_TimeoutCnt_t cyclesPerUs = (adc_TimeoutCnt_t)ADC_DIV_ROUND_UP( hclkFreq, ADC_US_PER_S );
        const adc_TimeoutCnt_t loopCnt     = (adc_TimeoutCnt_t)delayUs * cyclesPerUs;

        for( volatile adc_TimeoutCnt_t delayCnt = 0u; loopCnt > delayCnt; delayCnt ++ )
        {
            /* Busy-wait: intentionally empty */
        }

        retState = ADC_REQUEST_OK;
    }
    else
    {
        /* CPU clock frequency is not available, delay can not be derived */
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calculates ADC kernel clock frequency for a clock source and divider
 *
 * PCLK (synchronous mode) is the APB bus clock, SYSCLK / HSIKER the RCC kernel clock of the ADC.
 *
 * \param clkSource  [in]: ADC clock source, value from \ref adc_ClkSrc_t
 * \param clkDiv     [in]: ADC clock divider, value from \ref adc_ClkDiv_t
 * \param clkFreqHz [out]: Pointer to store the ADC kernel clock frequency in Hz (not ADC_NULL_PTR)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Get_ClockFreq( adc_ClkSrc_t clkSource,
                                             adc_ClkDiv_t clkDiv,
                                             adc_FreqHz_t * const clkFreqHz )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_CLK_SRC_CNT > clkSource ) &&
        ( ADC_CLK_DIV_CNT > clkDiv    )    )
    {
        rcc_FreqHz_t       srcFreq  = 0u;
        rcc_RequestState_t rccState = RCC_REQUEST_ERROR;

        if( ADC_CLK_SRC_PCLK == clkSource )
        {
            /* Synchronous clock mode - ADC clocked by the APB clock */
            rccState = Rcc_Get_ClkBusClk( RCC_CLK_BUS_APB, &srcFreq );
        }
        else
        {
            /* Asynchronous clock mode - RCC kernel clock of the ADC */
            rccState = Rcc_Get_PeriphClk( adc_ClkSrcRccLut[ clkSource ], &srcFreq );
        }

        if( RCC_REQUEST_OK == rccState )
        {
            *clkFreqHz = (adc_FreqHz_t)srcFreq / adc_ClkDivValueLut[ clkDiv ];
            retState   = ADC_REQUEST_OK;
        }
        else
        {
            /* Clock source frequency is not available */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the active ADC kernel clock frequency (last selected clock source and the
 *        divider configured in HW)
 *
 * \param clkFreqHz [out]: Pointer to store the ADC kernel clock frequency in Hz (not ADC_NULL_PTR)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Get_ActiveClockFreq( adc_FreqHz_t * const clkFreqHz )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;
    adc_ClkDiv_t       clkDiv   = ADC_CLK_DIV_CNT;

    retState = Adc_Get_ClockDivider( &clkDiv );

    if( ADC_REQUEST_OK == retState )
    {
        retState = Adc_Get_ClockFreq( adc_ShadowClkSrc, clkDiv, clkFreqHz );
    }
    else
    {
        /* Clock divider can not be decoded */
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that a clock source / divider combination is valid and results in an ADC kernel
 *        clock frequency within ADC_CLK_FREQ_MIN_HZ - ADC_CLK_FREQ_MAX_HZ
 *
 * - PCLK (synchronous mode) supports only ADC_CLK_DIV_1 / 2 / 4.
 * - PCLK / 1 requires the AHB and APB prescalers in bypass (50 % duty cycle of the ADC clock,
 *   RM0490 Rev 6 16.4.5).
 *
 * \param clkSource [in]: ADC clock source, value from \ref adc_ClkSrc_t
 * \param clkDiv    [in]: ADC clock divider, value from \ref adc_ClkDiv_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the combination is valid and the resulting frequency is
 *         within the allowed range. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_ClockFreq( adc_ClkSrc_t clkSource, adc_ClkDiv_t clkDiv )
{
    adc_RequestState_t retState  = ADC_REQUEST_ERROR;
    adc_FreqHz_t       clkFreqHz = 0u;

    if( ( ADC_CLK_SRC_PCLK     == clkSource ) &&
        ( ADC_CLK_DIV_SYNC_CNT <= clkDiv    )    )
    {
        /* Synchronous (PCLK) clock mode supports only dividers 1, 2 and 4 */
        retState = ADC_REQUEST_ERROR;
    }
    else if( ( ADC_CLK_SRC_PCLK == clkSource ) &&
             ( ADC_CLK_DIV_1    == clkDiv    )    )
    {
        /* PCLK / 1 needs a 50 % duty cycle - AHB and APB prescalers in bypass */
        retState = Adc_Check_BusPrescalers( );
    }
    else
    {
        /* Divider is available for the clock source */
        retState = ADC_REQUEST_OK;
    }

    if( ADC_REQUEST_OK == retState )
    {
        retState = Adc_Get_ClockFreq( clkSource, clkDiv, &clkFreqHz );
    }
    else
    {
        /* Combination is not valid, frequency is not evaluated */
    }

    if( ADC_REQUEST_OK == retState )
    {
        if( ( ADC_CLK_FREQ_MIN_HZ <= clkFreqHz ) &&
            ( ADC_CLK_FREQ_MAX_HZ >= clkFreqHz )    )
        {
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* ADC kernel clock frequency is out of the allowed range */
            retState = ADC_REQUEST_ERROR;
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that the AHB and APB prescalers are in bypass (dividers 1) - required by the
 *        synchronous clock mode PCLK / 1 (CKMODE = 3, RM0490 Rev 6 16.4.5)
 *
 * \return Returns \ref ADC_REQUEST_OK if both prescalers are 1. Otherwise (also when a divider
 *         is not available) returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_BusPrescalers( void )
{
    adc_RequestState_t       retState = ADC_REQUEST_ERROR;
    rcc_ClkBusDiv_t          ahbDiv   = (rcc_ClkBusDiv_t)RCC_AHB_DIVIDER_512;
    rcc_ClkBusDiv_t          apbDiv   = (rcc_ClkBusDiv_t)RCC_APB_DIVIDER_16;
    const rcc_RequestState_t ahbState = Rcc_Get_ClkBusDivider( RCC_CLK_BUS_AHB, &ahbDiv );
    const rcc_RequestState_t apbState = Rcc_Get_ClkBusDivider( RCC_CLK_BUS_APB, &apbDiv );

    if( ( RCC_REQUEST_OK                     == ahbState ) &&
        ( RCC_REQUEST_OK                     == apbState ) &&
        ( (rcc_ClkBusDiv_t)RCC_AHB_DIVIDER_1 == ahbDiv   ) &&
        ( (rcc_ClkBusDiv_t)RCC_APB_DIVIDER_1 == apbDiv   )    )
    {
        retState = ADC_REQUEST_OK;
    }
    else
    {
        /* Bus clock is divided (or not available) - PCLK / 1 is not allowed */
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Checks that a sampling time satisfies the minimum sampling time of a channel input
 *        at the active ADC kernel clock (internal channels, see adc_SamplingMinNsLut)
 *
 * \param channelInput [in]: Channel input, value from \ref adc_ChannelInput_t
 * \param samplingTime [in]: Sampling time, value from \ref adc_ChannelSampling_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the input has no minimum sampling time or the sampling
 *         time is long enough. Otherwise (also when the ADC clock frequency is not available)
 *         returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_SamplingTime( adc_ChannelInput_t channelInput, adc_ChannelSampling_t samplingTime )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_CHANNEL_INPUT_CNT    > channelInput ) &&
        ( ADC_CHANNEL_SAMPLING_CNT > samplingTime )    )
    {
        const adc_TimeNs_t minSamplingNs = adc_SamplingMinNsLut[ channelInput ];
        adc_FreqHz_t       clkFreqHz     = 0u;

        if( ADC_SAMPLING_MIN_NONE_NS == minSamplingNs )
        {
            /* Input has no minimum sampling time requirement */
            retState = ADC_REQUEST_OK;
        }
        else
        {
            retState = Adc_Get_ActiveClockFreq( &clkFreqHz );

            if( ( ADC_REQUEST_OK == retState  ) &&
                ( 0u             != clkFreqHz )    )
            {
                /* Sampling time in ns = half cycles * 1e9 / ( 2 * fADC ) */
                const uint64_t samplingNs = ( (uint64_t)adc_SamplingHalfCyclesLut[ samplingTime ] * ADC_NS_PER_S ) /
                                            ( (uint64_t)clkFreqHz * ADC_HALF_CYCLES_PER_CYCLE );

                if( (uint64_t)minSamplingNs <= samplingNs )
                {
                    retState = ADC_REQUEST_OK;
                }
                else
                {
                    /* Sampling time is shorter than required by the input */
                    retState = ADC_REQUEST_ERROR;
                }
            }
            else
            {
                /* ADC kernel clock frequency is not available */
                retState = ADC_REQUEST_ERROR;
            }
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Selects the common sampling time register (SMP1 / SMP2) for the sampling time of a channel
 *
 * - A register already holding the sampling time is used without register access.
 * - Otherwise a register not selected by another channel of adc_ShadowSamplingChannels is
 *   written with the sampling time (read-back verified).
 * - Otherwise (both registers selected by other channels) the request is rejected - at most
 *   2 different sampling times per peripheral (RM0490 Rev 6 16.4.9).
 *
 * \pre   Parameters validated and no conversion ongoing (called from Adc_Set_SamplingTime() only).
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param channelId    [in]: ADC channel identification, value from \ref adc_ChannelId_t
 * \param samplingTime [in]: Required sampling time, value from \ref adc_ChannelSampling_t
 * \param llSlot      [out]: LL_ADC_SAMPLINGTIME_COMMON_1 / _2, written only on success
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if a register holds the sampling
 *         time. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Get_SamplingSlot( adc_PeriphId_t periphId,
                                                adc_ChannelId_t channelId,
                                                adc_ChannelSampling_t samplingTime,
                                                uint32_t * const llSlot )
{
    adc_RequestState_t         retState      = ADC_REQUEST_ERROR;
    ADC_TypeDef * const        periphReg     = adc_PeriphConf[ periphId ].PeriphReg;
    const uint32_t             llTime        = adc_SamplingTimeLut[ samplingTime ];
    const adc_AwdChannelMask_t channelMask   = ADC_CHANNEL_TO_AWD_MASK( channelId );
    const adc_AwdChannelMask_t otherChannels = adc_ShadowSamplingChannels[ periphId ] & ( ~channelMask );
    adc_FlagState_t            slotUsed[ ADC_SAMPLING_SLOT_CNT ];

    /* --- Common register already holding the sampling time --- */
    for( uint32_t slotIdx = 0u; ADC_SAMPLING_SLOT_CNT > slotIdx; slotIdx ++ )
    {
        const uint32_t slotTime = LL_ADC_GetSamplingTimeCommonChannels( periphReg, adc_SamplingSlotLut[ slotIdx ] );

        slotUsed[ slotIdx ] = ADC_FLAG_INACTIVE;

        if( ( ADC_REQUEST_OK != retState ) &&
            ( llTime         == slotTime )    )
        {
            *llSlot  = adc_SamplingSlotLut[ slotIdx ];
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* Register holds another sampling time or a register was already found */
        }
    }

    /* --- Common registers selected by the other channels --- */
    for( adc_ChannelId_t channelIdx = ADC_CHANNEL_0; ADC_CHANNEL_CNT > channelIdx; channelIdx ++ )
    {
        if( ADC_AWD_CHANNEL_MASK_NONE != ( otherChannels & ADC_CHANNEL_TO_AWD_MASK( channelIdx ) ) )
        {
            const uint32_t channelSlot = LL_ADC_GetChannelSamplingTime( periphReg,
                                                                        __LL_ADC_DECIMAL_NB_TO_CHANNEL( channelIdx ) );

            for( uint32_t slotIdx = 0u; ADC_SAMPLING_SLOT_CNT > slotIdx; slotIdx ++ )
            {
                if( adc_SamplingSlotLut[ slotIdx ] == channelSlot )
                {
                    slotUsed[ slotIdx ] = ADC_FLAG_ACTIVE;
                }
                else
                {
                    /* Channel selects the other register */
                }
            }
        }
        else
        {
            /* Channel keeps no common register */
        }
    }

    /* --- Free common register is written with the sampling time --- */
    for( uint32_t slotIdx = 0u; ADC_SAMPLING_SLOT_CNT > slotIdx; slotIdx ++ )
    {
        if( ( ADC_REQUEST_OK    != retState            ) &&
            ( ADC_FLAG_INACTIVE == slotUsed[ slotIdx ] )    )
        {
            LL_ADC_SetSamplingTimeCommonChannels( periphReg, adc_SamplingSlotLut[ slotIdx ], llTime );

            for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
            {
                const uint32_t slotTime = LL_ADC_GetSamplingTimeCommonChannels( periphReg,
                                                                                adc_SamplingSlotLut[ slotIdx ] );

                if( llTime == slotTime )
                {
                    retState = ADC_REQUEST_OK;
                    break;
                }
                else
                {
                    /* Sampling time has not yet been applied, keep return state as error */
                    retState = ADC_REQUEST_ERROR;
                }
            }

            if( ADC_REQUEST_OK == retState )
            {
                *llSlot = adc_SamplingSlotLut[ slotIdx ];
            }
            else
            {
                /* Common register could not be written - another register is tried */
            }
        }
        else
        {
            /* Register is selected by another channel or a register was already found */
        }
    }

    return ( retState );
}


/* -------------------------------------------------------------------------- */
/* --------------------------- Data transfer core --------------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Validates data transfer configuration
 *
 * - TransferMode and BufferMode must be valid.
 * - DataBuffer == ADC_NULL_PTR is allowed only in POLL mode (manual polling by Adc_Get_RegData()).
 *   Otherwise BufferSize must be > 0.
 * - Mode specific rules are checked by the mode handler (DMA: DMA channel and buffer size limit).
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param dataConfig [in]: Pointer to data transfer configuration \ref adc_DataConfig_t
 *
 * \return Returns \ref ADC_REQUEST_OK if the configuration is valid. Otherwise returns
 *         \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Check_DataConfig( adc_PeriphId_t periphId,
                                                const adc_DataConfig_t * const dataConfig )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT        >  periphId                 ) &&
        ( ADC_NULL_PTR          != dataConfig               ) &&
        ( ADC_TRANSFER_MODE_CNT >  dataConfig->TransferMode ) &&
        ( ADC_BUFFER_MODE_CNT   >  dataConfig->BufferMode   )    )
    {
        if( ADC_NULL_PTR != dataConfig->DataBuffer )
        {
            if( 0u < dataConfig->BufferSize )
            {
                retState = ADC_REQUEST_OK;
            }
            else
            {
                /* Buffer without size */
                retState = ADC_REQUEST_ERROR;
            }
        }
        else if( ADC_TRANSFER_MODE_POLL == dataConfig->TransferMode )
        {
            /* Regular results are not collected (manual polling) */
            retState = ADC_REQUEST_OK;
        }
        else
        {
            /* DMA / ISR mode needs a buffer for regular results */
            retState = ADC_REQUEST_ERROR;
        }

        if( ADC_REQUEST_OK == retState )
        {
            retState = adc_XferModeLut[ dataConfig->TransferMode ].CheckConfig( periphId, dataConfig );
        }
        else
        {
            /* Common part of the configuration is invalid */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Stores the data transfer configuration, sets overrun behavior of the transfer mode
 *        (adc_OvrModeLut) and initializes the mode handler
 *
 * \note  Initialization state is set before the mode handler is initialized, so a partially
 *        initialized handler is released by Adc_Deinit().
 *
 * \pre   Configuration was validated by Adc_Check_DataConfig(), the ADC is disabled and the
 *        previous mode handler is deinitialized (called from Adc_PeriphInit() / Adc_Set_DataConfig()).
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param dataConfig [in]: Pointer to data transfer configuration \ref adc_DataConfig_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_XferInit( adc_PeriphId_t periphId,
                                            const adc_DataConfig_t * const dataConfig )
{
    adc_RequestState_t        retState  = ADC_REQUEST_ERROR;
    adc_XferContext_t * const xferCtx   = &adc_XferContext[ periphId ];
    ADC_TypeDef * const       periphReg = adc_PeriphConf[ periphId ].PeriphReg;
    const uint32_t            llOvrMode = adc_OvrModeLut[ dataConfig->TransferMode ];

    /* Overrun behavior by transfer mode: DMA keeps the unread result (lost sample reported as
     * overrun), ISR / POLL keep the latest result in DR */
    LL_ADC_REG_SetOverrun( periphReg, llOvrMode );

    for( adc_TimeoutCnt_t iterationCnt = 0u; ADC_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t ovrMode = LL_ADC_REG_GetOverrun( periphReg );

        if( llOvrMode == ovrMode )
        {
            retState = ADC_REQUEST_OK;
            break;
        }
        else
        {
            /* Overrun mode has not yet been applied, keep return state as error */
            retState = ADC_REQUEST_ERROR;
        }
    }

    if( ADC_REQUEST_OK == retState )
    {
        /* Configuration is copied - the structure may be a temporary (stack) variable */
        xferCtx->Config    = *dataConfig;
        xferCtx->BufferIdx = 0u;
        xferCtx->XferState = ADC_FUNCTION_INACTIVE;
        xferCtx->InitState = ADC_FUNCTION_ACTIVE;

        retState = adc_XferModeLut[ xferCtx->Config.TransferMode ].Init( periphId );
    }
    else
    {
        /* Overrun behavior could not be configured, mode handler is not initialized */
    }

    return ( retState );
}


/**
 * \brief Arms the regular data transfer (called by Adc_Set_RegStart() before ADSTART)
 *
 * \note  If the transfer is already running (buffer not yet full), it continues at the current
 *        buffer position. Without DataBuffer (manual polling) nothing is armed.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_XferStart( adc_PeriphId_t periphId )
{
    adc_RequestState_t        retState = ADC_REQUEST_ERROR;
    adc_XferContext_t * const xferCtx  = &adc_XferContext[ periphId ];

    if( ( ADC_FUNCTION_ACTIVE   == xferCtx->InitState         ) &&
        ( ADC_FUNCTION_INACTIVE == xferCtx->XferState         ) &&
        ( ADC_NULL_PTR          != xferCtx->Config.DataBuffer )    )
    {
        xferCtx->BufferIdx = 0u;
        xferCtx->XferState = ADC_FUNCTION_ACTIVE;

        retState = adc_XferModeLut[ xferCtx->Config.TransferMode ].Start( periphId );

        if( ADC_REQUEST_OK != retState )
        {
            xferCtx->XferState = ADC_FUNCTION_INACTIVE;
        }
        else
        {
            /* Data transfer is armed */
        }
    }
    else
    {
        /* Transfer is not initialized, already running or no buffer is used */
        retState = ADC_REQUEST_OK;
    }

    return ( retState );
}


/**
 * \brief Stops the regular data transfer (called by Adc_Set_RegStop())
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
static adc_RequestState_t Adc_Set_XferStop( adc_PeriphId_t periphId )
{
    adc_RequestState_t        retState = ADC_REQUEST_ERROR;
    adc_XferContext_t * const xferCtx  = &adc_XferContext[ periphId ];

    if( ( ADC_FUNCTION_ACTIVE == xferCtx->InitState ) &&
        ( ADC_FUNCTION_ACTIVE == xferCtx->XferState )    )
    {
        xferCtx->XferState = ADC_FUNCTION_INACTIVE;

        retState = adc_XferModeLut[ xferCtx->Config.TransferMode ].Stop( periphId );
    }
    else
    {
        /* Data transfer is not running */
        retState = ADC_REQUEST_OK;
    }

    return ( retState );
}


/* -------------------------------------------------------------------------- */
/* --------------------- Private interface (see Adc.h) ---------------------- */
/* -------------------------------------------------------------------------- */

/**
 * \brief Returns CMSIS register pointer of an ADC peripheral (for data transfer handlers)
 *
 * \param periphId   [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param periphReg [out]: Pointer to store the register pointer. Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_PeriphReg( adc_PeriphId_t periphId, ADC_TypeDef ** const periphReg )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId  ) &&
        ( ADC_NULL_PTR   != periphReg )    )
    {
        *periphReg = adc_PeriphConf[ periphId ].PeriphReg;
        retState   = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns data transfer context of an ADC peripheral (for data transfer handlers)
 *
 * \param periphId     [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param xferContext [out]: Pointer to store the context pointer. Must not be ADC_NULL_PTR.
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Get_XferContext( adc_PeriphId_t periphId, adc_XferContext_t ** const xferContext )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT >  periphId    ) &&
        ( ADC_NULL_PTR   != xferContext )    )
    {
        *xferContext = &adc_XferContext[ periphId ];
        retState     = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Stores one regular result into DataBuffer (ISR / POLL mode) and reports half / full
 *        buffer events
 *
 * \note  Called from ADC interrupt (ISR mode) or Adc_Task() (POLL mode). Results received
 *        while the transfer is not running are dropped.
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param data     [in]: Regular conversion result (RAW value)
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_XferData( adc_PeriphId_t periphId, adc_Data_t data )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        adc_XferContext_t * const xferCtx = &adc_XferContext[ periphId ];

        retState = ADC_REQUEST_OK;

        if( ( ADC_FUNCTION_ACTIVE        == xferCtx->XferState         ) &&
            ( ADC_NULL_PTR               != xferCtx->Config.DataBuffer ) &&
            ( xferCtx->Config.BufferSize >  xferCtx->BufferIdx         )    )
        {
            const adc_BufferSize_t halfSize = xferCtx->Config.BufferSize / ADC_BUFFER_HALF_DIVIDER;

            xferCtx->Config.DataBuffer[ xferCtx->BufferIdx ] = data;
            xferCtx->BufferIdx ++;

            if( ( 0u       != halfSize           ) &&
                ( halfSize == xferCtx->BufferIdx )    )
            {
                retState = Adc_Set_XferHalf( periphId );
            }
            else
            {
                /* Half of the buffer not reached in this step */
            }

            if( xferCtx->Config.BufferSize <= xferCtx->BufferIdx )
            {
                retState = Adc_Set_XferDone( periphId );
            }
            else
            {
                /* Buffer is not full yet */
            }
        }
        else
        {
            /* Transfer is not running - result is dropped */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reports half filled buffer (HalfTransferCallback)
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_XferHalf( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        adc_Callback_t * const callback = adc_XferContext[ periphId ].Config.HalfTransferCallback;

        if( ADC_NULL_PTR != callback )
        {
            callback();
        }
        else
        {
            /* Event is not reported */
        }

        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Handles full buffer: circular buffer continues from DataBuffer[ 0 ], one shot buffer
 *        stops the regular conversion and transfer (Adc_Set_RegStop()); then
 *        TransferCompleteCallback is called (the transfer can be restarted from the callback)
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_XferDone( adc_PeriphId_t periphId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ADC_PERIPH_CNT > periphId )
    {
        adc_XferContext_t * const xferCtx  = &adc_XferContext[ periphId ];
        adc_Callback_t * const    callback = xferCtx->Config.TransferCompleteCallback;

        if( ADC_BUFFER_MODE_CIRCULAR == xferCtx->Config.BufferMode )
        {
            /* Next result is stored to the buffer start (DMA is re-armed by Adc_Dma.c) */
            xferCtx->BufferIdx = 0u;
            retState           = ADC_REQUEST_OK;
        }
        else
        {
            /* One shot - conversion and data transfer are stopped */
            retState = Adc_Set_RegStop( periphId );
        }

        if( ADC_NULL_PTR != callback )
        {
            callback();
        }
        else
        {
            /* Event is not reported */
        }
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reports a data transfer error (ErrorCallback)
 *
 * \param periphId [in]: ADC peripheral identification, value from \ref adc_PeriphId_t
 * \param errorId  [in]: Error identification, value from \ref adc_ErrorId_t
 *
 * \return Function processing state. Returns \ref ADC_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref ADC_REQUEST_ERROR.
 */
adc_RequestState_t Adc_Set_XferError( adc_PeriphId_t periphId, adc_ErrorId_t errorId )
{
    adc_RequestState_t retState = ADC_REQUEST_ERROR;

    if( ( ADC_PERIPH_CNT > periphId ) &&
        ( ADC_ERROR_CNT  > errorId  )    )
    {
        adc_ErrCallback_t * const callback = adc_XferContext[ periphId ].Config.ErrorCallback;

        if( ADC_NULL_PTR != callback )
        {
            callback( errorId );
        }
        else
        {
            /* Error is not reported */
        }

        retState = ADC_REQUEST_OK;
    }
    else
    {
        retState = ADC_REQUEST_ERROR;
    }

    return ( retState );
}


/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
