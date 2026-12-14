# ADC MCAL Module

The **ADC (Analog-to-Digital Converter) MCAL module** provides an abstraction layer for managing analog-to-digital conversion peripherals on STM32 microcontrollers.  
This module is part of the MCAL layer and ensures a unified API across different STM32 families.  
Different families are maintained in separate branches; users can switch to the appropriate branch for their MCU family.

---

## Features

- Initialization and deinitialization of the ADC peripheral: internal regulator, self-calibration, enable
- Common clock configuration: synchronous APB clock (PCLK / 1, 2, 4) or asynchronous kernel clock (SYSCLK / HSIKER) with prescaler 1 - 256, ADC clock frequency checked against the device limits
- Regular sequence (1 - 23 ranks), software and hardware triggers with edge selection, single / continuous / discontinuous mode
- Channel inputs: single-ended pins (pins configured as analog by the module), temperature sensor, internal reference voltage, VDDA, VSSA
- Sampling time per channel (two common sampling times) with minimal sampling time check of internal signals
- Resolution 12 / 10 / 8 / 6 bit
- Data transfer of regular results by DMA, interrupt or polling (`Adc_Task()`) - one shot / circular buffer, half transfer, transfer complete and error callbacks
- Analog watchdogs 1 - 3 (thresholds in the configured resolution)
- Every register write verified by read-back, HW state checked before configuration changes

---

## STM32C0 specifics

The public interface is the same as on STM32G4 / STM32H5. Differences of the STM32C0 implementation:

| Feature                   | STM32C0 behavior                                                                                             |
|---------------------------|--------------------------------------------------------------------------------------------------------------|
| ADC peripherals           | ADC1 on all lines (`ADC_PERIPH_1`)                                                                           |
| Clock source              | `ADC_CLK_SRC_PCLK` (synchronous, CKMODE: PCLK / 1, 2, 4), `ADC_CLK_SRC_SYSCLK` and `ADC_CLK_SRC_HSIKER` (asynchronous, RCC ADCSEL, ADC_CCR PRESC 1 - 256); PCLK / 1 needs AHB and APB prescaler 1 (RM0490 Rev 6 16.4.5); a different source releases the active one in RCC first (STM32H5 bug AB#1043) |
| Clock limits              | ADC clock 0.14 - 35 MHz (STM32C071 datasheet DS14693 Table 56 - see "Datasheet check")                       |
| Triggers                  | TIM1 TRGO2, TIM1 CH4, TIM2 TRGO (C051 / C071 / C091 / C092), TIM3 TRGO, TIM15 TRGO (C091 / C092), EXTI line 11 |
| Conversion modes          | `ADC_REG_TRIGGER_MODE_SINGLE`, `_CONTINUOUS`, `_DISCONT_1RANK` (DISCEN converts one channel per trigger, no DISCNUM) |
| Sequencer                 | Up to 8 ranks with channels 0 - 14: fully configurable sequencer (CHSELRMOD = 1, any order, repeated channels allowed); otherwise every channel once in strictly ascending (SCANDIR = 0) or strictly descending (SCANDIR = 1) order (CHSELRMOD = 0); other sequences are refused |
| Sampling time             | 1.5 - 160.5 cycles; two common sampling times SMP1 / SMP2, selected per channel (SMPSELx) - a sequence with a third different sampling time is refused |
| Channels                  | `ADC_CHANNEL_0` - `ADC_CHANNEL_22`; channels 9, 10, 15, 16 are internal (no pin)                             |
| Internal inputs           | TEMP 9 (ADC_CCR TSEN), VREFINT 10 (ADC_CCR VREFEN), VDDA 15, VSSA 16 (no enable bit)                         |
| Injected group            | None - `Adc_Set_InjStart()`, `Adc_Set_InjStop()` and `Adc_Get_InjData()` return `ADC_REQUEST_ERROR`         |
| Analog watchdogs          | Modes `ADC_AWD_MODE_ALL` and `ADC_AWD_MODE_SINGLE`; AWD1 all channels or one channel, AWD2 / AWD3 channel set (ADC_AWDxCR, channels 0 - 22); no event filter (only `ADC_AWD_FILTER_NONE`) |
| Oversampler               | Not used (OVSE = 0)                                                                                          |
| DMA                       | DMA1 channel selected by `DmaChannelId` (1 - 3 on C011 / C031, 1 - 5 on C051 / C071, 1 - 7 on C091 / C092), request routed by DMAMUX1 (`DMA_REQ_ADC1`) |
| Interrupt line            | `ADC1_IRQn` (own line), priority 0 - 3 (Cortex-M0+)                                                          |
| Errors                    | ADC overrun and DMA transfer error; `ADC_ERROR_DMA_CONFIG`, `_CONFIG_UPDATE` and `_TRIGGER_OVERRUN` are never reported |

### Device errata (ES0568 / ES0569 / ES0618 / ES0624 / ES0625)

ES0568: STM32C031, ES0569: STM32C011, ES0618: STM32C071, ES0624: STM32C051, ES0625: STM32C091 / C092.

Application level (no workaround in the module):

- 2.5.1 (all sheets) - overrun flag is not set if the EOC reset coincides with the end of a new conversion: the result is lost, but OVR may stay low. Workaround of the sheets: read ADC_DR (or clear EOC) within less than one conversion time. DMA mode reads every result in time. In ISR mode the conversion time must be longer than the interrupt latency, in POLL mode longer than the period of `Adc_Task()` - otherwise a lost result may not be reported as `ADC_ERROR_OVERRUN`.
- ES0568 / ES0569 2.2.2 - PA11 Schmitt trigger remains effective in analog input mode: channel 11 on PA11 (STM32C011 / C031) may increase the consumption when the input voltage is near the GPIO input thresholds. An unused PA11 should have a pull-up or pull-down.

---

## Supported Hardware

| MCU line                  | Peripherals | Interrupt line | Channel pins                                                                 |
|---------------------------|-------------|----------------|------------------------------------------------------------------------------|
| STM32C011                 | ADC1        | ADC1           | IN0 - IN8 PA0 - PA8, IN11 PA11, IN12 PA12, IN13 PA13, IN14 PA14              |
| STM32C031 / C051          | ADC1        | ADC1           | as STM32C011, IN17 - IN22 PB0, PB1, PB2, PB10, PB11, PB12                    |
| STM32C071 / C091 / C092   | ADC1        | ADC1           | as STM32C031, but IN11 PC4, IN12 PC5                                          |

Channel to pin mapping is generated from the STM32CubeMX database (signals ADC1_INy); a channel without a pin on the device line is refused for the pin input (pins missing in a smaller package of the line are not checked). PA13 / PA14 are the SWD pins - the channels 13 / 14 disconnect the debugger.

Not tested on hardware - no STM32C0 board is available.

---

## Module Structure

| File          | Description                                                                 |
|---------------|-----------------------------------------------------------------------------|
| `Adc_Port.h`  | Public API                                                                  |
| `Adc_Types.h` | Public types                                                                |
| `Adc.c`       | Clock, peripheral, channel, sequence, trigger and watchdog configuration, data transfer core |
| `Adc_Dma.c`   | DMA data transfer (DMA1 channel with DMAMUX request of the ADC)             |
| `Adc_Isr.c`   | ADC interrupt (EOC / OVR, ADC1 line)                                        |
| `Adc_Poll.c`  | Polling data transfer (`Adc_Task()`)                                        |
| `Adc.h`, `Adc_Dma.h`, `Adc_Isr.h`, `Adc_Poll.h` | Private interfaces (not exported by the CMake library) |

---

## Public API

### Module Management
- `adc_ModuleVersion_t Adc_Get_ModuleVersion ( void );`
- `adc_RequestState_t  Adc_Init              ( adc_Config_t * const adcConfig );`
- `adc_RequestState_t  Adc_Deinit            ( adc_PeriphId_t periphId );`
- `void                Adc_Task              ( void );`

### Clock Configuration
- `Adc_Set_ClockSource` / `Adc_Get_ClockSource`, `Adc_Set_ClockDivider` / `Adc_Get_ClockDivider`

### Peripheral, Trigger and Conversion Control
- `Adc_PeriphInit`, `Adc_Set_PeriphActive`, `Adc_Set_PeriphInactive`
- `Adc_Set_` / `Adc_Get_` `TriggerSrc`, `TriggerMode`, `TriggerEdge`
- `Adc_Set_RegStart`, `Adc_Set_RegStop`, `Adc_Set_InjStart`, `Adc_Set_InjStop` (injected: always `ADC_REQUEST_ERROR`)

### Channels
- `Adc_ChannelInit`, `Adc_Set_` / `Adc_Get_` `Resolution`, `SamplingTime`, `ChannelInput`

### Data
- `Adc_Set_DataConfig`, `Adc_Get_DataConfig`, `Adc_Get_RegData`, `Adc_Get_InjData`, `Adc_Get_Flag`, `Adc_Clear_Flag`

### Analog Watchdog
- `Adc_AwdInit`, `Adc_Set_` / `Adc_Get_` `AwdThresholds`, `AwdFilter`

---

## Regular group conversion modes

`adc_PeriphConfig_t.RegTriggerMode` and `Adc_Set_TriggerMode()` / `Adc_Get_TriggerMode()` select the conversion mode of the regular group (RM0490 Rev 6 16.4.10, 16.4.11 and 16.5.1, ADC_CFGR1 bits CONT and DISCEN):

| `adc_RegTriggerMode_t` | ADC_CFGR1 | Behavior |
|---|---|---|
| `ADC_REG_TRIGGER_MODE_SINGLE` | CONT = 0, DISCEN = 0 | every trigger converts the whole sequence |
| `ADC_REG_TRIGGER_MODE_CONTINUOUS` | CONT = 1, DISCEN = 0 | after the first trigger the sequence is converted repeatedly |
| `ADC_REG_TRIGGER_MODE_DISCONT_1RANK` | CONT = 0, DISCEN = 1 | every trigger converts the next rank of the sequence |

In discontinuous mode the end of sequence flag (`ADC_FLAG_REG_EOS`) is set after the last rank and the next trigger starts with rank 1 again. With software trigger every `Adc_Set_RegStart()` converts one rank, the data transfer continues at the current buffer position.

- CONT and DISCEN are never set at the same time (forbidden by the reference manual); the bit which is cleared is written first.

---

## Analog watch-dog channel selection

`Adc_AwdInit()` selects the monitored channels by `adc_AwdConfig_t.AwdMode` (RM0490 Rev 6 16.8, ADC_CFGR1 AWD1CH / AWD1SGL / AWD1EN, ADC_AWD2CR / ADC_AWD3CR):

| Watch-dog | `ADC_AWD_MODE_ALL` | `ADC_AWD_MODE_SINGLE` |
|---|---|---|
| `ADC_AWD_1` | all converted channels (AWD1SGL = 0) | channel `AwdChannelId` (AWD1CH, AWD1SGL = 1) |
| `ADC_AWD_2`, `ADC_AWD_3` | all channels of the regular sequence | channels of `AwdChannelMask` |

- `adc_AwdChannelMask_t` is a channel set (bit n = channel n) built from `ADC_AWD_CHANNEL_MASK_0` - `ADC_AWD_CHANNEL_MASK_22` combined by bitwise OR (`ADC_AWD_CHANNEL_MASK_ALL`, `ADC_AWD_CHANNEL_MASK_NONE`). It is a type definition with symbolic constants, not an enumeration (MISRA - an OR of enumeration constants is not a value of the enumeration).
- The monitored channels must be converted in the regular sequence of the last `Adc_PeriphInit()` (RM0490 Rev 6 16.12.13 / 16.12.14: the channels selected by ADC_AWDxCR must also be selected in ADC_CHSELR); an empty channel set (it disables AWD2 / AWD3) is rejected. After `Adc_Deinit()` the single channel modes are rejected until the next `Adc_PeriphInit()`.
- `AwdChannelId` and `AwdChannelMask` are used only by the modes above, the other field is ignored.
- Thresholds are given in the configured resolution and stored as 12 bit values (ADC_AWDxTR).

---

## Usage Notes

- `Adc_Init()` configures the common clock first - the ADC must be disabled. A peripheral without regular channels is not touched.
- Clock, resolution, triggers, sequencer mode, DMA requests and watchdog channels can be changed only with the ADC disabled (ADC_CFGR1 / ADC_CFGR2 are writable only while ADEN = 0) - call `Adc_Set_PeriphInactive()` or `Adc_Deinit()` before reconfiguration.
- Internal inputs require a minimal sampling time (temperature sensor 5 us, VREFINT 4 us) - the module refuses shorter sampling at the active ADC clock.
- DMA and ISR modes need a buffer for regular results, polling mode without buffer allows manual reading by `Adc_Get_RegData()`.
- `Adc_Deinit()` keeps the RCC clock of the ADC enabled (the clock source is changed only by `Adc_Set_ClockSource()`).

### Datasheet check

- Checked against the STM32C071 datasheet DS14693 Rev 2: ADC clock 0.14 - 35 MHz and sampling time 1.5 - 160.5 cycles (Table 56), minimal sampling time of the temperature sensor 5 us (Table 59) and of VREFINT 4 us (Table 27). The stabilization waits of the LL driver used by the module are the maximal values of the datasheet: ADC voltage regulator 20 us (Table 56), temperature sensor 120 us (Table 59), VREFINT buffer 12 us (Table 27).
- The datasheets of the other lines (C011, C031, C051, C091 / C092) are not available: their values are not checked, the module uses the same limits.

### Example

```c
adc_Config_t config = { 0 };

config.ClockSource  = ADC_CLK_SRC_SYSCLK;
config.ClockDivider = ADC_CLK_DIV_2;
config.PeriphConfig[ ADC_PERIPH_1 ].PeriphId       = ADC_PERIPH_1;
config.PeriphConfig[ ADC_PERIPH_1 ].RegTriggerId   = ADC_REG_TRIGGER_SOFTWARE;
config.PeriphConfig[ ADC_PERIPH_1 ].RegChannelsCnt = 1u;
config.PeriphConfig[ ADC_PERIPH_1 ].RegChannels[ 0u ] = (adc_ChannelConfig_t){ ADC_CHANNEL_10, ADC_CHANNEL_INPUT_VREF, ADC_CHANNEL_SAMPLING_160_5_CYCLES };
config.PeriphConfig[ ADC_PERIPH_1 ].DataConfig.TransferMode = ADC_TRANSFER_MODE_POLL;

if( ADC_REQUEST_OK == Adc_Init( &config ) )
{
    (void)Adc_Set_RegStart( ADC_PERIPH_1 );
}
```

---

## Testing

- Unit tests (host, Unity / CMock / RegMem): `Tests/UnitTests/Test_Adc.c` (71 test cases) - the ADC registers are emulated, calibration, ready flag, disable and stop by a synchronous HW model called by RegMem after every register store.
  ```bash
  cmake --preset STM32C071xB_UnitTest && cmake --build --preset STM32C071xB_UnitTest
  ctest --test-dir Build_STM32C071xB_UnitTest -L Adc
  ```
- Integration tests (target, EmBi_Platform `CMake/IntegrationTesting`): `Tests/IntegrationTests/ItTest_Adc.c` (19 test cases) need no external wiring - only internal channels are converted: VREFINT (VREF+ calculated with the factory value VREFINT_CAL within 2.0 - 3.6 V), temperature sensor (voltage within +-150 mV of the factory value TS_CAL1 at 30 degree C - STM32C0 has no TS_CAL2), VDDA (full scale) and VSSA (zero), whose distinct results show the order of the converted ranks. They cover the clock sources SYSCLK / HSIKER / PCLK, invalid configurations (sampling time, clock limit, sequence, third sampling time), deinit, the refused injected functions, polling / manual polling / ISR / DMA mode, 8-bit resolution, the fully configurable sequencer and the channel bitmap in both scan directions, two common sampling times, continuous conversion with circular DMA, one shot DMA restart, restart after a software stop, discontinuous mode and the analog watchdogs 1 - 3. The tests are compiled and linked for STM32C011x6 / C071xB / C092xC only - no STM32C0 board is available, they were never run on hardware. STM32C011x4 (16 KB flash) is too small for the test firmware (about 27 KB).

---

## 🛠 CMake Integration

```cmake
target_link_libraries(User_Lib PRIVATE Adc_Lib)
```

---

## License

This project is licensed under the **Creative Commons Attribution–NonCommercial 4.0 International (CC BY-NC 4.0)**.

You are free to use, modify, and share this work for **non-commercial purposes**, provided appropriate credit is given.

See [LICENSE.md](LICENSE.md) for full terms or visit [creativecommons.org/licenses/by-nc/4.0](https://creativecommons.org/licenses/by-nc/4.0/).

---

## Authors

- **Mr.Nobody** — [embedbits.com](https://embedbits.com)

Contributions are welcome! Please open a pull request.

---

## 🌐 Useful Links

- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html)
- [Azure DevOps](https://azure.microsoft.com/en-us/services/devops/)
- [Embedbits Github](https://github.com/Embedbits)
- [CC BY-NC 4.0 License](https://creativecommons.org/licenses/by-nc/4.0/)
