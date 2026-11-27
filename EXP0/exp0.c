//*************************************************************************************
//
// Copyright: 2020-2021, Shanghai Jiao Tong University, Dept. of Electronic Engineering
// File name: exp0.c
// Description:
//    1. Three-channel ADC sampling on CH0/PE3, CH1/PE2 and CH2/PE1.
//    2. Left 4 digits show the current setpoint in A.
//    3. SW2 switches the right 4 digits between output current (A) and output voltage (V).
//    4. 1 kHz sampling and 16x hardware oversampling, with a sliding-window average
//       on each channel and an additional low-pass filter on CH0.
//    5. Input voltage must stay within [0-3.3 V], otherwise the pin may be damaged.
//    6. SW1: +0.1 A; SW4: -0.1 A; range 0.1-1.0 A, power-on default 0.8 A.
//    7. LED8: output-current page; LED7: output-voltage page.
//    8. DAC6571.c/.h drive PL0-SDA and PL1-SCL. Analog hardware performs regulation.
// Author:	Shanghai Jiao Tong University, Dept. of Electronic Engineering
// Version: 1.0.0.20201125
// Date:	2020-11-2+
// History:
//		2026-10-16: extended to three channels; timer-triggered sampling + hardware
//		            oversampling + sliding average; shows voltage (mV).
//
//*************************************************************************************

//*************************************************************************************
//
// Header files
//
//*************************************************************************************
#include <stdint.h>
#include <stdbool.h>
#include "inc/hw_ints.h"         // interrupt vector numbers (INT_ADC0SS1, ...)
#include "inc/hw_memmap.h"        // base address macros
#include "inc/hw_types.h"         // data types and register access helpers
#include "driverlib/debug.h"      // debug helpers
#include "driverlib/gpio.h"       // GPIO API
#include "driverlib/pin_map.h"    // TM4C peripheral pin-mux macro definitions
#include "driverlib/sysctl.h"	  // system control / clocking
#include "driverlib/systick.h"    // SysTick driver
#include "driverlib/interrupt.h"  // NVIC interrupt controller driver
#include "driverlib/adc.h"        // ADC API
#include "driverlib/timer.h"      // Timer driver (timer-triggered ADC)
#include "tm1638.h"               // TM1638 display driver
#include "uart_debug.h"           // UART debug output module
#include "DAC6571.h"              // course DAC6571 driver

//*************************************************************************************
//
// Macro definitions
//
//*************************************************************************************
#define SYSTICK_FREQUENCY	50		// SysTick rate = 50 Hz -> 20 ms loop period

#define V_T100ms 5                      // 0.1 s software timer overflow: 5 * 20 ms (UI refresh @10 Hz)

// ADC sampling and filtering parameters
#define ADC_NUM_CH        3             // number of ADC channels: CH0/PE3, CH1/PE2, CH2/PE1
#define ADC_TRIGGER_HZ    1000          // Timer0A ADC trigger rate: 1 kHz
#define ADC_OVS_FACTOR    16            // hardware oversampling 16x (16 kHz raw rate)
#define ADC_WINDOW_SIZE   128           // 128 samples per channel (~128 ms)
#define ADC_CONST_MV      3300          // full scale 3.300 V, in mV
#define CH0_IIR_DIVISOR   256           // alpha = 1/256 (~256 ms time constant at 1 kHz)
#define CH0_IIR_SCALE    4096           // keep fractional ADC counts in the filter state

// ---- Current-channel calibration (0.1 ohm sense resistor, PE2/CH1) ----
// Measured fit over ADC codes 103..1258: I(mA) = 0.8241 * ADC_code + 14.075.
// Scale both coefficients by 10000 to keep the calculation in integers.
#define CAL_I_SCALE                 10000u
#define CAL_I_MA_PER_CODE_SCALED     8241u
#define CAL_I_OFFSET_MA_SCALED     140750u

// Stage-2 setpoint and keypad parameters
#define CURRENT_MIN_MA       100
#define CURRENT_MAX_MA       1000
#define CURRENT_STEP_MA      100
#define CURRENT_DEFAULT_MA   800

// CH0/PE3 least-squares fit over ADC codes 626..1857:
// Vout(mV) = 2.40850298 * ADC_code + 33.91399345. Both coefficients use Q16.
#define CAL_V_MV_PER_CODE_Q  157844u
#define CAL_V_OFFSET_Q      2222587u
#define DAC_SUPPLY_MV        3300

// DAC code versus setpoint current in mA. Both fits include (975.3 mA, 270).
// 0..270:   code = 0.30199074 * I -  25.07774030
// 270..300: code = 0.90967184 * I - 618.23591324
#define DAC_CAL_SCALE         65536
#define DAC_CAL_LOW_SLOPE     19791
#define DAC_CAL_LOW_OFFSET    (-1643495)
#define DAC_CAL_HIGH_SLOPE    59616
#define DAC_CAL_HIGH_OFFSET   (-40516709)
#define DAC_CAL_HIGH_MIN_MA   976u       // first whole-mA setpoint above 975.3 mA
#define DAC_CAL_SPLIT_CODE    270
#define DAC_CAL_MAX_CODE      300

//*************************************************************************************
//
// Function prototypes
//
//*************************************************************************************
void GPIOInit(void);        // GPIO initialization
void ADCInit(void);         // ADC initialization
void TimerADCInit(void);    // Timer0A timer-triggered ADC initialization
void SysTickInit(void);     // SysTick interrupt setup
void DevicesInit(void);     // MCU peripheral init; calls the functions above
uint32_t RawToMilliVolts(uint32_t raw);     // convert ADC raw value to millivolts
static uint32_t VoltageToMilliVolts(uint32_t raw); // convert CH0/PE3 to output voltage (mV)
uint32_t CurrentToMilliAmps(uint32_t raw);  // convert CH1/PE2 raw value to actual current (mA)
uint32_t CurrentToDACCode(uint32_t current_ma);
void ScanKey(void);

//*************************************************************************************
//
// Variables
//
//*************************************************************************************

// Software timer counter (updated in SysTick ISR, read in the main loop -> volatile)
volatile uint8_t clock100ms = 0;

// Software timer overflow flag (updated in SysTick ISR, read in the main loop -> volatile)
volatile uint8_t clock100ms_flag = 0;

// 8-digit display characters
// NOTE: physical digit order on the board is 4,5,6,7,0,1,2,3 left to right
uint8_t digit[8]={' ',' ',' ',' ',' ',' ',' ',' '};

// 8 decimal points; 1 = on, 0 = off
// NOTE: decimal-point order on the board is 4,5,6,7,0,1,2,3 left to right
uint8_t pnt = 0x0;

// 8 LED indicator states; 0 = off, 1 = on
// NOTE: on-board LED order is 7,6,5,4,3,2,1,0 left to right (LED8..LED1)
uint8_t led[] = {0, 0, 0, 0, 0, 0, 0, 0};

// Stage-2 UI state; ScanKey() updates it in the SysTick ISR.
volatile uint16_t current_set_ma = CURRENT_DEFAULT_MA;
volatile uint8_t dac_update_flag = 0;
volatile uint8_t display_page = 0;       // Right digits: 0 = Iout, 1 = Vout

// Keypad scan state, following the course dac_demo.c.
uint8_t key_code = 0;
uint8_t key_cnt = 0;

// System clock frequency
uint32_t ui32SysClock;

// Sliding-window state and the latest filtered codes for all three channels.
volatile uint32_t g_ui32ADCWin[ADC_NUM_CH][ADC_WINDOW_SIZE];
volatile uint32_t g_ui32ADCWinSum[ADC_NUM_CH];
volatile uint8_t  g_ui8ADCWinIdx = 0;                        // ring buffer write index
volatile uint8_t  g_ui8ADCWinCnt = 0;                        // number of filled samples
volatile uint32_t g_ui32ADCAvg[ADC_NUM_CH];                  // latest filtered code (0-4095)

//*************************************************************************************
//
// Main program
//
//*************************************************************************************
int main(void)
{
    uint32_t dac_code;

	DevicesInit();            // MCU peripheral initialization

	while (clock100ms < 3);   // wait >60 ms for TM1638 power-up to complete
	TM1638_Init();	          // initialize TM1638
    dac_code = CurrentToDACCode(CURRENT_DEFAULT_MA);
    DAC6571_Fastmode_Operation(dac_code);

	while (1)
	{
        if (clock100ms_flag == 1)       // 100 ms tick reached (UI refresh @10 Hz)
        {
            uint32_t raw0, raw1, output_mv, mv1, mv2, ima, left_value, right_value, dac_expected_mv;

            clock100ms_flag = 0;

            // Reuse the filtered CH0 and CH1 codes for calibration and UART reporting.
            raw0 = g_ui32ADCAvg[0];
            raw1 = g_ui32ADCAvg[1];
            output_mv = VoltageToMilliVolts(raw0);   // CH0/PE3 (calibrated output voltage)
            mv1 = RawToMilliVolts(raw1);             // CH1/PE2 (current-sense voltage)
            mv2 = RawToMilliVolts(g_ui32ADCAvg[2]);   // CH2/PE1 (DAC output)
            ima = CurrentToMilliAmps(raw1);          // CH1/PE2 actual current (mA)

            // Left digits always show the setpoint in amperes.
            left_value = current_set_ma;
            digit[4] = left_value / 1000;
            digit[5] = left_value / 100 % 10;
            digit[6] = left_value / 10 % 10;
            digit[7] = left_value % 10;

            // Right digits show measured current (mA) or divider-corrected output voltage (mV).

            right_value = display_page ? output_mv : ima;
            digit[0] = right_value / 1000;
            digit[1] = right_value / 100 % 10;
            digit[2] = right_value / 10 % 10;
            digit[3] = right_value % 10;
            led[7] = !display_page;            // LED8: output current
            led[6] = display_page;             // LED7: output voltage

            // light the first decimal point of each group -> display "X.YYY"
            pnt = (1 << 4) | (1 << 0);

            // Report the filtered readings and the currently commanded DAC code.
            dac_expected_mv = (dac_code * DAC_SUPPLY_MV + DAC6571_code_max / 2) /
                              DAC6571_code_max;
            UART_DebugADCDump(raw0, raw1, g_ui32ADCAvg[2],
                              output_mv, mv1, mv2, ima, dac_code, dac_expected_mv);

            // Apply the next code after logging this sample.
            if (dac_update_flag == 1)
            {
                dac_update_flag = 0;
                dac_code = CurrentToDACCode(current_set_ma);
                DAC6571_Fastmode_Operation(dac_code);
            }
        }
	}
}

//*************************************************************************************
//
// Function:	void GPIOInit(void)
// Function:	GPIO initialization. Enable Port K and set PK4/PK5 as outputs; enable
//              Port M and set PM0 as output.
//              (PK4 = TM1638 STB, PK5 = TM1638 DIO, PM0 = TM1638 CLK)
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void GPIOInit(void)
{
	// configure the TM1638 chip pins
	SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOK);				// enable Port K
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOK)){};		// wait for Port K ready

	SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOM);				// enable Port M
	while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOM)){};		// wait for Port M ready

   // set Port K pins 4,5 (PK4,PK5) as outputs		PK4-STB  PK5-DIO
	GPIOPinTypeGPIOOutput(GPIO_PORTK_BASE, GPIO_PIN_4|GPIO_PIN_5);
	// set Port M pin 0 (PM0) as output   PM0-CLK
	GPIOPinTypeGPIOOutput(GPIO_PORTM_BASE, GPIO_PIN_0);

    // GPIO I2C used by the supplied DAC6571.c: PL0-SDA, PL1-SCL.
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOL);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOL)){};
    GPIOPinTypeGPIOOutput(SDA_PIN_BASE, SDA_PIN);
    GPIOPinTypeGPIOOutput(SCL_PIN_BASE, SCL_PIN);
    GPIOPinWrite(SDA_PIN_BASE, SDA_PIN, SDA_PIN);
    GPIOPinWrite(SCL_PIN_BASE, SCL_PIN, SCL_PIN);
}

//*************************************************************************************
//
// Function:	void ADCInit(void)
// Function:	ADC0 initialization. Select CH0/PE3, CH1/PE2 and CH2/PE1 as ADC0 inputs;
//              use sample sequencer 1, trigger it from Timer0A and enable its interrupt.
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void ADCInit(void)
{
    // enable the ADC0 module
    SysCtlPeripheralEnable(SYSCTL_PERIPH_ADC0);

    // enable Port E
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOE);

    // use CH0/PE3, CH1/PE2 and CH2/PE1 pins as the ADC inputs
    GPIOPinTypeADC(GPIO_PORTE_BASE, GPIO_PIN_3|GPIO_PIN_2|GPIO_PIN_1);

    // use sample sequencer 1, timer-triggered, priority 0
    ADCSequenceConfigure(ADC0_BASE, 1, ADC_TRIGGER_TIMER, 0);

    // enable hardware oversampling (16 samples automatically averaged); combined with
    // the hardware trigger this forms a low-pass filter for the fast switching ripple
    ADCHardwareOversampleConfigure(ADC0_BASE, ADC_OVS_FACTOR);

    // sample sequencer 1, step 0: sample CH0
    ADCSequenceStepConfigure(ADC0_BASE, 1, 0, ADC_CTL_CH0);

    // sample sequencer 1, step 1: sample CH1
    ADCSequenceStepConfigure(ADC0_BASE, 1, 1, ADC_CTL_CH1);

    // sample sequencer 1, step 2:
    // ADC_CTL_CH2 -- sample CH2; ADC_CTL_END -- last step of the sequence;
    // ADC_CTL_IE -- generate an interrupt when the sequence completes
    ADCSequenceStepConfigure( ADC0_BASE, 1, 2,
                              ADC_CTL_CH2 | ADC_CTL_END | ADC_CTL_IE);

    // enable sample sequencer 1
    ADCSequenceEnable(ADC0_BASE, 1);

    // enable the ADC0 sequencer-1 interrupt and its NVIC source
    ADCIntEnable(ADC0_BASE, 1);
    IntEnable(INT_ADC0SS1);

    // clear the interrupt status flag before sampling
    ADCIntClear(ADC0_BASE, 1);
}

//*************************************************************************************
//
// Function:	void TimerADCInit(void)
// Function:	Configure Timer0A as a 1 kHz periodic timer whose output triggers ADC0
//              sample sequencer 1 asynchronously (no CPU involvement).
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void TimerADCInit(void)
{
    // enable Timer0
    SysCtlPeripheralEnable(SYSCTL_PERIPH_TIMER0);
    while(!SysCtlPeripheralReady(SYSCTL_PERIPH_TIMER0)){};

    // configure Timer0A as a split, periodic, down-counting timer
    TimerConfigure(TIMER0_BASE, TIMER_CFG_SPLIT_PAIR | TIMER_CFG_A_PERIODIC);

    // set the reload value to produce ADC_TRIGGER_HZ (1 kHz)
    TimerLoadSet(TIMER0_BASE, TIMER_A, (ui32SysClock / ADC_TRIGGER_HZ) - 1);

    // enable the Timer0A ADC trigger output
    TimerControlTrigger(TIMER0_BASE, TIMER_A, true);

    // start Timer0A; it now continuously triggers ADC sampling
    TimerEnable(TIMER0_BASE, TIMER_A);
}

//*************************************************************************************
//
// Function:	uint32_t RawToMilliVolts(uint32_t raw)
// Function:	Convert an ADC raw value [0-4095] to millivolts [0-3300].
//              Phase 2/3 calibration can insert a k*x+b linear correction here.
// Parameters:	raw   ADC raw sample value
// Returns:		millivolt value
//
//*************************************************************************************
uint32_t RawToMilliVolts(uint32_t raw)
{
    // mv = raw * 3300 / 4096; add 2048 for rounding; >>12 replaces division by 4096
    return (raw * ADC_CONST_MV + 2048) >> 12;
}

// Apply the CH0 calibration directly to the filtered ADC code.
static uint32_t VoltageToMilliVolts(uint32_t raw)
{
    return (CAL_V_MV_PER_CODE_Q * raw + CAL_V_OFFSET_Q + 32768u) >> 16;
}

//*************************************************************************************
//
// Function:	uint32_t CurrentToMilliAmps(uint32_t raw)
// Function:	Apply the current calibration directly to the CH1/PE2 ADC code.
// Parameters:	raw   CH1 ADC code (0..4095)
// Returns:		output current rounded to the nearest mA
//
//*************************************************************************************
uint32_t CurrentToMilliAmps(uint32_t raw)
{
    uint32_t scaled_ma = CAL_I_MA_PER_CODE_SCALED * raw + CAL_I_OFFSET_MA_SCALED;
    return (scaled_ma + CAL_I_SCALE / 2u) / CAL_I_SCALE;
}

static uint32_t FilterCH0(uint32_t sum, uint32_t count)
{
    static bool initialized = false;
    static int32_t filtered_q = 0;
    int32_t average_q = (int32_t)(sum * CH0_IIR_SCALE / count);

    // Track the running average until the first complete window is available.
    if (!initialized)
    {
        filtered_q = average_q;
        initialized = count == ADC_WINDOW_SIZE;
    }
    else
    {
        // Unity DC gain keeps the mean of the input waveform.
        filtered_q += (average_q - filtered_q) / CH0_IIR_DIVISOR;
    }
    return (uint32_t)(filtered_q + CH0_IIR_SCALE / 2) / CH0_IIR_SCALE;
}

//*************************************************************************************
//
// Function:	void ADC0SS1_Handler(void)
// Function:	ADC0 sample-sequencer-1 ISR (1 kHz); filters the three channels.
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void ADC0SS1_Handler(void)
{
    uint32_t data[8];                 // FIFO depth 8, enough for all pending samples
    int32_t n, i, base;
    uint32_t window_count;

    // clear the ADC0 sequencer-1 interrupt flag
    ADCIntClear(ADC0_BASE, 1);

    // Read the FIFO and discard batches whose channel order cannot be trusted.
    n = ADCSequenceDataGet(ADC0_BASE, 1, data);
    if (ADCSequenceOverflow(ADC0_BASE, 1))
    {
        ADCSequenceOverflowClear(ADC0_BASE, 1);
        return;
    }
    if (n < ADC_NUM_CH || n % ADC_NUM_CH != 0)
        return;

    // Take the most recent complete sequence (CH0/CH1/CH2).
    base = n - ADC_NUM_CH;

    if (g_ui8ADCWinCnt < ADC_WINDOW_SIZE)
        ++g_ui8ADCWinCnt;
    window_count = g_ui8ADCWinCnt;
    for (i = 0; i < ADC_NUM_CH; ++i)
    {
        g_ui32ADCWinSum[i] -= g_ui32ADCWin[i][g_ui8ADCWinIdx];
        g_ui32ADCWin[i][g_ui8ADCWinIdx] = data[base + i];
        g_ui32ADCWinSum[i] += data[base + i];
    }

    g_ui32ADCAvg[0] = FilterCH0(g_ui32ADCWinSum[0], window_count);
    g_ui32ADCAvg[1] = g_ui32ADCWinSum[1] / window_count;
    g_ui32ADCAvg[2] = g_ui32ADCWinSum[2] / window_count;
    g_ui8ADCWinIdx = (g_ui8ADCWinIdx + 1) % ADC_WINDOW_SIZE;
}

//*************************************************************************************
//
// Function:	void SysTickInit(void)
// Function:	Configure the SysTick interrupt.
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void SysTickInit(void)
{
    SysTickPeriodSet(ui32SysClock/SYSTICK_FREQUENCY); // set the tick period (20 ms)
    SysTickEnable();  			// enable SysTick
    SysTickIntEnable();			// enable the SysTick interrupt
}

//*************************************************************************************
//
// Function:	void DevicesInit(void)
// Function:	MCU peripheral initialization: system clock, GPIO, ADC, timer-triggered
//              ADC and SysTick interrupt setup.
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void DevicesInit(void)
{
	// use the external 25 MHz crystal through the PLL, divided to 20 MHz
	ui32SysClock = SysCtlClockFreqSet((SYSCTL_XTAL_25MHZ |SYSCTL_OSC_MAIN |
	                                   SYSCTL_USE_PLL |SYSCTL_CFG_VCO_480),
	                                   20000000);

  GPIOInit();             // GPIO initialization
  ADCInit();              // ADC initialization
  TimerADCInit();         // Timer0A timer-triggered ADC initialization
  UART_DebugInit(ui32SysClock);   // UART debug output initialization
  SysTickInit();          // SysTick interrupt setup
  IntMasterEnable();	  // enable global interrupts
}

//*************************************************************************************
//
// Function:	void SysTick_Handler(void)
// Function:	SysTick interrupt service routine.
// Parameters:	none
// Returns:		none
//
//*************************************************************************************
void SysTick_Handler(void)       // tick period = 20 ms
{
	// 0.1 s software timer (10 Hz), used for UI refresh / later phase-3 current sharing
	if (++clock100ms >= V_T100ms)
	{
		clock100ms_flag = 1; // when 0.1 s elapses, set the overflow flag
		clock100ms = 0;
	}

    // Keep keypad reads and display writes together on the TM1638 bus.

    ScanKey();
    TM1638_RefreshDIGIandLED(digit, pnt, led);

}

// Convert a current setpoint to a DAC code using the measured open-loop fits.
uint32_t CurrentToDACCode(uint32_t current_ma)
{
    int64_t scaled_code, code;
    int32_t min_code, max_code;

    if (current_ma >= DAC_CAL_HIGH_MIN_MA)
    {
        scaled_code = (int64_t)current_ma * DAC_CAL_HIGH_SLOPE + DAC_CAL_HIGH_OFFSET;
        min_code = DAC_CAL_SPLIT_CODE;
        max_code = DAC_CAL_MAX_CODE;
    }
    else
    {
        scaled_code = (int64_t)current_ma * DAC_CAL_LOW_SLOPE + DAC_CAL_LOW_OFFSET;
        min_code = 0;
        max_code = DAC_CAL_SPLIT_CODE;
    }

    // Round to the nearest code, then stay within the measured segment range.
    code = (scaled_code + DAC_CAL_SCALE / 2) / DAC_CAL_SCALE;
    if (code < min_code)
        return (uint32_t)min_code;
    if (code > max_code)
        return (uint32_t)max_code;
    return (uint32_t)code;
}

// Called every 20 ms; use the key_code/key_cnt pattern from dac_demo.c.
void ScanKey(void)
{
    key_code = TM1638_Readkeyboard();

    if (key_code != 0)
    {
        if (key_cnt < 4) key_cnt++;     // debounce: four 20 ms intervals
        else if (key_cnt == 4)
        {
            switch (key_code)
            {
                case 1:
                    if (current_set_ma < CURRENT_MAX_MA)
                    {
                        current_set_ma += CURRENT_STEP_MA;
                        dac_update_flag = 1;
                        // display_page = 0;
                    }
                    break;
                case 4:
                    if (current_set_ma > CURRENT_MIN_MA)
                    {
                        current_set_ma -= CURRENT_STEP_MA;
                        dac_update_flag = 1;
                        // display_page = 0;
                    }
                    break;
                case 2:
                    display_page = !display_page;
                    break;
                default:
                    break;
            }
            key_cnt = 5;               // a held key acts only once
        }
    }
    else key_cnt = 0;                  // release permits the next press
}
