#include <xc.h>
#include <stdint.h>
#include <stdlib.h>
#include "remote_monitor.h"   // DP2 C1: USART remote terminal
#include "explorer_io.h"      // DP2 D1: Explorer inputs via I2C (MCP23008)

//Extras 
#define POT_USE_LINEAR_MAP          0U
// IF 0:
// Band 0 - 0 RPM
// Band 1 - 37.5 RPM
// Band 2 - 75 RPM
// Band 3 - 112.5 RPM
// Band 4 - 150 RPM
// Target = (ADC_reading x 1500) / (4095)

#define ENTER_LOCAL_IF_NO_FAULT     1U // Optional A1.1 (+5 points) If no TRIP indicated, then should be LOCAL
#define CLOCKWISE_DIR_HIGH          1U // 1 if clockwise

//Input and Outputs
#define LED_CNANO_PIN  15U // PA15: active-LOW
#define STEP_PIN       20U // PA20
#define DIR_PIN        14U // PA14
#define SW_CW_PIN       1U // PA01: DP1 SW3 input; DP2 = ENCFB.PB (no longer read as a switch)
#define SW_CCW_PIN      0U // PA00: DP1 SW1 input; DP2 = ENCFB.PA (no longer read as a switch)
#define SW_CNANO_PIN   23U // PA23 / board pushbutton: replaced by EXPL.SW2 in DP2 D1
#define LED_R_PIN       3U // PA03
#define LED_G_PIN       6U // PA06
#define LED_B_PIN       3U // PB03
#define POT_PIN         2U // PB02: ADC AIN10
#define TRIP_PIN       22U // PB22: nTRIP / EIC EXTINT6 -> EVSYS -> TC2 capture (DP2)
#define ENABLE_PIN     23U // PB23: enable is active-HIGH

// Shortcuts to generate a bit mask for setting/clearing pins
#define PA_BIT(n) (1UL << (n)) 
#define PB_BIT(n) (1UL << (n))

// Initialization Parameters
#define GCLK0_HZ                4000000UL // 4MHz Clock Freq
#define TIMER_PRESCALER         16UL // To convert 4MHz input to a 250kHz timer tick rate 
#define TIMER_HZ                (GCLK0_HZ / TIMER_PRESCALER) // 250 kHz  --> T_tick = 4us // f_STEP = fTimer/2N
#define TICK_CC0                ((TIMER_HZ / 1000UL) - 1UL) // 1 ms
#define BLINK_HALF_MS           250U // 2 blinks/s, 50% duty
#define BUTTON_DEBOUNCE_MS      15U
#define RAMP_INTERVAL_MS        20U // B2 // RAMP bc speed changes should be SMOOTH 
#define RAMP_INCREMENT_X10      5U  // B2 (5U means 0.5 rpm (represented in tenths)// 0.5 RPM per 20 ms; finer than the B2.3 limit of 1.5RPM every 20 ms 
#define MAX_SPEED_RPM           150U // Enabled by B2.2 // corresponds to 1 kHz equivalent fSTEP
#define MAX_SPEED_X10           (MAX_SPEED_RPM * 10U)
#define MIN_RUNNING_SPEED_X10   30U // Below 3 RPM -> stopped

#define ADC_MAX                4095U // 10 bits ADC Resolution minimum, I used 12 bits instead so the result range is 0 - (2^12 - 1) or 4095
#define POT_HYST_HALF_CODES    13U // This controls how far the ADC reading must move past a band boundary before the program changes the selected band.
// Hysteresis calculation:
// One ADC Count represents 3.3/4095 = 0.806mV
// Upper threshold is 13 and lower is 13 too so separation between the two switching thresholds is approx 26 ADC counts
// V_Hyst = 26 x (0.806mV) = 20.95mV which is more then the required minimum of 16mV

#define POT_BOUNDARY_1          512U
#define POT_BOUNDARY_2         1536U
#define POT_BOUNDARY_3         2560U
#define POT_BOUNDARY_4         3584U

// DP2 D1: event bits keep their DP1 roles, but the sources are now
// Explorer inputs read over I2C (see ExplorerInputs_Poll()).
#define EVENT_SW1             0x01U // LOCAL.CCW = EXPL.JOYSTICK left tilt
#define EVENT_SW3             0x02U // LOCAL.CW  = EXPL.JOYSTICK right tilt
#define EVENT_CNANO           0x04U // EXPL.SW2 (replaces PB_CNANO)
#define EVENT_JPUSH           0x08U // EXPL.JOYSTICK push (D2 Local/Remote)
#define EVENT_LOCAL_INPUTS    (EVENT_SW1 | EVENT_SW3 | EVENT_CNANO)

// ===== DP2 A2 (amended): DRV.nTRIP is a 67 %-duty, 3.74 kHz square wave =====
// Inactive (healthy) only if BOTH T_high and T_low are within +/-5 % of
// nominal. TC2 measures them in hardware (PPW capture, 0.25 us resolution).
//   T     = 1 / 3740 Hz      = 267.38 us = 1069.5 counts @ 4 MHz
//   T_high = 0.67 T          = 179.14 us =  716.6 counts -> [681, 752]
//   T_low  = 0.33 T          =  88.24 us =  352.9 counts -> [336, 370]
#define NTRIP_TC_HZ             4000000UL
#define NTRIP_FREQ_HZ           3740UL
#define NTRIP_DUTY_PCT          67UL
#define NTRIP_TOL_PCT           5UL
#define NTRIP_HIGH_NOM_X10      ((NTRIP_TC_HZ * 10UL * NTRIP_DUTY_PCT + NTRIP_FREQ_HZ * 50UL) / (NTRIP_FREQ_HZ * 100UL))
#define NTRIP_LOW_NOM_X10       ((NTRIP_TC_HZ * 10UL * (100UL - NTRIP_DUTY_PCT) + NTRIP_FREQ_HZ * 50UL) / (NTRIP_FREQ_HZ * 100UL))
#define NTRIP_WIN_MIN(nom_x10)  (((nom_x10) * (100UL - NTRIP_TOL_PCT) + 999UL) / 1000UL)  // ceil
#define NTRIP_WIN_MAX(nom_x10)  (((nom_x10) * (100UL + NTRIP_TOL_PCT)) / 1000UL)          // floor
#define NTRIP_HIGH_MIN          NTRIP_WIN_MIN(NTRIP_HIGH_NOM_X10)
#define NTRIP_HIGH_MAX          NTRIP_WIN_MAX(NTRIP_HIGH_NOM_X10)
#define NTRIP_LOW_MIN           NTRIP_WIN_MIN(NTRIP_LOW_NOM_X10)
#define NTRIP_LOW_MAX           NTRIP_WIN_MAX(NTRIP_LOW_NOM_X10)
#define NTRIP_BAD_TO_TRIP       3U   // consecutive bad periods -> active (~0.8 ms, ignores 1-2 glitches)
#define NTRIP_GOOD_TO_CLEAR     8U   // consecutive good periods -> inactive (~2.1 ms)
#define NTRIP_STARTUP_MS        10U  // A1.1: time allowed to qualify nTRIP after reset
#define NTRIP_EVSYS_CH          0U   // EVSYS channel EIC EXTINT6 -> TC2
#define NTRIP_EVGEN_EXTINT6     23U  // EVSYS generator: EIC EXTINT0..15 = 17..32 (DS60001615)
#define NTRIP_EVUSER_TC2        17U  // EVSYS user: TC2 EVU (DS60001615 Table 32-5)

#define EXPL_POLL_MS            5U   // D1: I2C sample period (debounce = 15 ms of stable samples)
#define EXPL_RETRY_MS         250U   // D1: back-off after an I2C failure

typedef enum { STATE_TRIPPED = 0, STATE_LOCAL = 1, STATE_REMOTE = 2 } operating_mode_t; // D2: Remote
typedef enum { DIR_STOPPED = 0, DIR_CLOCKWISE = 1, DIR_COUNTERCLOCKWISE = 2 } motor_direction_t;

// INTERRUPT Handlers
void __attribute__((interrupt())) TC0_Handler(void);
void __attribute__((interrupt())) TC1_Handler(void);
void __attribute__((interrupt())) TC2_Handler(void);  // DP2: nTRIP T_high/T_low capture

// LOGIC and INIT FUNCTIONS
static void BoardPins_Init(void);
static void FaultInput_Init(void);
static void PotADC_Init(void);
static uint16_t PotADC_Read(void);
static void StepTimer_Init(void);
static void SystemTick_Init(void);
static void Interrupts_Init(void);
static uint8_t ButtonDebounce_Update(uint8_t index, uint8_t raw_pressed);
static void StatusRGB_Off(void);
static void StatusRGB_Red(void);
static void StatusRGB_Green(void);
static void Stepper_Stop(void);
static void Stepper_StopPulses(uint8_t keep_enabled);
static void StatusRGB_Blue(void);
static void StatusRGB_Service1ms(void);
static void Fault_Latch(void);
static void Stepper_SetDirection(motor_direction_t direction);
static void Stepper_ApplySpeed(uint16_t speed_x10);
static uint16_t SpeedToHalfPeriodCounts(uint16_t speed_x10);
static uint16_t Potentiometer_TargetSpeed(uint16_t adc);
static uint8_t Potentiometer_UpdateBand(uint16_t adc, uint8_t old_band);
static void LocalMode_Enter(void);
static void DirectionButtons_Update(uint8_t pressed, uint8_t events);
static void SpeedRamp_Update(void);

// Global Variables
static volatile operating_mode_t operating_mode = STATE_TRIPPED;
static volatile uint8_t step_output_active = 0U;
static volatile uint16_t pending_half_period = 0U;
static volatile uint32_t elapsed_ms = 0U;
static volatile uint8_t pending_button_events = 0U;
static volatile uint8_t debounced_button_state = 0U;
static volatile uint8_t nano_press_healthy_at_event = 0U;
static volatile uint8_t direction_input_armed = 0U;

static volatile motor_direction_t requested_direction = DIR_STOPPED;
static volatile motor_direction_t active_direction = DIR_STOPPED;
static volatile uint16_t ramped_speed_x10 = 0U;
static volatile uint16_t pot_speed_target_x10 = 0U;
static uint8_t potentiometer_band = 0U;
#if POT_USE_LINEAR_MAP
static uint16_t accepted_adc = 0U; // analog-value hysteresis
#endif
static uint32_t last_ramp_ms = 0U;

static uint8_t button_debounce_ticks[4] = {0U, 0U, 0U, 0U};

// DP2 D1: debounced in TC1 exactly like the DP1 pins were; written by the
// main loop from the I2C expander (EVENT_* bits, 1 = pressed).
static volatile uint8_t expl_raw_inputs = 0U;
static uint8_t  expl_ok = 0U;           // last I2C read succeeded
static uint8_t  expl_pressed_raw = 0U;  // EXPL_GP_* bits (terminal debug row)
static uint32_t expl_next_poll_ms = 0U;

// DP2 D2: LED_RGB table needs to know whether the terminal is present
static volatile uint8_t remote_terminal_present = 0U;
static uint16_t rgb_phase_ms = 0U;
static uint8_t nano_press_started_healthy = 0U;

// DP2 A2: nTRIP qualification (written only by TC2_Handler)
static volatile uint8_t  ntrip_healthy = 0U;     // 1 = inactive (both widths in tolerance)
static volatile uint8_t  ntrip_good_count = 0U;
static volatile uint8_t  ntrip_bad_count = 0U;
static volatile uint8_t  ntrip_signal_seen = 0U; // 0 = no edges (counter overflowed)
static volatile uint16_t ntrip_last_high = 0U;   // counts @ 4 MHz
static volatile uint16_t ntrip_last_low = 0U;
static uint16_t trip_blink_ticks = 0U;
static uint8_t trip_led_on = 1U;


// A1/A3/B1/B3: Set safe output levels and configure the board pins
static void BoardPins_Init(void) {
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN) | PA_BIT(DIR_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN); //A1
    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = PA_BIT(STEP_PIN) | PA_BIT(DIR_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = PB_BIT(ENABLE_PIN);

    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = PA_BIT(LED_CNANO_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(LED_CNANO_PIN);
    
    StatusRGB_Off();
    PORT_SEC_REGS->GROUP[0].PORT_DIRSET = PA_BIT(LED_R_PIN) | PA_BIT(LED_G_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = PB_BIT(LED_B_PIN);

    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(SW_CCW_PIN) | PA_BIT(SW_CW_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PA_BIT(SW_CCW_PIN) | PA_BIT(SW_CW_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[SW_CCW_PIN] = 0x06U;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[SW_CW_PIN] = 0x06U;

    PORT_SEC_REGS->GROUP[0].PORT_DIRCLR = PA_BIT(SW_CNANO_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(SW_CNANO_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[SW_CNANO_PIN] = 0x06U;

    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = PB_BIT(TRIP_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[TRIP_PIN] = 0x02U;

    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = PB_BIT(POT_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[POT_PIN] = 0x01U;
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] =
        (PORT_SEC_REGS->GROUP[1].PORT_PMUX[1] & 0xF0U) | 0x01U;
}

// A3/B1: Turn off the Explorer RGB status LED.
static void StatusRGB_Off(void) {
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_R_PIN) | PA_BIT(LED_G_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(LED_B_PIN);
}

// B1: Red indicates that the motor is enabled and running.
static void StatusRGB_Red(void) {
    StatusRGB_Off();
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(LED_R_PIN);
}

// B1: Green indicates Local mode with the motor stopped.
static void StatusRGB_Green(void) {
    StatusRGB_Off();
    PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(LED_G_PIN);
}

// D2: Blue (Remote mode, terminal absent - blinks at 1 Hz).
static void StatusRGB_Blue(void) {
    StatusRGB_Off();
    PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PB_BIT(LED_B_PIN);
}

// DP2 D2 amended B1 LED table, evaluated every 1 ms from TC1.
// Two-colour states alternate the two LEDs every 1 ms (50 % each), so the
// composite brightness is similar to one colour at 100 % (footnote 6).
//   Tripped                     -> off (A3.2)
//   EN=1, STEP pulsing          -> red
//   EN=1, zero speed            -> 750 ms red, 250 ms yellow
//   EN=0, Local                 -> green
//   EN=0, Remote, terminal      -> cyan
//   EN=0, Remote, no terminal   -> blue, 1 Hz blink
static void StatusRGB_Service1ms(void) {
    uint8_t alt;

    if (++rgb_phase_ms >= 1000U) rgb_phase_ms = 0U;
    alt = (uint8_t)(rgb_phase_ms & 1U);

    if (operating_mode == STATE_TRIPPED) {
        StatusRGB_Off();
    } else if (PORT_SEC_REGS->GROUP[1].PORT_OUT & PB_BIT(ENABLE_PIN)) {
        if (step_output_active || (rgb_phase_ms < 750U) || alt) {
            StatusRGB_Red();
        } else {
            StatusRGB_Green();               // red/green alternating = yellow
        }
    } else if (operating_mode == STATE_LOCAL) {
        StatusRGB_Green();
    } else if (remote_terminal_present) {
        if (alt) StatusRGB_Green(); else StatusRGB_Blue();   // cyan
    } else {
        if (rgb_phase_ms < 500U) StatusRGB_Blue(); else StatusRGB_Off();
    }
}

// B1/B2: Configure TC0 to generate the STEP square wave
static void StepTimer_Init(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC0_Msk;
    GCLK_REGS->GCLK_PCHCTRL[23] = 0x00000040UL;
    while (!(GCLK_REGS->GCLK_PCHCTRL[23] & 0x40UL)) {}

    TC0_REGS->COUNT16.TC_CTRLA = 0x01U;
    while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x01U) {}
    TC0_REGS->COUNT16.TC_CTRLA = 0x00000410UL; // DIV16, COUNT16
    TC0_REGS->COUNT16.TC_WAVE = 0x01U; // MFRQ (CC0=TOP).
    TC0_REGS->COUNT16.TC_CC[0] = 124U; // Startup placeholder: 1000 Hz.
    while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x40U) {}
    TC0_REGS->COUNT16.TC_INTFLAG = 0x10U;
    TC0_REGS->COUNT16.TC_INTENSET = 0x10U;
}

// A3/A4/B2: TC1 supplies the 1 ms time base for blinking, buttons, and ramping
static void SystemTick_Init(void) {
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC1_Msk;
    GCLK_REGS->GCLK_PCHCTRL[23] = 0x00000040UL;
    while (!(GCLK_REGS->GCLK_PCHCTRL[23] & 0x40UL)) {}

    TC1_REGS->COUNT16.TC_CTRLA = 0x01U;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & 0x01U) {}
    TC1_REGS->COUNT16.TC_CTRLA = 0x00000410UL; // DIV16
    TC1_REGS->COUNT16.TC_WAVE = 0x01U; // MFRQ
    TC1_REGS->COUNT16.TC_CC[0] = (uint16_t)TICK_CC0;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & 0x40U) {}
    TC1_REGS->COUNT16.TC_INTFLAG = 0x10U;
    TC1_REGS->COUNT16.TC_INTENSET = 0x10U;
    TC1_REGS->COUNT16.TC_CTRLA |= 0x02U;
    while (TC1_REGS->COUNT16.TC_SYNCBUSY & 0x02U) {}
}

// A2: Configure nTRIP so a falling edge immediately requests a trip.
static void FaultInput_Init(void) {
    MCLK_REGS->MCLK_APBAMASK |= MCLK_APBAMASK_EIC_Msk;
    GCLK_REGS->GCLK_PCHCTRL[4] = 0x00000040UL;
    while (!(GCLK_REGS->GCLK_PCHCTRL[4] & 0x40UL)) {}

    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[TRIP_PIN] = 0x03U;
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[TRIP_PIN / 2U] =
        (PORT_SEC_REGS->GROUP[1].PORT_PMUX[TRIP_PIN / 2U] & 0xF0U);

    // DP2 A2: EXTINT6 now only produces an EVENT that follows the pin level
    // (SENSE6 = HIGH, FILTEN6 = 1). No EIC interrupt: a 3.74 kHz input would
    // otherwise fire it thousands of times per second.
    EIC_SEC_REGS->EIC_CTRLA = 0x01U; // software reset
    while (EIC_SEC_REGS->EIC_SYNCBUSY & 0x01U) {}
    EIC_SEC_REGS->EIC_CONFIG0 = (0x0CUL << 24); // EXTINT6: SENSE=HIGH (0x4) | FILTEN (0x8)
    EIC_SEC_REGS->EIC_DEBOUNCEN &= ~(1UL << 6);
    EIC_SEC_REGS->EIC_EVCTRL = (1UL << 6);      // EXTINTEO6
    EIC_SEC_REGS->EIC_INTENCLR = (1UL << 6);
    EIC_SEC_REGS->EIC_INTFLAG = (1UL << 6);
    EIC_SEC_REGS->EIC_CTRLA = 0x02U;
    while (EIC_SEC_REGS->EIC_SYNCBUSY & 0x02U) {}

    // EVSYS: EIC EXTINT6 -> TC2 EVU. PPW capture needs the ASYNCHRONOUS path.
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_EVSYS_Msk;
    EVSYS_SEC_REGS->CHANNEL[NTRIP_EVSYS_CH].EVSYS_CHANNEL =
        EVSYS_CHANNEL_EVGEN(NTRIP_EVGEN_EXTINT6) | EVSYS_CHANNEL_PATH_ASYNCHRONOUS;
    EVSYS_SEC_REGS->EVSYS_USER[NTRIP_EVUSER_TC2] = (uint8_t)(NTRIP_EVSYS_CH + 1U);

    // TC2: 16-bit, GCLK0 (4 MHz) /1 -> 0.25 us per count. EVACT = PPW:
    // counter restarts on each rising edge, CC0 = period, CC1 = high time.
    // No rising edge for 65536 counts (16.4 ms) -> OVF -> nTRIP active.
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_TC2_Msk;
    GCLK_REGS->GCLK_PCHCTRL[TC2_GCLK_ID] = 0x00000040UL;
    while (!(GCLK_REGS->GCLK_PCHCTRL[TC2_GCLK_ID] & 0x40UL)) {}

    TC2_REGS->COUNT16.TC_CTRLA = TC_CTRLA_SWRST_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_SWRST_Msk) {}
    TC2_REGS->COUNT16.TC_CTRLA = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_PRESCALER_DIV1 |
                                 TC_CTRLA_CAPTEN0_Msk | TC_CTRLA_CAPTEN1_Msk;
    TC2_REGS->COUNT16.TC_EVCTRL = TC_EVCTRL_TCEI_Msk | TC_EVCTRL_EVACT_PPW;
    TC2_REGS->COUNT16.TC_INTFLAG = 0xFFU;
    TC2_REGS->COUNT16.TC_INTENSET = TC_INTENSET_MC0_Msk | TC_INTENSET_OVF_Msk;
    TC2_REGS->COUNT16.TC_CTRLA |= TC_CTRLA_ENABLE_Msk;
    while (TC2_REGS->COUNT16.TC_SYNCBUSY & TC_SYNCBUSY_ENABLE_Msk) {}

    ntrip_healthy = 0U;   // must be proven healthy first
}

// B3: Configure the potentiometer ADC with AVDD as the reference.
static void PotADC_Init(void) {
    uint32_t calib;

    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_ADC_Msk;
    GCLK_REGS->GCLK_PCHCTRL[28] = 0x00000040UL;
    while (!(GCLK_REGS->GCLK_PCHCTRL[28] & 0x40UL)) {}

    ADC_REGS->ADC_CTRLA = 0x01U;
    while (ADC_REGS->ADC_SYNCBUSY & 0x01U) {}

    calib = *(volatile uint32_t *)0x00806020UL;
    ADC_REGS->ADC_CALIB = ((calib & 0x07U) << 8) | ((calib >> 3) & 0x07U);

    ADC_REGS->ADC_REFCTRL = 0x05U; // AVDD directly, no divider
    ADC_REGS->ADC_CTRLB = 0x00U; // GCLK_ADC/2
    ADC_REGS->ADC_CTRLC = 0x00U; // RESSEL=0: 12-bit, single-ended
    while (ADC_REGS->ADC_SYNCBUSY & (1UL << 3)) {} // CTRLC
    ADC_REGS->ADC_SAMPCTRL = 31U;
    while (ADC_REGS->ADC_SYNCBUSY & (1UL << 5)) {} // SAMPCTRL
    ADC_REGS->ADC_INPUTCTRL = (0x18U << 8) | 0x0AU; // AVSS; AIN10 PB02
    while (ADC_REGS->ADC_SYNCBUSY & (1UL << 2)) {}
    ADC_REGS->ADC_CTRLA |= 0x02U;
    while (ADC_REGS->ADC_SYNCBUSY & 0x02U) {}
}

// B3: Take one ADC sample from the potentiometer.
static uint16_t PotADC_Read(void) {
    ADC_REGS->ADC_INTFLAG = 0x01U; // Clear old RESRDY.
    ADC_REGS->ADC_SWTRIG = 0x02U;
    while (ADC_REGS->ADC_SYNCBUSY & (1UL << 10)) {}
    while (!(ADC_REGS->ADC_INTFLAG & 0x01U)) {}
    return (uint16_t)(ADC_REGS->ADC_RESULT & ADC_MAX);
}

// A2/B1/B2: Enable the fault and timer interrupts.
static void Interrupts_Init(void) {
    __DMB(); //PRIORITIZATION ng interrupts same prio yung Fault and TC0
    NVIC_SetPriority(TC2_IRQn, 0U); // DP2: nTRIP capture, fault is highest priority
    NVIC_SetPriority(TC1_IRQn, 1U);
    NVIC_SetPriority(TC0_IRQn, 0U); // same preemption level as fault; avoid stale STEP toggle
    NVIC_DisableIRQ(EIC_EXTINT_6_IRQn); // DP2: EXTINT6 is event-only now
    NVIC_EnableIRQ(TC2_IRQn);
    NVIC_EnableIRQ(TC1_IRQn);
    NVIC_EnableIRQ(TC0_IRQn);
}

// A4/B1: Reject short button transitions and report a new press once stable.
static uint8_t ButtonDebounce_Update(uint8_t index, uint8_t raw_pressed) {
    uint8_t mask = (uint8_t)(1U << index);
    uint8_t stable = (debounced_button_state & mask) != 0U;

    if (raw_pressed == stable) {
        button_debounce_ticks[index] = 0U;
    } else {
        if (++button_debounce_ticks[index] >= BUTTON_DEBOUNCE_MS) {
            button_debounce_ticks[index] = 0U;
            if (raw_pressed) {
                debounced_button_state |= mask;
                return 1U; // New debounced PRESS event.
            }
            debounced_button_state &= (uint8_t)~mask;
        }
    }
    return 0U;
}

// B1/B2: Convert RPM x10 into TC0 half-period timer counts.
static uint16_t SpeedToHalfPeriodCounts(uint16_t speed_x10) {
    if (speed_x10 == 0U) return 0U;
    uint32_t counts = (375000UL + speed_x10) / ((uint32_t)speed_x10 * 2UL);
    if (counts < 2U) counts = 2U;
    return (uint16_t)counts; //RETURNS 0 when requested speed is 0 because it means motor should not continue generating STEP pulses
}

// A1/A3/A6/B1: Stop STEP and disable the driver immediately.
static void Stepper_Stop(void) {
    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN);
    step_output_active = 0U;
    pending_half_period = 0U;
    TC0_REGS->COUNT16.TC_CTRLA &= ~0x02UL;
    while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x02U) {}
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
    // DP2 D2: LED_RGB is now driven only by StatusRGB_Service1ms()
}

// DP2 D2 (amended B1 table, "Zero-speed" row): stop STEP pulses but keep
// DRV.EN = 1 while a direction is still commanded. EN is never pulsed low.
static void Stepper_StopPulses(uint8_t keep_enabled) {
    if (!keep_enabled) PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN);
    step_output_active = 0U;
    pending_half_period = 0U;
    TC0_REGS->COUNT16.TC_CTRLA &= ~0x02UL;
    while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x02U) {}
    // A TC0 overflow that was already pending would otherwise run after this
    // and, seeing step_output_active == 0, drive EN low.
    TC0_REGS->COUNT16.TC_INTFLAG = 0x10U;
    NVIC_ClearPendingIRQ(TC0_IRQn);
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
    if (keep_enabled) PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PB_BIT(ENABLE_PIN);
}

// B1/B4: Set the direction pin before starting steps in the new direction.
static void Stepper_SetDirection(motor_direction_t direction) {
    uint8_t cw_high = CLOCKWISE_DIR_HIGH ? 1U : 0U;
    uint8_t want_high = (direction == DIR_CLOCKWISE) ? cw_high : !cw_high;
    if (want_high) {
        PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(DIR_PIN);
    } else {
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(DIR_PIN);
    }
}

// A2/B1/B2: Apply the ramped speed, while checking the trip input.
static void Stepper_ApplySpeed(uint16_t speed_x10) {
    uint16_t half_counts;

    __disable_irq();
    if ((operating_mode != STATE_LOCAL) ||
        ((ntrip_healthy) == 0U)) {
        Fault_Latch();
        __enable_irq();
        return;
    }

    if (speed_x10 < MIN_RUNNING_SPEED_X10) {
        Stepper_StopPulses(requested_direction != DIR_STOPPED); // D2 zero-speed: EN stays 1
    } else {
        half_counts = SpeedToHalfPeriodCounts(speed_x10);
        if (!step_output_active) {
            PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
            while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x02U) {}
            TC0_REGS->COUNT16.TC_CC[0] = half_counts - 1U; // To take into account it starts from 0
            while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x40U) {}
            TC0_REGS->COUNT16.TC_COUNT = 0U;
            while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x10U) {}
            TC0_REGS->COUNT16.TC_INTFLAG = 0x10U;
            pending_half_period = half_counts;
            step_output_active = 1U;
            PORT_SEC_REGS->GROUP[1].PORT_OUTSET = PB_BIT(ENABLE_PIN);
            TC0_REGS->COUNT16.TC_CTRLA |= 0x02U;
        } else {
            pending_half_period = half_counts;
        }
    }
    __enable_irq();
}

// B3: Apply hysteresis so small ADC fluctuations do not change the selected band
static uint8_t Potentiometer_UpdateBand(uint16_t adc, uint8_t band) {
    static const uint16_t boundary[4] = {
        POT_BOUNDARY_1, POT_BOUNDARY_2, POT_BOUNDARY_3, POT_BOUNDARY_4
    };

    while (band < 4U && adc >= boundary[band] + POT_HYST_HALF_CODES) ++band;
    while (band > 0U && adc + POT_HYST_HALF_CODES < boundary[band - 1U]) --band;
    return band;
}

// B3: Map the ADC reading to the requested speed
static uint16_t Potentiometer_TargetSpeed(uint16_t adc) {
#if POT_USE_LINEAR_MAP
    if (adc >= accepted_adc + 26U || adc + 26U <= accepted_adc) accepted_adc = adc;
    return (uint16_t)(((uint32_t)accepted_adc * MAX_SPEED_X10 + ADC_MAX / 2U) / ADC_MAX);
#else
    potentiometer_band = Potentiometer_UpdateBand(adc, potentiometer_band);
    return (uint16_t)(((uint32_t)potentiometer_band * MAX_SPEED_X10) / 4UL);
#endif
}

// B2/B4: Move the commanded speed gradually and handle direction changes at standstill
static void SpeedRamp_Update(void) {
    uint16_t goal = 0U;
    uint16_t next;
    motor_direction_t command;

    if (operating_mode != STATE_LOCAL) return;
    command = requested_direction;

    if (active_direction != command) {
        if (ramped_speed_x10 == 0U) {
            active_direction = command;
            if (active_direction != DIR_STOPPED) Stepper_SetDirection(active_direction);
        }
    }
    if (active_direction != DIR_STOPPED && active_direction == command) goal = pot_speed_target_x10;

    next = ramped_speed_x10;
    if (next < goal) {
        uint16_t difference = goal - next;
        next += (difference > RAMP_INCREMENT_X10) ? RAMP_INCREMENT_X10 : difference;
    } else if (next > goal) {
        uint16_t difference = next - goal;
        next -= (difference > RAMP_INCREMENT_X10) ? RAMP_INCREMENT_X10 : difference;
    }
    ramped_speed_x10 = next;
    Stepper_ApplySpeed(next);

    if (next == 0U && command != active_direction) {
        active_direction = command;
        if (active_direction != DIR_STOPPED) Stepper_SetDirection(active_direction);
    }
}

// B1/B4: Apply the interlocked SW1/SW3 direction commands
static void DirectionButtons_Update(uint8_t pressed, uint8_t events) {
    uint8_t two_buttons;

    if (operating_mode != STATE_LOCAL) return;
    two_buttons = pressed & (EVENT_SW1 | EVENT_SW3);

    if (!direction_input_armed) {
        // DP2 D1: "all released" now comes from the Explorer (I2C) raw state
        if (two_buttons == 0U && !(pressed & EVENT_CNANO) &&
            (expl_raw_inputs & EVENT_LOCAL_INPUTS) == 0U) direction_input_armed = 1U;
        return;
    }

    if (pressed & EVENT_CNANO) return;

    if (requested_direction == DIR_STOPPED) {
        if (two_buttons == EVENT_SW3) {
            requested_direction = DIR_CLOCKWISE;
        } else if (two_buttons == EVENT_SW1) {
            requested_direction = DIR_COUNTERCLOCKWISE;
        }
    } else {
        if (two_buttons == EVENT_SW3 && (events & EVENT_SW3)) {
            requested_direction = DIR_CLOCKWISE;
        } else if (two_buttons == EVENT_SW1 && (events & EVENT_SW1)) {
            requested_direction = DIR_COUNTERCLOCKWISE;
        }
    }
}

// A2/A3/A6: Force Tripped mode and clear all motor commands without ramping down.
static void Fault_Latch(void) {
    uint8_t was_tripped = (operating_mode == STATE_TRIPPED) ? 1U : 0U;

    PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN);
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
    step_output_active = 0U;
    pending_half_period = 0U;
    TC0_REGS->COUNT16.TC_CTRLA &= ~0x02UL;
    
    // Update yung system parameters
    operating_mode = STATE_TRIPPED; 
    requested_direction = DIR_STOPPED;  
    active_direction = DIR_STOPPED;
    ramped_speed_x10 = 0U;
    pot_speed_target_x10 = 0U;
    pending_button_events = 0U; // Ignore ON presses
    direction_input_armed = 0U;
    StatusRGB_Off();
    // DP2: restart the A3 blink only when ENTERING Tripped; repeated trip
    // events while already Tripped must not disturb the 2 Hz blink.
    if (!was_tripped) {
        PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_CNANO_PIN); // Active-LOW: on
        trip_led_on = 1U;
        trip_blink_ticks = 0U;
    }
}

// A4/A6/B1: Enter Local mode stopped; a fresh direction command is required to make the new Local mode start
static void LocalMode_Enter(void) { // Dapat walang command na mareuse from before the trip 
    Stepper_Stop();
    requested_direction = DIR_STOPPED;
    active_direction = DIR_STOPPED;
    ramped_speed_x10 = 0U;
    pot_speed_target_x10 = 0U;
    pending_button_events = 0U;
    direction_input_armed = 0U; // Must see all direction buttons released
    operating_mode = STATE_LOCAL;
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_CNANO_PIN); // Active-LOW: on.
    last_ramp_ms = elapsed_ms;
}

// DP2 A2: qualify DRV.nTRIP from hardware-captured T_high / T_low.
// MC0 fires on each rising edge: CC0 = last period, CC1 = last high time.
// OVF = no rising edge for 16.4 ms (stuck high/low, e.g. 555 held in reset).
void __attribute__((interrupt())) TC2_Handler(void) {
    uint8_t flags = TC2_REGS->COUNT16.TC_INTFLAG;
    uint8_t bad = 0U;

    if (flags & TC_INTFLAG_MC0_Msk) {
        uint16_t period = TC2_REGS->COUNT16.TC_CC[0];
        uint16_t high   = TC2_REGS->COUNT16.TC_CC[1];
        uint16_t low    = (high < period) ? (uint16_t)(period - high) : 0U;

        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_MC0_Msk | TC_INTFLAG_MC1_Msk;
        ntrip_last_high = high;
        ntrip_last_low = low;
        ntrip_signal_seen = 1U;

        if ((high >= NTRIP_HIGH_MIN) && (high <= NTRIP_HIGH_MAX) &&
            (low  >= NTRIP_LOW_MIN)  && (low  <= NTRIP_LOW_MAX)) {
            ntrip_bad_count = 0U;
            if (ntrip_good_count < NTRIP_GOOD_TO_CLEAR) ntrip_good_count++;
            if (ntrip_good_count >= NTRIP_GOOD_TO_CLEAR) ntrip_healthy = 1U;
        } else {
            bad = 1U;
        }
    }
    if (flags & TC_INTFLAG_ERR_Msk) {          // capture overrun: treat as bad
        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_ERR_Msk;
        bad = 1U;
    }
    if (flags & TC_INTFLAG_OVF_Msk) {          // no edges at all: immediately active
        TC2_REGS->COUNT16.TC_INTFLAG = TC_INTFLAG_OVF_Msk;
        ntrip_signal_seen = 0U;
        ntrip_bad_count = NTRIP_BAD_TO_TRIP;
        bad = 1U;
    }

    if (bad) {
        ntrip_good_count = 0U;
        if (ntrip_bad_count < NTRIP_BAD_TO_TRIP) ntrip_bad_count++;
        if (ntrip_bad_count >= NTRIP_BAD_TO_TRIP) {
            ntrip_healthy = 0U;
            if (operating_mode != STATE_TRIPPED) Fault_Latch();
        }
    }
}

// B1/B2: Toggle STEP at the current half-period unless a trip is active.
void __attribute__((interrupt())) TC0_Handler(void) {
    if (TC0_REGS->COUNT16.TC_INTFLAG & 0x10U) {
        TC0_REGS->COUNT16.TC_INTFLAG = 0x10U;

        if ((operating_mode != STATE_LOCAL) || !step_output_active ||
            ((ntrip_healthy) == 0U)) {
            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN);
            PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
            if ((ntrip_healthy) == 0U) Fault_Latch();
            return;
        }

        PORT_SEC_REGS->GROUP[0].PORT_OUTTGL = PA_BIT(STEP_PIN);

        if (pending_half_period != 0U &&
            TC0_REGS->COUNT16.TC_CC[0] != (uint16_t)(pending_half_period - 1U)) {
            TC0_REGS->COUNT16.TC_CC[0] = (uint16_t)(pending_half_period - 1U);
            while (TC0_REGS->COUNT16.TC_SYNCBUSY & 0x40U) {}
        }
    }
}

// A3/A4/B1/B2: Update the 1 ms clock, debounce inputs, and blink the trip LED.
void __attribute__((interrupt())) TC1_Handler(void) {
    uint8_t raw = 0U;
    uint8_t edges = 0U;

    if ((TC1_REGS->COUNT16.TC_INTFLAG & 0x10U) == 0U) return;
    TC1_REGS->COUNT16.TC_INTFLAG = 0x10U;
    elapsed_ms++;

    if ((ntrip_healthy) == 0U &&
        operating_mode != STATE_TRIPPED) Fault_Latch();

    raw = expl_raw_inputs; // DP2 D1: Explorer inputs sampled over I2C by the main loop

    if ((raw & EVENT_CNANO) && !(debounced_button_state & EVENT_CNANO) &&
        button_debounce_ticks[2] == 0U) {
        nano_press_started_healthy =
            (ntrip_healthy) ? 1U : 0U;
    }

    if (ButtonDebounce_Update(0U, (raw & EVENT_SW1) != 0U)) edges |= EVENT_SW1;
    if (ButtonDebounce_Update(1U, (raw & EVENT_SW3) != 0U)) edges |= EVENT_SW3;
    if (ButtonDebounce_Update(2U, (raw & EVENT_CNANO) != 0U)) {
        edges |= EVENT_CNANO;
        nano_press_healthy_at_event = nano_press_started_healthy;
    }
    if (ButtonDebounce_Update(3U, (raw & EVENT_JPUSH) != 0U)) edges |= EVENT_JPUSH;
    pending_button_events |= edges;

    if (operating_mode == STATE_TRIPPED) {
        if (++trip_blink_ticks >= BLINK_HALF_MS) {
            trip_blink_ticks = 0U;
            trip_led_on ^= 1U;
            if (trip_led_on) {
                PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_CNANO_PIN); // Active-LOW: on.
            } else {
                PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(LED_CNANO_PIN); // Active-LOW: off.
            }
        }
    } else {
        PORT_SEC_REGS->GROUP[0].PORT_OUTSET = PA_BIT(LED_CNANO_PIN);
        trip_blink_ticks = 0U;
        trip_led_on = 1U;
    }

    StatusRGB_Service1ms(); // DP2 D2 LED_RGB table
}

// ===== DP2 D1: Explorer inputs over I2C =====
// Samples I/O Expander 2 every EXPL_POLL_MS and maps it onto the DP1 event
// bits. TC1 debounces them (BUTTON_DEBOUNCE_MS of stable input). On any I2C
// failure every input is treated as RELEASED (safe) and retried later.
static void ExplorerInputs_Poll(uint32_t now_ms) {
    uint8_t pressed = 0U;
    uint8_t raw = 0U;

    if ((int32_t)(now_ms - expl_next_poll_ms) < 0) return;

    if (ExplorerIO_ReadPressed(&pressed)) {
        expl_ok = 1U;
        expl_next_poll_ms = now_ms + EXPL_POLL_MS;
        if (pressed & EXPL_GP_J_LEFT)  raw |= EVENT_SW1;   // LOCAL.CCW
        if (pressed & EXPL_GP_J_RIGHT) raw |= EVENT_SW3;   // LOCAL.CW
        if (pressed & EXPL_GP_SW2)     raw |= EVENT_CNANO; // replaces PB_CNANO
        if (pressed & EXPL_GP_J_PUSH)  raw |= EVENT_JPUSH;
    } else {
        expl_ok = 0U;
        pressed = 0U;
        expl_next_poll_ms = now_ms + EXPL_RETRY_MS;
    }
    expl_pressed_raw = pressed;
    expl_raw_inputs = raw;   // single byte write: atomic w.r.t. TC1
}

// ===== DP2 D2: joystick push toggles Local <-> Remote =====
// Effective only if: not Tripped, motor disabled (DRV.EN = 0), and no other
// input (tilts, SW2) is active.
static void ControlMode_TogglePush(uint8_t pressed) {
    uint8_t others = (uint8_t)((pressed | expl_raw_inputs) & EVENT_LOCAL_INPUTS);

    if (others != 0U) return;

    __disable_irq();
    if ((PORT_SEC_REGS->GROUP[1].PORT_OUT & PB_BIT(ENABLE_PIN)) == 0U) {
        if (operating_mode == STATE_LOCAL) {
            requested_direction = DIR_STOPPED;
            active_direction = DIR_STOPPED;
            ramped_speed_x10 = 0U;
            pot_speed_target_x10 = 0U;
            direction_input_armed = 0U;
            operating_mode = STATE_REMOTE;
        } else if (operating_mode == STATE_REMOTE) {
            LocalMode_Enter();   // fresh Local: stopped, inputs must be released first
        }
    }
    __enable_irq();
}

// ===== DP2 C3: terminal status snapshot (read-only view of DP1 state) =====
#define DISPLAY_POT_HYST_CODES  26U  // ~21 mV, same as B3 hysteresis; stops x flickering

static uint16_t display_pot_adc = 0U;
static uint8_t  display_pot_valid = 0U;
static uint16_t display_fx_x10 = 0U;  // f(x) as RPM x10
static rm_status_t remote_status;

// C3.4: remember the pot reading (x) and the speed it maps to (f(x)).
static void RemoteStatus_UpdatePot(uint16_t adc, uint16_t fx_speed_x10) {
    if (!display_pot_valid ||
        (adc >= display_pot_adc + DISPLAY_POT_HYST_CODES) ||
        (adc + DISPLAY_POT_HYST_CODES <= display_pot_adc)) {
        display_pot_adc = adc;
        display_pot_valid = 1U;
    }
    display_fx_x10 = fx_speed_x10;
}

static rm_dir_t RemoteStatus_Dir(motor_direction_t d) {
    if (d == DIR_CLOCKWISE) return RM_DIR_CW;
    if (d == DIR_COUNTERCLOCKWISE) return RM_DIR_CCW;
    return RM_DIR_OFF;
}

// C3.1-C3.6: copy DP1 state into the snapshot shown by the terminal.
static void RemoteStatus_Build(rm_status_t *st) {
    motor_direction_t act = active_direction;
    uint16_t ramp = ramped_speed_x10;

    operating_mode_t mode = operating_mode;

    st->mode = (mode == STATE_TRIPPED) ? RM_MODE_TRIPPED :
               (mode == STATE_REMOTE)  ? RM_MODE_REMOTE  : RM_MODE_LOCAL;
    st->dir_setpoint = RemoteStatus_Dir(requested_direction);
    st->trip_reason = (mode == STATE_TRIPPED) ? RM_TRIP_EXTERNAL : RM_TRIP_NONE;
    st->user_x_pct = (uint8_t)(((uint32_t)display_pot_adc * 100UL + ADC_MAX / 2U) / ADC_MAX);
    st->user_fx_rpm_x10 = display_fx_x10;
    st->user_fx_pct = (uint8_t)(((uint32_t)display_fx_x10 * 100UL + MAX_SPEED_X10 / 2U) / MAX_SPEED_X10);
    if (act == DIR_COUNTERCLOCKWISE) {
        st->ramped_rpm_x10 = (int16_t)ramp;       // + = CCW (C3.5)
    } else if (act == DIR_CLOCKWISE) {
        st->ramped_rpm_x10 = (int16_t)(-(int16_t)ramp);
    } else {
        st->ramped_rpm_x10 = 0;
    }
    st->actual_dir = step_output_active ? RemoteStatus_Dir(act) : RM_DIR_OFF;
    st->expl_ok = expl_ok;
    st->expl_pressed = expl_pressed_raw;
    // nTRIP debug: counts @ 4 MHz -> 0.1 us units (x 2.5)
    st->ntrip_state = !ntrip_signal_seen ? 0U : (ntrip_healthy ? 2U : 1U);
    st->ntrip_high_x10us = (uint16_t)(((uint32_t)ntrip_last_high * 5UL) / 2UL);
    st->ntrip_low_x10us  = (uint16_t)(((uint32_t)ntrip_last_low * 5UL) / 2UL);
}

// Main loop: initialize safely, then process button events and speed requests.
int main(void) {
    uint32_t next_ms;
    uint8_t events;
    uint8_t pressed;
    uint8_t nano_healthy_event;
    uint16_t adc;

    __disable_irq();
    BoardPins_Init(); // Preload STOP and DISABLED outputs first.
    StepTimer_Init();
    SystemTick_Init();
    PotADC_Init();
    FaultInput_Init();
    RemoteMonitor_Init();   // DP2 C1: SERCOM3 115200 8-O-2 (IRQs still masked here)
    expl_ok = ExplorerIO_Init() ? 1U : 0U;   // DP2 D1: SERCOM2 I2C + MCP23008 (retried if absent)
    Interrupts_Init();

    Fault_Latch();
    last_ramp_ms = elapsed_ms;
    __enable_irq();

    // DP2 A1.1: nTRIP is a waveform now, so it can only be judged after a
    // few periods have been captured. Wait up to NTRIP_STARTUP_MS (motor is
    // disabled, all outputs safe), then enter Local if it is inactive.
    while ((elapsed_ms < NTRIP_STARTUP_MS) && !ntrip_healthy) {}
    __disable_irq();
    if (ENTER_LOCAL_IF_NO_FAULT && ntrip_healthy && (operating_mode == STATE_TRIPPED)) {
        LocalMode_Enter(); // A1.1 permitted if nTRIP is de-asserted.
    }
    last_ramp_ms = elapsed_ms;
    __enable_irq();

    while (1) {
        ExplorerInputs_Poll(elapsed_ms);   // DP2 D1: I2C sample (bounded time)

        __disable_irq();
        events = pending_button_events;
        pending_button_events = 0U;
        pressed = debounced_button_state;
        nano_healthy_event = nano_press_healthy_at_event;
        __enable_irq();

        if (events & EVENT_CNANO) {
            if (operating_mode == STATE_TRIPPED) {
                if (nano_healthy_event &&
                    (ntrip_healthy)) {
                    __disable_irq();
                    if ((operating_mode == STATE_TRIPPED) &&
                        (ntrip_healthy)) {
                        LocalMode_Enter();
                    }
                    __enable_irq();
                }
            } else if (operating_mode == STATE_LOCAL) {
                requested_direction = DIR_STOPPED;
                direction_input_armed = 0U; // No restart from held direction button.
            }
            // DP2 D3.1: in Remote mode SW2 (a Local-mode signal) has no effect
        }

        if (events & EVENT_JPUSH) ControlMode_TogglePush(pressed);   // DP2 D2

        if (operating_mode == STATE_LOCAL) {
            DirectionButtons_Update(pressed, events);

            adc = PotADC_Read();
            pot_speed_target_x10 = Potentiometer_TargetSpeed(adc);
            RemoteStatus_UpdatePot(adc, pot_speed_target_x10);   // DP2 C3 display

            next_ms = elapsed_ms;
            while ((uint32_t)(next_ms - last_ramp_ms) >= RAMP_INTERVAL_MS) {
                last_ramp_ms += RAMP_INTERVAL_MS;
                SpeedRamp_Update();
                if (operating_mode != STATE_LOCAL) break;
            }
        } else {
            requested_direction = DIR_STOPPED;
            active_direction = DIR_STOPPED;
            ramped_speed_x10 = 0U;
            pot_speed_target_x10 = 0U;
            last_ramp_ms = elapsed_ms;

            // DP2 C3: keep the displayed user setpoint live while Tripped.
            // Display only -- pot_speed_target_x10 stays 0 here.
            // DP2 D3.1: in Remote mode the potentiometer is ignored entirely.
            if (operating_mode == STATE_TRIPPED) {
                adc = PotADC_Read();
                RemoteStatus_UpdatePot(adc, Potentiometer_TargetSpeed(adc));
            }
        }

        remote_terminal_present = (uint8_t)RemoteMonitor_IsPresent();   // DP2 D2 LED table
        RemoteStatus_Build(&remote_status);
        RemoteMonitor_Poll(elapsed_ms, &remote_status);   // DP2 C1-C3: terminal service
    }
}
//DRV.DIR 0/1
// 2/T = 5000Hz
// fStep = (RPM * 400) / 60 = 900 Hz  - 20 Hz


