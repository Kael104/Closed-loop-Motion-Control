#include <xc.h>
#include <stdint.h>
#include <stdlib.h>
#include "remote_monitor.h"   // DP2 C1: USART remote terminal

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
#define SW_CW_PIN       1U // PA01 / Explorer SW3
#define SW_CCW_PIN      0U // PA00 / Explorer SW1
#define SW_CNANO_PIN   23U // PA23 / board pushbutton: active-LOW
#define LED_R_PIN       3U // PA03
#define LED_G_PIN       6U // PA06
#define LED_B_PIN       3U // PB03
#define POT_PIN         2U // PB02: ADC AIN10
#define TRIP_PIN       22U // PB22: nTRIP / EIC EXTINT6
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

#define EVENT_SW1             0x01U
#define EVENT_SW3             0x02U
#define EVENT_CNANO           0x04U

typedef enum { STATE_TRIPPED = 0, STATE_LOCAL = 1 } operating_mode_t;
typedef enum { DIR_STOPPED = 0, DIR_CLOCKWISE = 1, DIR_COUNTERCLOCKWISE = 2 } motor_direction_t;

// INTERRUPT Handlers
void __attribute__((interrupt())) TC0_Handler(void);
void __attribute__((interrupt())) TC1_Handler(void);
void __attribute__((interrupt())) EIC_EXTINT_6_Handler(void);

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

static uint8_t button_debounce_ticks[3] = {0U, 0U, 0U};
static uint8_t nano_press_started_healthy = 0U;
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

    EIC_SEC_REGS->EIC_CTRLA = 0x01U; // software reset
    while (EIC_SEC_REGS->EIC_SYNCBUSY & 0x01U) {}
    EIC_SEC_REGS->EIC_CONFIG0 = (0x02UL << 24); // EXTINT6 FALL
    EIC_SEC_REGS->EIC_DEBOUNCEN &= ~(1UL << 6);
    EIC_SEC_REGS->EIC_INTENSET = (1UL << 6);
    EIC_SEC_REGS->EIC_INTFLAG = (1UL << 6);
    EIC_SEC_REGS->EIC_CTRLA = 0x02U;
    while (EIC_SEC_REGS->EIC_SYNCBUSY & 0x02U) {}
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
    NVIC_SetPriority(EIC_EXTINT_6_IRQn, 0U); // fault is highest priority
    NVIC_SetPriority(TC1_IRQn, 1U);
    NVIC_SetPriority(TC0_IRQn, 0U); // same preemption level as fault; avoid stale STEP toggle
    NVIC_EnableIRQ(EIC_EXTINT_6_IRQn);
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
    
    if (operating_mode == STATE_LOCAL) {
        if (requested_direction == DIR_STOPPED) {
            StatusRGB_Green();
        } else {
            StatusRGB_Red();
        }
    }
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
        ((PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN)) == 0U)) {
        Fault_Latch();
        __enable_irq();
        return;
    }

    if (speed_x10 < MIN_RUNNING_SPEED_X10) {
        Stepper_Stop();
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
        StatusRGB_Red();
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
        uint32_t input_a = PORT_SEC_REGS->GROUP[0].PORT_IN;
        uint32_t release_mask = PA_BIT(SW_CCW_PIN) | PA_BIT(SW_CW_PIN) | PA_BIT(SW_CNANO_PIN);
        if (two_buttons == 0U && !(pressed & EVENT_CNANO) &&
            (input_a & release_mask) == release_mask) direction_input_armed = 1U;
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
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_CNANO_PIN); // Active-LOW: on
    trip_led_on = 1U;
    trip_blink_ticks = 0U;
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
    StatusRGB_Green();
    PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(LED_CNANO_PIN); // Active-LOW: on.
    last_ramp_ms = elapsed_ms;
}

// A2: The nTRIP falling-edge interrupt disables the driver immediately.
void __attribute__((interrupt())) EIC_EXTINT_6_Handler(void) {
    EIC_SEC_REGS->EIC_INTFLAG = (1UL << 6);
    Fault_Latch();
}

// B1/B2: Toggle STEP at the current half-period unless a trip is active.
void __attribute__((interrupt())) TC0_Handler(void) {
    if (TC0_REGS->COUNT16.TC_INTFLAG & 0x10U) {
        TC0_REGS->COUNT16.TC_INTFLAG = 0x10U;

        if ((operating_mode != STATE_LOCAL) || !step_output_active ||
            ((PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN)) == 0U)) {
            PORT_SEC_REGS->GROUP[1].PORT_OUTCLR = PB_BIT(ENABLE_PIN);
            PORT_SEC_REGS->GROUP[0].PORT_OUTCLR = PA_BIT(STEP_PIN);
            if ((PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN)) == 0U) Fault_Latch();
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

    if ((PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN)) == 0U &&
        operating_mode != STATE_TRIPPED) Fault_Latch();

    if (!(PORT_SEC_REGS->GROUP[0].PORT_IN & PA_BIT(SW_CCW_PIN))) raw |= EVENT_SW1;
    if (!(PORT_SEC_REGS->GROUP[0].PORT_IN & PA_BIT(SW_CW_PIN))) raw |= EVENT_SW3;
    if ((PORT_SEC_REGS->GROUP[0].PORT_IN & PA_BIT(SW_CNANO_PIN)) == 0U) raw |= EVENT_CNANO;

    if ((raw & EVENT_CNANO) && !(debounced_button_state & EVENT_CNANO) &&
        button_debounce_ticks[2] == 0U) {
        nano_press_started_healthy =
            (PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN)) ? 1U : 0U;
    }

    if (ButtonDebounce_Update(0U, (raw & EVENT_SW1) != 0U)) edges |= EVENT_SW1;
    if (ButtonDebounce_Update(1U, (raw & EVENT_SW3) != 0U)) edges |= EVENT_SW3;
    if (ButtonDebounce_Update(2U, (raw & EVENT_CNANO) != 0U)) {
        edges |= EVENT_CNANO;
        nano_press_healthy_at_event = nano_press_started_healthy;
    }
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

    st->mode = (operating_mode == STATE_TRIPPED) ? RM_MODE_TRIPPED : RM_MODE_LOCAL;
    st->dir_setpoint = RemoteStatus_Dir(requested_direction);
    st->trip_reason = (operating_mode == STATE_TRIPPED) ? RM_TRIP_EXTERNAL : RM_TRIP_NONE;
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
    Interrupts_Init();

    Fault_Latch();
    if (ENTER_LOCAL_IF_NO_FAULT &&
        (PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN))) {
        LocalMode_Enter(); // A1.1 permitted if nTRIP is de-asserted.
    }
    last_ramp_ms = elapsed_ms;
    __enable_irq();

    while (1) {
        __disable_irq();
        events = pending_button_events;
        pending_button_events = 0U;
        pressed = debounced_button_state;
        nano_healthy_event = nano_press_healthy_at_event;
        __enable_irq();

        if (events & EVENT_CNANO) {
            if (operating_mode == STATE_TRIPPED) {
                if (nano_healthy_event &&
                    (PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN))) {
                    __disable_irq();
                    if ((operating_mode == STATE_TRIPPED) &&
                        (PORT_SEC_REGS->GROUP[1].PORT_IN & PB_BIT(TRIP_PIN))) {
                        LocalMode_Enter();
                    }
                    __enable_irq();
                }
            } else {
                requested_direction = DIR_STOPPED;
                direction_input_armed = 0U; // No restart from held direction button.
            }
        }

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

            // DP2 C3: keep the displayed user setpoint live outside Local mode.
            // Display only -- pot_speed_target_x10 stays 0 here.
            adc = PotADC_Read();
            RemoteStatus_UpdatePot(adc, Potentiometer_TargetSpeed(adc));
        }

        RemoteStatus_Build(&remote_status);
        RemoteMonitor_Poll(elapsed_ms, &remote_status);   // DP2 C1-C3: terminal service
    }
}
//DRV.DIR 0/1
// 2/T = 5000Hz
// fStep = (RPM * 400) / 60 = 900 Hz  - 20 Hz


