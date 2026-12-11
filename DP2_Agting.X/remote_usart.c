/*
 * remote_usart.c
 * EEE 158 DP2 - SERCOM3 USART driver (USB-CDC link through the CNANO debugger)
 * Adapted from the EEE 158 Module 5 USART sample project (SERCOM3, PB08/PB09).
 * Bit positions follow PIC32CM-LS_DFP component/sercom.h.
 *
 * Clock: MP1.c keeps the reset clock tree, so GCLK generator 0 = 4 MHz.
 * All DP1 timer math depends on that, so this driver also uses generator 0.
 */
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "remote_usart.h"

// BAUD = 65536 * (1 - S*f_baud/f_ref) = 65536 * (1 - 16*115200/4e6) = 35337.2 -> 35337
// Actual = 250000 * (65536-35337)/65536 = 115200.04 baud
#define RU_GCLK_HZ      4000000UL
#define RU_BAUD_HZ      115200UL
#define RU_SAMPLES      16UL
#define RU_BAUD_REG     ((uint16_t)(65536UL - (uint32_t)( \
                          ((uint64_t)65536UL * RU_SAMPLES * RU_BAUD_HZ + RU_GCLK_HZ / 2UL) \
                          / RU_GCLK_HZ)))

#define RU_TX_PIN       8U   // PB08 = SERCOM3 PAD[0], function D -> CDC RX
#define RU_RX_PIN       9U   // PB09 = SERCOM3 PAD[1], function D <- CDC TX
#define RU_PMUX_FUNC_D  3U
#define RU_NVIC_PRIO    3U   // lowest: never delays EIC/TC0 (0) or TC1 (1)
#define RU_SERCOM       (&(SERCOM3_REGS->USART_INT))

#define RU_TX_SIZE      REMOTE_USART_TX_SIZE   // powers of two (see remote_usart.h)
#define RU_RX_SIZE      64U
#define RU_TX_MASK      (RU_TX_SIZE - 1U)
#define RU_RX_MASK      (RU_RX_SIZE - 1U)

static volatile uint8_t  tx_buf[RU_TX_SIZE];
static volatile uint16_t tx_head = 0U;   // written only by main loop
static volatile uint16_t tx_tail = 0U;   // written only by DRE ISR
static volatile uint8_t  rx_buf[RU_RX_SIZE];
static volatile uint16_t rx_head = 0U;   // written only by RXC ISR
static volatile uint16_t rx_tail = 0U;   // written only by main loop
static volatile uint16_t rx_error_count = 0U;
static volatile uint16_t rx_overflow_count = 0U;

// C2: TX gate. false = terminal absent -> RemoteUsart_Write() refuses
// everything. Starts false so nothing can be sent after reset.
static volatile bool     tx_allowed = false;    

void RemoteUsart_Init(void)
{
    tx_head = 0U; tx_tail = 0U;
    rx_head = 0U; rx_tail = 0U;
    rx_error_count = 0U; rx_overflow_count = 0U;
    tx_allowed = false;

    // 1. APB clock for SERCOM3 (APBCMASK bit 4; on after reset anyway)
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM3_Msk;

    // 2. GCLK_SERCOM3_CORE (channel 20) <- generator 0 (4 MHz). 0x40 = CHEN, GEN=0
    GCLK_REGS->GCLK_PCHCTRL[SERCOM3_GCLK_ID_CORE] = 0x00000040UL;
    while ((GCLK_REGS->GCLK_PCHCTRL[SERCOM3_GCLK_ID_CORE] & 0x40UL) == 0U) {}

    // 3. Software reset
    RU_SERCOM->SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_SWRST_Msk;
    while (RU_SERCOM->SERCOM_SYNCBUSY & SERCOM_USART_INT_SYNCBUSY_SWRST_Msk) {}

    // 4. Mode first after reset, then the rest of CTRLA (= 0x41100004):
    //    MODE=1 int. clock | SAMPR=0 16x arith | TXPO=0 PAD0 | RXPO=1 PAD1
    //    FORM=1 frame WITH parity | CMODE=0 async | DORD=1 LSB first
    RU_SERCOM->SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_MODE_USART_INT_CLK;
    RU_SERCOM->SERCOM_CTRLA = SERCOM_USART_INT_CTRLA_MODE_USART_INT_CLK
                            | SERCOM_USART_INT_CTRLA_SAMPR_16X_ARITHMETIC
                            | SERCOM_USART_INT_CTRLA_TXPO(0UL)
                            | SERCOM_USART_INT_CTRLA_RXPO(1UL)
                            | SERCOM_USART_INT_CTRLA_FORM_USART_FRAME_WITH_PARITY
                            | SERCOM_USART_INT_CTRLA_DORD_Msk;

    // CTRLB (= 0x00002040): CHSIZE=0 8 bits | SBMODE=1 two stop bits | PMODE=1 odd
    RU_SERCOM->SERCOM_CTRLB = SERCOM_USART_INT_CTRLB_CHSIZE_8_BIT
                            | SERCOM_USART_INT_CTRLB_SBMODE_2_BIT
                            | SERCOM_USART_INT_CTRLB_PMODE_ODD;

    // CTRLC (= 0x08000000): 8-byte FIFOs on; thresholds 0 (DRE: >=1 free, RXC: >=1 byte)
    RU_SERCOM->SERCOM_CTRLC = SERCOM_USART_INT_CTRLC_FIFOEN_Msk;

    // 5. Baud
    RU_SERCOM->SERCOM_BAUD = RU_BAUD_REG;

    // 6. TX + RX enable (CTRLB becomes 0x00032040)
    RU_SERCOM->SERCOM_CTRLB |= SERCOM_USART_INT_CTRLB_TXEN_Msk
                            |  SERCOM_USART_INT_CTRLB_RXEN_Msk;
    while (RU_SERCOM->SERCOM_SYNCBUSY & SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk) {}

    // 7. Pins: TX idles high; RX needs INEN. PMUX[4] = PB09 (hi nibble) | PB08 (lo), both D
    PORT_SEC_REGS->GROUP[1].PORT_OUTSET = (1UL << RU_TX_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_DIRSET = (1UL << RU_TX_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_DIRCLR = (1UL << RU_RX_PIN);
    PORT_SEC_REGS->GROUP[1].PORT_PMUX[RU_TX_PIN >> 1] =
        (uint8_t)((RU_PMUX_FUNC_D << 4) | RU_PMUX_FUNC_D);
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[RU_TX_PIN] = 0x41U; // PMUXEN | DRVSTR
    PORT_SEC_REGS->GROUP[1].PORT_PINCFG[RU_RX_PIN] = 0x03U; // PMUXEN | INEN

    // 8. Only RXC now; DRE is enabled on demand by RemoteUsart_Write()
    RU_SERCOM->SERCOM_INTENCLR = 0xFFU;
    RU_SERCOM->SERCOM_INTENSET = SERCOM_USART_INT_INTFLAG_RXC_Msk;

    // 9. Enable peripheral (TXEN/RXEN resync during enable -> wait on both)
    RU_SERCOM->SERCOM_CTRLA |= SERCOM_USART_INT_CTRLA_ENABLE_Msk;
    while (RU_SERCOM->SERCOM_SYNCBUSY &
           (SERCOM_USART_INT_SYNCBUSY_ENABLE_Msk | SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk)) {}

    // 10. NVIC: SERCOM3_0 = DRE (bit 0), SERCOM3_2 = RXC (bit 2)
    NVIC_SetPriority(SERCOM3_0_IRQn, RU_NVIC_PRIO);
    NVIC_SetPriority(SERCOM3_2_IRQn, RU_NVIC_PRIO);
    NVIC_ClearPendingIRQ(SERCOM3_0_IRQn);
    NVIC_ClearPendingIRQ(SERCOM3_2_IRQn);
    NVIC_EnableIRQ(SERCOM3_0_IRQn);
    NVIC_EnableIRQ(SERCOM3_2_IRQn);
}

uint16_t RemoteUsart_TxFree(void)
{
    uint16_t used = (uint16_t)((tx_head - tx_tail) & RU_TX_MASK);
    return (uint16_t)((RU_TX_SIZE - 1U) - used);
}

bool RemoteUsart_Write(const char *data, uint16_t len)
{
    uint16_t head, i;

    if ((data == 0) || (len == 0U)) return true;
    if (!tx_allowed) return false;                 // C2: terminal absent
    if (len > RemoteUsart_TxFree()) return false;

    head = tx_head;
    for (i = 0U; i < len; i++) {
        tx_buf[head] = (uint8_t)data[i];
        head = (uint16_t)((head + 1U) & RU_TX_MASK);
    }
    tx_head = head;                                         // publish first...
    RU_SERCOM->SERCOM_INTENSET = SERCOM_USART_INT_INTFLAG_DRE_Msk; // ...then kick ISR
    return true;
}

int16_t RemoteUsart_ReadByte(void)
{
    uint16_t tail = rx_tail;
    uint8_t byte;

    if (tail == rx_head) return -1;
    byte = rx_buf[tail];
    rx_tail = (uint16_t)((tail + 1U) & RU_RX_MASK);
    return (int16_t)byte;
}

void RemoteUsart_SetTxAllowed(bool allowed)
{
    if (allowed) {
        tx_allowed = true;
        return;
    }

    tx_allowed = false;

    // Drop everything not yet sent. DRE is masked first, so the ISR cannot
    // touch tx_tail while it is moved here.
    __disable_irq();
    RU_SERCOM->SERCOM_INTENCLR = SERCOM_USART_INT_INTFLAG_DRE_Msk;
    tx_tail = tx_head;
    __enable_irq();

    // Also empty the 8-byte hardware TX FIFO (FIFOCLR is not enable-
    // protected; DS60001615 CTRLB description). Only the character already
    // in the shift register (< 105 us) can still finish.
    RU_SERCOM->SERCOM_CTRLB |= SERCOM_USART_INT_CTRLB_FIFOCLR_TXFIFO;
    while (RU_SERCOM->SERCOM_SYNCBUSY & SERCOM_USART_INT_SYNCBUSY_CTRLB_Msk) {}
}

uint16_t RemoteUsart_RxErrorCount(void)    { return rx_error_count; }
uint16_t RemoteUsart_RxOverflowCount(void) { return rx_overflow_count; }

// DRE: ring -> hardware FIFO; mask DRE when ring is empty
void __attribute__((used, interrupt())) SERCOM3_0_Handler(void)
{
    while (RU_SERCOM->SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_DRE_Msk) {
        uint16_t tail = tx_tail;
        if (tail == tx_head) {
            RU_SERCOM->SERCOM_INTENCLR = SERCOM_USART_INT_INTFLAG_DRE_Msk;
            return;
        }
        RU_SERCOM->SERCOM_DATA = tx_buf[tail];
        tx_tail = (uint16_t)((tail + 1U) & RU_TX_MASK);
    }
}

// RXC: read STATUS before DATA. Parity/framing errors -> byte dropped,
// so a corrupted character can never be mistaken for Ctrl+E.
void __attribute__((used, interrupt())) SERCOM3_2_Handler(void)
{
    while (RU_SERCOM->SERCOM_INTFLAG & SERCOM_USART_INT_INTFLAG_RXC_Msk) {
        uint16_t status = RU_SERCOM->SERCOM_STATUS;
        uint8_t  byte   = (uint8_t)(RU_SERCOM->SERCOM_DATA & 0xFFUL);
        uint16_t errors = status & (SERCOM_USART_INT_STATUS_PERR_Msk |
                                    SERCOM_USART_INT_STATUS_FERR_Msk |
                                    SERCOM_USART_INT_STATUS_BUFOVF_Msk);
        uint16_t next;

        if (errors != 0U) {
            RU_SERCOM->SERCOM_STATUS = errors;              // write-1-to-clear
            if (status & SERCOM_USART_INT_STATUS_BUFOVF_Msk) rx_overflow_count++;
            if (status & (SERCOM_USART_INT_STATUS_PERR_Msk |
                          SERCOM_USART_INT_STATUS_FERR_Msk)) {
                rx_error_count++;
                continue;
            }
        }

        next = (uint16_t)((rx_head + 1U) & RU_RX_MASK);
        if (next != rx_tail) {
            rx_buf[rx_head] = byte;
            rx_head = next;
        } else {
            rx_overflow_count++;
        }
    }
}