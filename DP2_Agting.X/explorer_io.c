/*
 * explorer_io.c
 * EEE 158 DP2 - Curiosity Nano Explorer digital inputs via I2C (Milestone D1)
 *
 * SERCOM2 I2C host initialisation and the polled read/write sequences are
 * adapted from the EEE 158 Module 6 I2C exercise reference project
 * (i2c_master.c). Changes: ~98 kHz SCL instead of ~8 kHz, and much shorter,
 * bounded timeouts so a missing/stuck bus can never stall motor control.
 *
 * MCP23008 registers used: IODIR 0x00, IPOL 0x01, GPINTEN 0x02, IOCON 0x05,
 * GPPU 0x06, GPIO 0x09.
 */
#include <xc.h>
#include <stdint.h>
#include <stdbool.h>
#include "explorer_io.h"

#define EX_ADDR_EXPANDER2   0x24U   // A2:A0 = 100 -> 0x20 | 0x04

#define MCP_IODIR           0x00U
#define MCP_IPOL            0x01U
#define MCP_GPINTEN         0x02U
#define MCP_IOCON           0x05U
#define MCP_GPPU            0x06U
#define MCP_GPIO            0x09U
#define MCP_IOCON_SEQOP     0x20U   // 1 = address pointer does NOT auto-increment

// SCL = f_GCLK / (10 + 2*BAUD + f_GCLK*T_rise)   (DS60001615, BAUDLOW = 0)
//     = 4 MHz / (10 + 30 + 4e6*200 ns) = 4e6 / 40.8 = 98.0 kHz  (<= 100 kHz Sm)
#define EX_I2C_BAUD         15U

// Poll-loop bound. One byte at 98 kHz is ~92 us; 3000 polls is several ms,
// i.e. generous for a healthy bus but short enough not to disturb the
// 20 ms ramp if the Explorer board is absent.
#define EX_I2C_TIMEOUT      3000UL

#define EX_BUSSTATE_IDLE    SERCOM_I2CM_STATUS_BUSSTATE(0x1UL)
#define EX_I2C              (&(SERCOM2_REGS->I2CM))

static bool ex_pointer_at_gpio = false;   // expander address pointer = GPIO?

// ------------------------------------------------------------ low level
static void ex_sync(void)
{
    uint32_t t = 0U;
    while ((EX_I2C->SERCOM_SYNCBUSY != 0U) && (++t < EX_I2C_TIMEOUT)) {}
}

static void ex_abort(void)
{
    // Same recovery as the Module 6 reference: disable/enable, force IDLE.
    EX_I2C->SERCOM_CTRLA &= ~SERCOM_I2CM_CTRLA_ENABLE_Msk;
    ex_sync();
    EX_I2C->SERCOM_CTRLA |= SERCOM_I2CM_CTRLA_ENABLE_Msk;
    ex_sync();
    EX_I2C->SERCOM_STATUS = (uint16_t)EX_BUSSTATE_IDLE;
    ex_sync();
    ex_pointer_at_gpio = false;
}

static void ex_stop(void)
{
    uint32_t t = 0U;
    EX_I2C->SERCOM_CTRLB |= SERCOM_I2CM_CTRLB_CMD(0x3UL);
    while ((EX_I2C->SERCOM_SYNCBUSY & SERCOM_I2CM_SYNCBUSY_SYSOP_Msk) && (++t < EX_I2C_TIMEOUT)) {}
}

static bool ex_wait_idle(void)
{
    uint32_t t = 0U;
    while ((EX_I2C->SERCOM_STATUS & SERCOM_I2CM_STATUS_BUSSTATE_Msk) != EX_BUSSTATE_IDLE) {
        if (++t >= EX_I2C_TIMEOUT) return false;
    }
    return true;
}

// Wait for `want` (MB or SB). Any other flag / error / timeout -> false.
static bool ex_wait_flag(uint8_t want)
{
    uint32_t t = 0U;
    for (;;) {
        uint8_t f = EX_I2C->SERCOM_INTFLAG;
        if (f & SERCOM_I2CM_INTFLAG_ERROR_Msk) return false;
        if (f & want) break;
        if ((want == SERCOM_I2CM_INTFLAG_SB_Msk) && (f & SERCOM_I2CM_INTFLAG_MB_Msk)) return false;
        if (++t >= EX_I2C_TIMEOUT) return false;
    }
    return (EX_I2C->SERCOM_STATUS &
            (SERCOM_I2CM_STATUS_ARBLOST_Msk | SERCOM_I2CM_STATUS_BUSERR_Msk)) == 0U;
}

static bool ex_write(uint8_t addr, const uint8_t *buf, uint8_t len)
{
    uint8_t i;

    if (!ex_wait_idle()) { ex_abort(); return false; }

    EX_I2C->SERCOM_ADDR = (uint32_t)addr << 1;               // R/W = 0
    if (!ex_wait_flag(SERCOM_I2CM_INTFLAG_MB_Msk)) { ex_abort(); return false; }
    if (EX_I2C->SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk) { ex_stop(); return false; }

    for (i = 0U; i < len; i++) {
        EX_I2C->SERCOM_DATA = buf[i];
        if (!ex_wait_flag(SERCOM_I2CM_INTFLAG_MB_Msk)) { ex_abort(); return false; }
        if (EX_I2C->SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk) { ex_stop(); return false; }
    }
    ex_stop();
    return ex_wait_idle() ? true : (ex_abort(), false);
}

// Single-byte read (all this application needs).
static bool ex_read1(uint8_t addr, uint8_t *out)
{
    if (!ex_wait_idle()) { ex_abort(); return false; }

    EX_I2C->SERCOM_CTRLB &= ~SERCOM_I2CM_CTRLB_ACKACT_Msk;
    EX_I2C->SERCOM_ADDR = ((uint32_t)addr << 1) | 1U;        // R/W = 1
    if (!ex_wait_flag(SERCOM_I2CM_INTFLAG_SB_Msk)) { ex_abort(); return false; }
    if (EX_I2C->SERCOM_STATUS & SERCOM_I2CM_STATUS_RXNACK_Msk) { ex_abort(); return false; }

    // Last (only) byte: NACK + STOP, then read DATA (Module 6 reference order)
    EX_I2C->SERCOM_CTRLB |= SERCOM_I2CM_CTRLB_ACKACT_Msk;
    ex_stop();
    *out = (uint8_t)EX_I2C->SERCOM_DATA;

    return ex_wait_idle() ? true : (ex_abort(), false);
}

static bool ex_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t b[2];
    b[0] = reg;
    b[1] = val;
    return ex_write(EX_ADDR_EXPANDER2, b, 2U);
}

static bool ex_configure_expander(void)
{
    uint8_t ptr = MCP_GPIO;

    ex_pointer_at_gpio = false;
    if (!ex_write_reg(MCP_IOCON,   MCP_IOCON_SEQOP)) return false; // no auto-increment
    if (!ex_write_reg(MCP_IODIR,   0xFFU))           return false; // all inputs
    if (!ex_write_reg(MCP_IPOL,    0x00U))           return false; // no inversion
    if (!ex_write_reg(MCP_GPINTEN, 0x00U))           return false; // no INT pin use
    if (!ex_write_reg(MCP_GPPU,    0xFFU))           return false; // pull-ups (board has none)
    if (!ex_write(EX_ADDR_EXPANDER2, &ptr, 1U))      return false; // pointer -> GPIO
    ex_pointer_at_gpio = true;
    return true;
}

// ------------------------------------------------------------ API
bool ExplorerIO_Init(void)
{
    // APB clock (on after reset) and GCLK_SERCOM2_CORE (channel 19) <- GEN0 4 MHz
    MCLK_REGS->MCLK_APBCMASK |= MCLK_APBCMASK_SERCOM2_Msk;
    GCLK_REGS->GCLK_PCHCTRL[SERCOM2_GCLK_ID_CORE] = 0x00000040UL;
    while ((GCLK_REGS->GCLK_PCHCTRL[SERCOM2_GCLK_ID_CORE] & 0x40UL) == 0U) {}

    EX_I2C->SERCOM_CTRLA = SERCOM_I2CM_CTRLA_SWRST_Msk;
    while (EX_I2C->SERCOM_SYNCBUSY != 0U) {}

    EX_I2C->SERCOM_CTRLB = SERCOM_I2CM_CTRLB_SMEN_Msk;        // smart mode
    while (EX_I2C->SERCOM_SYNCBUSY != 0U) {}
    EX_I2C->SERCOM_BAUD = EX_I2C_BAUD;

    // Flags only (no NVIC): needed for polling MB/SB/ERROR
    EX_I2C->SERCOM_INTENSET = SERCOM_I2CM_INTENSET_MB_Msk |
                              SERCOM_I2CM_INTENSET_SB_Msk |
                              SERCOM_I2CM_INTENSET_ERROR_Msk;

    // PA12 = SERCOM2 PAD0 (SDA), PA13 = SERCOM2 PAD1 (SCL), function C (= 2)
    PORT_SEC_REGS->GROUP[0].PORT_PMUX[12U >> 1] = 0x22U;
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[12] = 0x03U;          // PMUXEN | INEN
    PORT_SEC_REGS->GROUP[0].PORT_PINCFG[13] = 0x03U;

    // Host, standard mode, 75 ns SDA hold, inactive-bus timeout, enable
    EX_I2C->SERCOM_CTRLA = SERCOM_I2CM_CTRLA_INACTOUT(0x2UL) |
                           SERCOM_I2CM_CTRLA_MODE_I2C_MASTER |
                           SERCOM_I2CM_CTRLA_SDAHOLD_75NS |
                           SERCOM_I2CM_CTRLA_SPEED_SM |
                           SERCOM_I2CM_CTRLA_SCLSM(0UL) |
                           SERCOM_I2CM_CTRLA_ENABLE_Msk;
    while (EX_I2C->SERCOM_SYNCBUSY != 0U) {}

    EX_I2C->SERCOM_STATUS = (uint16_t)EX_BUSSTATE_IDLE;       // bus state unknown -> IDLE
    while (EX_I2C->SERCOM_SYNCBUSY != 0U) {}

    return ex_configure_expander();
}

bool ExplorerIO_ReadPressed(uint8_t *pressed)
{
    uint8_t gpio;

    // (Re)configure after a failure or if the board was attached later.
    if (!ex_pointer_at_gpio) {
        if (!ex_configure_expander()) return false;
    }
    if (!ex_read1(EX_ADDR_EXPANDER2, &gpio)) return false;

    *pressed = (uint8_t)~gpio;   // active-LOW -> 1 = pressed
    return true;
}
