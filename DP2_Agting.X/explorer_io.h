/*
 * explorer_io.h
 * EEE 158 DP2 - Curiosity Nano Explorer digital inputs via I2C (Milestone D1)
 *
 * I/O Expander 2 (MCP23008, I2C address 0x24) on SERCOM2: PA12 = SDA, PA13 = SCL.
 * All Explorer pushbuttons/joystick switches are active-LOW on this expander.
 * Polled, bounded-time transfers; call from main-loop context only.
 */
#ifndef EXPLORER_IO_H
#define EXPLORER_IO_H

#include <stdint.h>
#include <stdbool.h>

// MCP23008 GPIO bit assignments on I/O Expander 2 (Module 6, Figure 5-4)
#define EXPL_GP_J_UP     (1U << 0)
#define EXPL_GP_J_LEFT   (1U << 1)
#define EXPL_GP_J_DOWN   (1U << 2)
#define EXPL_GP_J_RIGHT  (1U << 3)
#define EXPL_GP_J_PUSH   (1U << 4)
#define EXPL_GP_SW3      (1U << 5)
#define EXPL_GP_SW2      (1U << 6)
#define EXPL_GP_SW1      (1U << 7)

// Set up SERCOM2 as I2C host and configure the expander (inputs, pull-ups).
// Returns false if the expander did not respond (it is retried later).
bool ExplorerIO_Init(void);

// Read the expander GPIO register. On success *pressed receives a bit mask
// of the EXPL_GP_* inputs that are currently PRESSED (already inverted from
// active-low). Returns false on any bus error/NACK/timeout.
bool ExplorerIO_ReadPressed(uint8_t *pressed);

#endif /* EXPLORER_IO_H */
