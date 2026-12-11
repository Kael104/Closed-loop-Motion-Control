/*
 * remote_usart.h
 * EEE 158 DP2 - SERCOM3 USART driver (USB-CDC link through the CNANO debugger)
 * Link format (C1.1): 115200 baud, 8 data bits, odd parity, 2 stop bits, no flow control.
 * TX/RX are interrupt-driven through ring buffers; call these from main-loop context only.
 */
#ifndef REMOTE_USART_H
#define REMOTE_USART_H

#include <stdint.h>
#include <stdbool.h>

// TX ring size (power of two). Usable capacity is REMOTE_USART_TX_SIZE - 1.
// Any single all-or-nothing write (e.g. the full-refresh banner) must fit.
#define REMOTE_USART_TX_SIZE  2048U

void     RemoteUsart_Init(void);                              // call with IRQs still masked
uint16_t RemoteUsart_TxFree(void);                            // bytes free in TX ring
bool     RemoteUsart_Write(const char *data, uint16_t len);   // all-or-nothing, never blocks
void     RemoteUsart_SetTxAllowed(bool allowed);              // C2: false = flush + block all TX
int16_t  RemoteUsart_ReadByte(void);                          // 0..255, or -1 if none
uint16_t RemoteUsart_RxErrorCount(void);                      // parity/framing drops
uint16_t RemoteUsart_RxOverflowCount(void);

#endif /* REMOTE_USART_H */