/*
 * remote_monitor.c
 * EEE 158 DP2 - Remote monitoring terminal (Group C). Current scope: C1.
 * Banner layout adapted from the EEE 158 Module 5 USART sample project.
 * Pure ASCII (a subset of UTF-8), so it renders correctly with a UTF-8
 * terminal (C1.2) regardless of MPLAB's source-file encoding.
 */
#include <stdint.h>
#include <stdbool.h>
#include "remote_monitor.h"
#include "remote_usart.h"

#define RM_KEY_CTRL_E        0x05   // ASCII ENQ, sent by Ctrl+E
#define RM_RX_BYTES_PER_POLL 16U    // bound work per main-loop pass

// ESC[0m reset attributes, ESC[2J clear screen, ESC[H cursor home
static const char rm_banner[] =
    "\033[0m\033[2J\033[H"
    "+----------------------------------------------------------------+\r\n"
    "| EEE 158: Electrical and Electronics Engineering Laboratory V   |\r\n"
    "| Design Project 2: Closed-loop Stepper Motor Control            |\r\n"
    "|                                                                |\r\n"
    "| Remote Monitoring Terminal (Milestone C1)                      |\r\n"
    "|                                                                |\r\n"
    "| Author:  AGTING, Karl                                          |\r\n"
    "|                                                                |\r\n"
    "| Link:    115200 baud, 8 data bits, odd parity, 2 stop bits,    |\r\n"
    "|          no flow control (8-O-2)                               |\r\n"
    "+----------------------------------------------------------------+\r\n"
    "| Press Ctrl+E at any time to refresh this screen.               |\r\n"
    "+----------------------------------------------------------------+\r\n"
    "\r\n"
    "Refreshes since reset: ";

static uint8_t  rm_refresh_pending = 0U;
static uint32_t rm_refresh_count   = 0U;

static uint16_t rm_utoa(uint32_t v, char *out)
{
    char tmp[10];
    uint16_t n = 0U, i;

    do {
        tmp[n++] = (char)('0' + (v % 10UL));
        v /= 10UL;
    } while ((v != 0UL) && (n < sizeof(tmp)));
    for (i = 0U; i < n; i++) out[i] = tmp[n - 1U - i];
    return n;
}

// Returns false (nothing queued) if the TX ring lacks room; retried next pass.
static bool rm_send_full_refresh(void)
{
    char tail[16];
    uint16_t n;
    uint16_t banner_len = (uint16_t)(sizeof(rm_banner) - 1U);

    n = rm_utoa(rm_refresh_count + 1UL, tail);
    tail[n++] = '\r';
    tail[n++] = '\n';

    if (RemoteUsart_TxFree() < (uint16_t)(banner_len + n)) return false;

    (void)RemoteUsart_Write(rm_banner, banner_len);
    (void)RemoteUsart_Write(tail, n);
    rm_refresh_count++;
    return true;
}

void RemoteMonitor_Init(void)
{
    rm_refresh_pending = 0U;
    rm_refresh_count = 0U;
    RemoteUsart_Init();   // nothing transmitted at reset (C2-compatible)
}

void RemoteMonitor_Poll(void)
{
    uint16_t budget = RM_RX_BYTES_PER_POLL;
    int16_t c;

    while ((budget-- > 0U) && ((c = RemoteUsart_ReadByte()) >= 0)) {
        if (c == RM_KEY_CTRL_E) rm_refresh_pending = 1U;
        // all other keys ignored in C1
    }
    if (rm_refresh_pending && rm_send_full_refresh()) {
        rm_refresh_pending = 0U;
    }
}