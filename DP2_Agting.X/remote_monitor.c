/*
 * remote_monitor.c
 * EEE 158 DP2 - Remote monitoring terminal (Group C). Current scope: C1-C3 (+ D1 debug row).
 * Banner layout adapted from the EEE 158 Module 5 USART sample project.
 * Pure ASCII (a subset of UTF-8), so it renders correctly with a UTF-8
 * terminal (C1.2) regardless of MPLAB's source-file encoding.
 *
 * C2 terminal-presence rules:
 *   - Absent after reset; while absent NOTHING is transmitted.
 *   - Absent: every byte except Ctrl+E is discarded.
 *   - Ctrl+E (any time) -> present, timeout restarted, full refresh.
 *   - Present: any key restarts the 15 s timeout.
 *   - 15 s with no key while present -> absent (queued output is dropped).
 *
 * C3 status fields:
 *   - Labels are part of the full refresh; afterwards only the VALUE text of
 *     a field is rewritten (cursor-position + erase-to-end-of-line + text).
 *   - A field is rewritten when its text changes (at most every
 *     RM_FIELD_MIN_GAP_MS, well inside the 500 ms limit) and, unchanged,
 *     every RM_FIELD_REFRESH_MS (3000 ms limit).
 */
#include <stdint.h>
#include <stdbool.h>
#include "remote_monitor.h"
#include "remote_usart.h"
#include "explorer_io.h"

#define RM_KEY_CTRL_E        0x05     // ASCII ENQ, sent by Ctrl+E
#define RM_RX_BYTES_PER_POLL 16U      // bound work per main-loop pass
#define RM_ABSENT_TIMEOUT_MS 15000UL  // C2
#define RM_FIELD_MIN_GAP_MS  100UL    // C3: change shown within <= ~100 ms (< 500 ms)
#define RM_FIELD_REFRESH_MS  2500UL   // C3: unchanged value resent (< 3000 ms)

// Test aid for C2: a "seconds until absent" line that updates once per
// second while the terminal is present. It freezes when the terminal goes
// absent (proof that nothing more is sent). Set to 0 to remove it.
#define RM_SHOW_ABSENCE_COUNTDOWN 1

// Screen rows (1-based) below the banner
#define RM_ROW_COUNTDOWN     "18"

// ESC[0m reset attributes, ESC[2J clear screen, ESC[H cursor home
static const char rm_banner[] =
    "\033[0m\033[2J\033[H"
    "+----------------------------------------------------------------+\r\n"
    "| EEE 158: Electrical and Electronics Engineering Laboratory V   |\r\n"
    "| Design Project 2: Closed-loop Stepper Motor Control            |\r\n"
    "|                                                                |\r\n"
    "| Remote Monitoring Terminal                                     |\r\n"
    "|                                                                |\r\n"
    "| Author:  AGTING, Karl                                          |\r\n"
    "|                                                                |\r\n"
    "| Link:    115200 baud, 8 data bits, odd parity, 2 stop bits,    |\r\n"
    "|          no flow control (8-O-2)                               |\r\n"
    "+----------------------------------------------------------------+\r\n"
    "| Press Ctrl+E at any time to refresh this screen.               |\r\n"
    "| No key for 15 s -> terminal deemed absent: output stops and    |\r\n"
    "| only Ctrl+E is accepted until it is pressed again.             |\r\n"
    "+----------------------------------------------------------------+\r\n"
    "\r\n"
    "Refreshes since reset: ";

// C3 labels (static text, drawn once per full refresh). Values start at
// column 26 of rows 21..26.
static const char rm_labels[] =
    "\033[20;1H"
    "System status (only changed values are rewritten)\r\n"
    "Control mode            :\r\n"
    "Direction setpoint      :\r\n"
    "Trip reason             :\r\n"
    "Speed setpoint (user)   :\r\n"
    "Ramped speed (+ = CCW)  :\r\n"
    "Actual direction        :\r\n"
    "Explorer I2C (debug)    :\r\n"
    "DRV.nTRIP (debug)       :\r\n";

// Build fails here if a full refresh (banner + count line + labels +
// countdown + all field values) can no longer fit in the TX ring;
// otherwise a refresh would wait forever.
_Static_assert((sizeof(rm_banner) - 1U) + 16U + (sizeof(rm_labels) - 1U) + 48U + 8U * 64U
               <= (REMOTE_USART_TX_SIZE - 1U),
               "full refresh too large for the USART TX ring");

// ---- C3 field table ----
enum { RM_F_MODE = 0, RM_F_DIRSET, RM_F_TRIP, RM_F_SPEED, RM_F_RAMP, RM_F_ACTDIR,
       RM_F_EXPL, RM_F_NTRIP, RM_F_COUNT };

static const char *const rm_field_pos[RM_F_COUNT] = {
    "\033[21;27H\033[K",
    "\033[22;27H\033[K",
    "\033[23;27H\033[K",
    "\033[24;27H\033[K",
    "\033[25;27H\033[K",
    "\033[26;27H\033[K",
    "\033[27;27H\033[K",
    "\033[28;27H\033[K",
};

#define RM_FIELD_TEXT_MAX 48U

static char     rm_field_shown[RM_F_COUNT][RM_FIELD_TEXT_MAX];
static uint8_t  rm_field_shown_len[RM_F_COUNT];
static uint32_t rm_field_sent_ms[RM_F_COUNT];
static bool     rm_field_valid[RM_F_COUNT];   // false = must redraw

static bool     rm_present          = false;  // C2.2: absent at reset
static uint32_t rm_last_key_ms      = 0U;
static uint8_t  rm_refresh_pending  = 0U;
static uint32_t rm_refresh_count    = 0U;
#if RM_SHOW_ABSENCE_COUNTDOWN
static uint8_t  rm_countdown_shown  = 0xFFU;  // 0xFF = must redraw
#endif

// ---------------------------------------------------------------- helpers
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

// Small bounded string builder
typedef struct { char *buf; uint16_t len; uint16_t cap; } rm_sb_t;

static void rm_sb_str(rm_sb_t *sb, const char *s)
{
    while ((*s != '\0') && (sb->len < sb->cap)) sb->buf[sb->len++] = *s++;
}

static void rm_sb_uint(rm_sb_t *sb, uint32_t v)
{
    char tmp[10];
    uint16_t n = rm_utoa(v, tmp), i;
    for (i = 0U; (i < n) && (sb->len < sb->cap); i++) sb->buf[sb->len++] = tmp[i];
}

// Value in tenths -> "12.3"
static void rm_sb_x10(rm_sb_t *sb, uint32_t v_x10)
{
    rm_sb_uint(sb, v_x10 / 10UL);
    rm_sb_str(sb, ".");
    rm_sb_uint(sb, v_x10 % 10UL);
}

// Signed value in tenths -> "+12.3" / "-12.3" / "0.0"
static void rm_sb_sx10(rm_sb_t *sb, int32_t v_x10)
{
    if (v_x10 > 0)      { rm_sb_str(sb, "+"); rm_sb_x10(sb, (uint32_t)v_x10); }
    else if (v_x10 < 0) { rm_sb_str(sb, "-"); rm_sb_x10(sb, (uint32_t)(-v_x10)); }
    else                { rm_sb_x10(sb, 0UL); }
}

static const char *rm_dir_text(rm_dir_t d)
{
    switch (d) {
    case RM_DIR_CW:  return "CW";
    case RM_DIR_CCW: return "CCW";
    default:         return "OFF";
    }
}

// Text for one field (pure function of the snapshot)
static uint16_t rm_field_text(uint8_t f, const rm_status_t *st, char *out)
{
    rm_sb_t sb = { out, 0U, RM_FIELD_TEXT_MAX };

    switch (f) {
    case RM_F_MODE:
        rm_sb_str(&sb, (st->mode == RM_MODE_TRIPPED) ? "Tripped" :
                       (st->mode == RM_MODE_REMOTE)  ? "Remote"  : "Local");
        break;
    case RM_F_DIRSET:
        rm_sb_str(&sb, rm_dir_text(st->dir_setpoint));
        break;
    case RM_F_TRIP:
        rm_sb_str(&sb, (st->trip_reason == RM_TRIP_EXTERNAL) ? "External / Driver" : "None");
        break;
    case RM_F_SPEED:
        // x = pot setting (C3.4), f(x) = DP1 B3 mapping actually commanded
        rm_sb_str(&sb, "x = ");
        rm_sb_uint(&sb, st->user_x_pct);
        rm_sb_str(&sb, " %   f(x) = ");
        rm_sb_uint(&sb, st->user_fx_pct);
        rm_sb_str(&sb, " % (");
        rm_sb_x10(&sb, st->user_fx_rpm_x10);
        rm_sb_str(&sb, " RPM)");
        break;
    case RM_F_RAMP: {
        // y1 = ramped / 150 RPM, in tenths of a percent: rpm_x10 * 1000 / 1500
        int32_t rpm_x10 = st->ramped_rpm_x10;
        int32_t pct_x10 = (rpm_x10 >= 0) ? ((rpm_x10 * 2 + 1) / 3) : -(((-rpm_x10) * 2 + 1) / 3);
        rm_sb_str(&sb, "y1 = ");
        rm_sb_sx10(&sb, pct_x10);
        rm_sb_str(&sb, " %   (");
        rm_sb_sx10(&sb, rpm_x10);
        rm_sb_str(&sb, " RPM)");
        break;
    }
    case RM_F_ACTDIR:
        rm_sb_str(&sb, rm_dir_text(st->actual_dir));
        break;
    case RM_F_EXPL: {
        // D1 bring-up aid: shows which expander inputs read as pressed
        static const char *const names[8] = { "UP", "LEFT", "DOWN", "RIGHT",
                                              "PUSH", "SW3", "SW2", "SW1" };
        uint8_t b, any = 0U;
        if (!st->expl_ok) { rm_sb_str(&sb, "NO RESPONSE (check board / jumpers)"); break; }
        rm_sb_str(&sb, "OK, pressed:");
        for (b = 0U; b < 8U; b++) {
            if (st->expl_pressed & (uint8_t)(1U << b)) { rm_sb_str(&sb, " "); rm_sb_str(&sb, names[b]); any = 1U; }
        }
        if (!any) rm_sb_str(&sb, " none");
        break;
    }
    case RM_F_NTRIP:
        // A2 bring-up aid: measured widths vs nominal 179.1 / 88.2 us (+/-5 %)
        if (st->ntrip_state == 0U) { rm_sb_str(&sb, "NO SIGNAL (stuck high/low)"); break; }
        rm_sb_str(&sb, "T_high ");
        rm_sb_x10(&sb, st->ntrip_high_x10us);
        rm_sb_str(&sb, " us, T_low ");
        rm_sb_x10(&sb, st->ntrip_low_x10us);
        rm_sb_str(&sb, (st->ntrip_state == 2U) ? " us -> OK" : " us -> OUT OF TOL");
        break;
    default:
        break;
    }
    return sb.len;
}

static void rm_invalidate_fields(void)
{
    uint8_t f;
    for (f = 0U; f < RM_F_COUNT; f++) rm_field_valid[f] = false;
}

// Rewrite only fields whose text changed (rate-limited) or that are due for
// the periodic resend. Stops at the first field that does not fit in the TX
// ring; the rest are retried on the next pass.
static void rm_update_fields(uint32_t now_ms, const rm_status_t *st)
{
    uint8_t f;

    for (f = 0U; f < RM_F_COUNT; f++) {
        char text[RM_FIELD_TEXT_MAX];
        char line[16U + RM_FIELD_TEXT_MAX];
        uint16_t tlen = rm_field_text(f, st, text);
        uint32_t since = now_ms - rm_field_sent_ms[f];
        bool changed = (!rm_field_valid[f]) || (tlen != rm_field_shown_len[f]);
        uint16_t i, n;
        const char *pos;

        for (i = 0U; (!changed) && (i < tlen); i++) {
            if (text[i] != rm_field_shown[f][i]) changed = true;
        }

        if (rm_field_valid[f]) {
            if (changed && (since < RM_FIELD_MIN_GAP_MS)) continue;     // rate limit
            if (!changed && (since < RM_FIELD_REFRESH_MS)) continue;    // nothing due
        }

        n = 0U;
        for (pos = rm_field_pos[f]; *pos != '\0'; pos++) line[n++] = *pos;
        for (i = 0U; i < tlen; i++) line[n++] = text[i];

        if (!RemoteUsart_Write(line, n)) return;   // TX ring full: retry later

        for (i = 0U; i < tlen; i++) rm_field_shown[f][i] = text[i];
        rm_field_shown_len[f] = (uint8_t)tlen;
        rm_field_sent_ms[f] = now_ms;
        rm_field_valid[f] = true;
    }
}

// Returns false (nothing queued) if the TX ring lacks room; retried next pass.
static bool rm_send_full_refresh(void)
{
    char tail[16];
    uint16_t n;
    uint16_t banner_len = (uint16_t)(sizeof(rm_banner) - 1U);
    uint16_t labels_len = (uint16_t)(sizeof(rm_labels) - 1U);

    n = rm_utoa(rm_refresh_count + 1UL, tail);
    tail[n++] = '\r';
    tail[n++] = '\n';

    if (RemoteUsart_TxFree() < (uint16_t)(banner_len + n + labels_len)) return false;

    (void)RemoteUsart_Write(rm_banner, banner_len);
    (void)RemoteUsart_Write(tail, n);
    (void)RemoteUsart_Write(rm_labels, labels_len);
    rm_refresh_count++;
    rm_invalidate_fields();       // screen was cleared -> redraw all values
#if RM_SHOW_ABSENCE_COUNTDOWN
    rm_countdown_shown = 0xFFU;
#endif
    return true;
}

#if RM_SHOW_ABSENCE_COUNTDOWN
// Rewrites only the countdown line, and only when the value changes.
static void rm_update_countdown(uint32_t now_ms)
{
    static const char prefix[] = "\033[" RM_ROW_COUNTDOWN ";1H\033[2K"
                                 "Terminal deemed absent in: ";
    char line[sizeof(prefix) + 8];
    uint32_t elapsed = now_ms - rm_last_key_ms;
    uint32_t left_ms = (elapsed < RM_ABSENT_TIMEOUT_MS) ? (RM_ABSENT_TIMEOUT_MS - elapsed) : 0UL;
    uint8_t  secs    = (uint8_t)((left_ms + 999UL) / 1000UL);   // round up: 15..1
    uint16_t n, i;

    if (secs == rm_countdown_shown) return;

    for (i = 0U; i < (uint16_t)(sizeof(prefix) - 1U); i++) line[i] = prefix[i];
    n = (uint16_t)(sizeof(prefix) - 1U);
    n = (uint16_t)(n + rm_utoa(secs, &line[n]));
    line[n++] = ' ';
    line[n++] = 's';

    if (RemoteUsart_Write(line, n)) rm_countdown_shown = secs;  // else retry later
}
#endif

static void rm_go_present(uint32_t now_ms)
{
    rm_present = true;
    rm_last_key_ms = now_ms;
    RemoteUsart_SetTxAllowed(true);
}

static void rm_go_absent(void)
{
    rm_present = false;
    rm_refresh_pending = 0U;
    RemoteUsart_SetTxAllowed(false);   // flushes anything still queued
}

// ---------------------------------------------------------------- API
int RemoteMonitor_IsPresent(void)
{
    return rm_present ? 1 : 0;
}

void RemoteMonitor_Init(void)
{
    rm_present = false;
    rm_last_key_ms = 0U;
    rm_refresh_pending = 0U;
    rm_refresh_count = 0U;
    rm_invalidate_fields();
    RemoteUsart_Init();                // TX starts blocked (absent)
}

void RemoteMonitor_Poll(uint32_t now_ms, const rm_status_t *st)
{
    uint16_t budget = RM_RX_BYTES_PER_POLL;
    int16_t c;

    // 1. Timeout check first, so a stale "present" never transmits.
    if (rm_present && ((uint32_t)(now_ms - rm_last_key_ms) >= RM_ABSENT_TIMEOUT_MS)) {
        rm_go_absent();
    }

    // 2. Received keys
    while ((budget-- > 0U) && ((c = RemoteUsart_ReadByte()) >= 0)) {
        if (c == RM_KEY_CTRL_E) {
            rm_go_present(now_ms);           // C2.3: Ctrl+E any time
            rm_refresh_pending = 1U;
        } else if (rm_present) {
            rm_last_key_ms = now_ms;         // C2.3: any key restarts timeout
            // (D-group keys will be dispatched here later)
        } else {
            // Absent: only Ctrl+E is recognised; discard
        }
    }

    // 3. Output (only while present)
    if (!rm_present) return;

    if (rm_refresh_pending) {
        if (rm_send_full_refresh()) rm_refresh_pending = 0U;
        else return;                         // wait for TX space
    }

    if (st != 0) rm_update_fields(now_ms, st);

#if RM_SHOW_ABSENCE_COUNTDOWN
    rm_update_countdown(now_ms);
#endif
}
