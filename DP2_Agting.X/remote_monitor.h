/*
 * remote_monitor.h
 * EEE 158 DP2 - Remote monitoring terminal (Group C). Current scope: C1-C3 (+ D1 debug row).
 */
#ifndef REMOTE_MONITOR_H
#define REMOTE_MONITOR_H

#include <stdint.h>

// ---- C3 status snapshot, filled by the application every main-loop pass ----
typedef enum { RM_MODE_TRIPPED = 0, RM_MODE_LOCAL, RM_MODE_REMOTE } rm_mode_t;
typedef enum { RM_DIR_OFF = 0, RM_DIR_CW, RM_DIR_CCW } rm_dir_t;
typedef enum { RM_TRIP_NONE = 0, RM_TRIP_EXTERNAL } rm_trip_t;

typedef struct {
    rm_mode_t mode;              // C3.1 system control mode
    rm_dir_t  dir_setpoint;      // C3.2 motor direction setpoint
    rm_trip_t trip_reason;       // C3.3 trip reason
    uint8_t   user_x_pct;        // C3.4 user setpoint x, 0..100 %
    uint8_t   user_fx_pct;       // f(x) per DP1 B3, 0..100 %
    uint16_t  user_fx_rpm_x10;   // f(x) as RPM x10 (0..1500)
    int16_t   ramped_rpm_x10;    // C3.5 ramped speed, RPM x10, + = CCW
    rm_dir_t  actual_dir;        // C3.6 actual motor direction
    uint8_t   expl_ok;           // D1 debug: 1 = last I2C read of the Explorer succeeded
    uint8_t   expl_pressed;      // D1 debug: EXPL_GP_* bits currently pressed (raw)
    uint8_t   ntrip_state;       // A2 debug: 0 = no signal, 1 = out of tolerance, 2 = OK
    uint16_t  ntrip_high_x10us;  // A2 debug: last T_high in 0.1 us
    uint16_t  ntrip_low_x10us;   // A2 debug: last T_low  in 0.1 us
} rm_status_t;

void RemoteMonitor_Init(void);                                  // once at start-up, IRQs masked
void RemoteMonitor_Poll(uint32_t now_ms, const rm_status_t *st);// non-blocking, every pass
int  RemoteMonitor_IsPresent(void);                             // C2 state: 1 = terminal present

#endif /* REMOTE_MONITOR_H */
