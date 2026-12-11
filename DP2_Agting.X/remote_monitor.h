/*
 * remote_monitor.h
 * EEE 158 DP2 - Remote monitoring terminal (Group C). Current scope: C1.
 */
#ifndef REMOTE_MONITOR_H
#define REMOTE_MONITOR_H

void RemoteMonitor_Init(void);   // once at start-up, IRQs still masked
void RemoteMonitor_Poll(void);   // non-blocking, once per main-loop pass

#endif /* REMOTE_MONITOR_H */