/* Compile-time options. Channels are configured over Bluetooth, not here. */
#pragma once

#define DEVICE_NAME       "C5 Bridge"   /* Bluetooth name and Wi-Fi network */

/* ---- Data log ---- */
#define LOG_PERIOD_MS     100    /* 10 rows a second; the DPIDs update about 12 times a second */
#define LOG_STOP_MS       5000   /* automatic log ends this long after the engine stops */

/* ---- CAN output to the AIM MXG ---- */
#define CAN_1MBPS         0      /* 0 = 500 kbps, 1 = 1 Mbps */
#define CAN_NO_ACK        0      /* 1 = bench test: transmit with no other node on the bus */
#define CAN_PERIOD_MS     50     /* 20 Hz */

/* Brake sensor volts -> percent: REST = 0 %, MAX = PCT_AT_MAX, clamped at 100 % */
#define BRAKE_V_REST      0.61f
#define BRAKE_V_MAX       2.39f
#define BRAKE_PCT_AT_MAX  90.0f

#define BATT_HOLD_MS      300000 /* battery/fuel broadcasts stay valid this long after the bus goes quiet */

/* STM32 answers a send once the frame is on the bus; up to ~220 ms if arbitration is busy */
#define ACK_TIMEOUT_MS    300
