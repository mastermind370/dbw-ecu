/* config.h - board pin map (ELEGOO UNO R3). Include after <Arduino.h>. */
#ifndef DBW_CONFIG_H
#define DBW_CONFIG_H

#define FW_NAME    "DBW-ECU"
#define FW_STAGE   "stage3"
#define FW_STAGE_NUM 3
#define FW_VERSION "0.3.0"
#define FW_VER_MAJOR 0
#define FW_VER_MINOR 3
#define FW_VER_PATCH 0

/* Pedal (APP) tracks */
#define PIN_APP1          A0
#define PIN_APP2          A1
/* Driver inputs: button to GND, INPUT_PULLUP, pressed = LOW */
#define PIN_BRAKE         2
#define PIN_CRUISE_SET    3
#define PIN_CRUISE_CANCEL 4
/* Throttle actuator */
#define PIN_SERVO         9
/* LCD1602, 4-bit mode */
#define PIN_LCD_RS        12
#define PIN_LCD_E         11
#define PIN_LCD_D4        5
#define PIN_LCD_D5        6
#define PIN_LCD_D6        7
#define PIN_LCD_D7        8
/* Indicators */
#define PIN_MIL           A2
#define PIN_BUZZER        A3
#define PIN_HEARTBEAT     13
/* D0/D1: USB serial to the Mac */
#define SERIAL_BAUD       115200UL

#endif
